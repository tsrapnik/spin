/*
 * SPDX-License-Identifier: MIT
 *
 * Bridge model, fixed point (v5, W3.1, W3.5): dead time per leg from the
 * leg current at its edges, and the on-resistance drop; the model is
 * documented at struct foc_bridge in pmsm/foc.h. Per unit Q3.28 with 64-bit
 * products; times within the period as fractions of it (Q3.28, 1 = ts).
 * Runs in the thread, not in the per-cycle path.
 */

#include <pmsm/foc_fixed.h>

/* Exact rounded product, saturating (independent of FOC_Q_FAST). */
static foc_q m28(foc_q a, foc_q b)
{
	return foc_q_sat(((int64_t)a * b + ((int64_t)1 << (FOC_Q_FRAC - 1))) >> FOC_Q_FRAC);
}

/* a / b of positive values as Q3.28, int64 (init only). */
static int64_t ratio(foc_q a, foc_q b)
{
	return ((int64_t)a * FOC_Q_ONE) / b;
}

bool foc_bridge_init(struct foc_bridge *b, const struct foc_bridge_params *p)
{
	bool ok = p->ts > 0 && p->i_dead >= 0 && p->alpha_ppm >= -100000 &&
		  p->alpha_ppm <= 100000 && p->t_ref_mc >= FOC_BRIDGE_T_MIN_MC &&
		  p->t_ref_mc <= FOC_BRIDGE_T_MAX_MC && p->ld > 0 && p->lq > 0 && p->rs >= 0;
	int64_t g_d = 0, g_q = 0, rho_d = 0, rho_q = 0;

	if (ok) {
		g_d = ratio(p->ts, p->ld);
		g_q = ratio(p->ts, p->lq);
		ok = g_d <= 4 * (int64_t)FOC_Q_ONE && g_q <= 4 * (int64_t)FOC_Q_ONE;
	}
	if (ok) {
		/* The first-order R term must stay small against L / ts. */
		rho_d = ((int64_t)p->rs * g_d) >> FOC_Q_FRAC;
		rho_q = ((int64_t)p->rs * g_q) >> FOC_Q_FRAC;
		ok = rho_d < FOC_Q_ONE / 2 && rho_q < FOC_Q_ONE / 2;
	}
	for (unsigned int x = 0U; ok && x < 3U; x++) {
		ok = p->t_dead[x] >= 0 && 10 * (int64_t)p->t_dead[x] <= p->ts && p->r_hs[x] >= 0 &&
		     p->r_ls[x] >= 0 && p->r_shunt[x] >= 0;
	}

	*b = (struct foc_bridge){0};
	if (!ok) {
		return false;
	}
	for (unsigned int x = 0U; x < 3U; x++) {
		b->k[x] = (foc_q)ratio(p->t_dead[x], p->ts);
		b->r_hs[x] = p->r_hs[x];
		b->r_ls[x] = p->r_ls[x];
		b->r_sh[x] = p->r_shunt[x];
	}
	b->i_dead = p->i_dead;
	b->alpha_ppm = p->alpha_ppm;
	b->t_ref_mc = p->t_ref_mc;
	b->g_d = (foc_q)g_d;
	b->g_q = (foc_q)g_q;
	b->rho_d = (foc_q)rho_d;
	b->rho_q = (foc_q)rho_q;
	return true;
}

static struct foc_abc abc_set(const foc_q x[3])
{
	return (struct foc_abc){.a = x[0], .b = x[1], .c = x[2]};
}

/* Current of leg x (out of the leg positive) for an alpha/beta current. */
static foc_q leg_of(struct foc_ab i, unsigned int x)
{
	if (x == 0U) {
		return i.alpha;
	}

	foc_q h = foc_q_neg(i.alpha / 2);
	foc_q s = m28(FOC_Q_SQRT3_2, i.beta);

	return (x == 1U) ? foc_q_add(h, s) : foc_q_sub(h, s);
}

/* Node delay weight: the sign of the leg current, linear within +-i_dead. */
static foc_q node_sign(const struct foc_bridge *b, foc_q i)
{
	if (b->i_dead > 0) {
		return foc_q_clamp(foc_q_div(i, b->i_dead), -FOC_Q_ONE, FOC_Q_ONE);
	}
	return (i > 0) ? FOC_Q_ONE : ((i < 0) ? -FOC_Q_ONE : 0);
}

/* Everything one evaluation of the switching pattern needs; times in periods. */
struct pattern {
	foc_q d[3];
	bool edges[3];
	foc_q rise[3];
	foc_q fall[3];
	struct foc_ab i0;
	struct foc_dq vf; /* e + R i0, rotor frame. */
	struct foc_q_sincos sc;
	foc_q vbus;
};

/* Node flux up to t (voltage x periods) and its integral (voltage x periods^2), rotor frame. */
static void node_flux(const struct pattern *s, foc_q t, struct foc_dq *psi, struct foc_dq *phi)
{
	foc_q on[3], area[3];

	for (unsigned int y = 0U; y < 3U; y++) {
		foc_q w = foc_q_max(foc_q_sub(s->fall[y], s->rise[y]), 0);
		foc_q u = foc_q_sub(t, s->rise[y]);

		on[y] = foc_q_clamp(u, 0, w);
		if (u <= 0) {
			area[y] = 0;
		} else if (u <= w) {
			area[y] = m28(u, u) / 2;
		} else {
			area[y] = m28(w, foc_q_sub(u, w / 2));
		}
	}

	struct foc_ab n = foc_clarke(abc_set(on));
	struct foc_ab m = foc_clarke(abc_set(area));

	*psi = foc_park((struct foc_ab){m28(s->vbus, n.alpha), m28(s->vbus, n.beta)}, s->sc);
	*phi = foc_park((struct foc_ab){m28(s->vbus, m.alpha), m28(s->vbus, m.beta)}, s->sc);
}

/* Current change to t on one axis, first order in R: g (psi - vf t) - g rho (phi - vf t^2 / 2). */
static foc_q axis_di(foc_q psi, foc_q phi, foc_q vf, foc_q t, foc_q g, foc_q rho)
{
	foc_q a = foc_q_sub(psi, m28(vf, t));
	foc_q c = foc_q_sub(phi, m28(vf, m28(t, t) / 2));

	return foc_q_sub(m28(g, a), m28(m28(g, rho), c));
}

static foc_q leg_current_at(const struct foc_bridge *b, const struct pattern *s, unsigned int x,
			    foc_q t)
{
	struct foc_dq psi, phi;

	node_flux(s, t, &psi, &phi);

	struct foc_dq di = {
		.d = axis_di(psi.d, phi.d, s->vf.d, t, b->g_d, b->rho_d),
		.q = axis_di(psi.q, phi.q, s->vf.q, t, b->g_q, b->rho_q),
	};
	struct foc_ab d = foc_inv_park(di, s->sc);

	return leg_of(
		(struct foc_ab){foc_q_add(s->i0.alpha, d.alpha), foc_q_add(s->i0.beta, d.beta)}, x);
}

/* vf on one axis such that axis_di() at one period equals di. */
static foc_q axis_vf(foc_q psi, foc_q phi, foc_q di, foc_q g, foc_q rho)
{
	foc_q num = foc_q_sub(foc_q_sub(psi, m28(rho, phi)), foc_q_div(di, g));

	return foc_q_div(num, FOC_Q_ONE - rho / 2);
}

static struct foc_dq balance(const struct foc_bridge *b, const struct pattern *s, struct foc_ab i1)
{
	struct foc_dq psi, phi;
	struct foc_dq di = foc_park(
		(struct foc_ab){foc_q_sub(i1.alpha, s->i0.alpha), foc_q_sub(i1.beta, s->i0.beta)},
		s->sc);

	node_flux(s, FOC_Q_ONE, &psi, &phi);
	return (struct foc_dq){
		.d = axis_vf(psi.d, phi.d, di.d, b->g_d, b->rho_d),
		.q = axis_vf(psi.q, phi.q, di.q, b->g_q, b->rho_q),
	};
}

/* The edges in time order, each node edge delayed by its leg current; as lib/foc/bridge.c. */
static void walk(const struct foc_bridge *b, struct pattern *s, foc_q e[3])
{
	const foc_q never = 2 * FOC_Q_ONE;
	foc_q cmd[6];
	unsigned int ev[6];
	foc_q delay[3];
	unsigned int n = 0U;

	for (unsigned int x = 0U; x < 3U; x++) {
		if (s->edges[x]) {
			s->rise[x] = never;
			s->fall[x] = never;
			cmd[2U * x] = (FOC_Q_ONE - s->d[x]) / 2;
			cmd[2U * x + 1U] = (FOC_Q_ONE + s->d[x]) / 2;
			ev[n++] = 2U * x;
			ev[n++] = 2U * x + 1U;
		} else {
			s->rise[x] = never;
			s->fall[x] = never;
		}
		e[x] = 0;
		delay[x] = 0;
	}
	for (unsigned int k = 1U; k < n; k++) {
		unsigned int v = ev[k];
		unsigned int j = k;

		while (j > 0U && cmd[ev[j - 1U]] > cmd[v]) {
			ev[j] = ev[j - 1U];
			j--;
		}
		ev[j] = v;
	}

	bool eaten[3] = {false, false, false};

	for (unsigned int k = 0U; k < n; k++) {
		unsigned int x = ev[k] / 2U;
		foc_q t = cmd[ev[k]];

		if (eaten[x]) {
			continue;
		}

		foc_q g = node_sign(b, leg_current_at(b, s, x, t));

		if ((ev[k] & 1U) == 0U) {
			delay[x] = m28((FOC_Q_ONE + g) / 2, b->k[x]);
			s->rise[x] = t + delay[x];
			if (s->rise[x] >= cmd[ev[k] + 1U]) {
				eaten[x] = true;
				s->rise[x] = never;
				e[x] = foc_q_neg(m28(s->d[x], s->vbus));
			}
		} else {
			foc_q df = m28((FOC_Q_ONE - g) / 2, b->k[x]);

			s->fall[x] = t + df;
			e[x] = m28(s->vbus, df - delay[x]);
		}
	}
}

struct foc_ab foc_bridge_dead_time(const struct foc_bridge *b, const struct foc_bridge_period *in)
{
	struct pattern s = {
		.i0 = in->i0,
		.sc = in->sc,
		.vbus = foc_q_max(in->vbus, 0),
	};
	foc_q e[3];
	const uint16_t du[3] = {in->duty.a, in->duty.b, in->duty.c};

	if (b->g_d == 0) {
		return (struct foc_ab){0, 0};
	}
	if (!(s.sc.sin >= -FOC_Q_ONE && s.sc.sin <= FOC_Q_ONE && s.sc.cos >= -FOC_Q_ONE &&
	      s.sc.cos <= FOC_Q_ONE)) {
		s.sc = (struct foc_q_sincos){.sin = 0, .cos = FOC_Q_ONE};
	}
	for (unsigned int x = 0U; x < 3U; x++) {
		s.d[x] = (foc_q)du[x] << 12; /* Q16 to Q28; 65535 still switches. */
		s.edges[x] = du[x] > 0U;
		s.rise[x] = (FOC_Q_ONE - s.d[x]) / 2;
		s.fall[x] = (FOC_Q_ONE + s.d[x]) / 2;
	}
	s.vf = balance(b, &s, in->i1);
	walk(b, &s, e);
	s.vf = balance(b, &s, in->i1);
	walk(b, &s, e);
	return foc_clarke(abc_set(e));
}

struct foc_ab foc_bridge_drop(const struct foc_bridge *b, struct foc_ab i, struct foc_duty_q16 duty,
			      int32_t t_pcb_mc)
{
	int32_t t = t_pcb_mc < FOC_BRIDGE_T_MIN_MC
			    ? FOC_BRIDGE_T_MIN_MC
			    : (t_pcb_mc > FOC_BRIDGE_T_MAX_MC ? FOC_BRIDGE_T_MAX_MC : t_pcb_mc);
	/* 1 + alpha dT: ppm/K x milli-K = 1e-9; |alpha dT| 2^28 < 2^63. */
	foc_q kt = FOC_Q_ONE +
		   (foc_q)(((int64_t)b->alpha_ppm * (t - b->t_ref_mc) * FOC_Q_ONE) / 1000000000);
	const uint16_t du[3] = {duty.a, duty.b, duty.c};
	foc_q e[3];

	for (unsigned int x = 0U; x < 3U; x++) {
		foc_q d = (foc_q)du[x] << 12;
		foc_q hs = m28(d, m28(b->r_hs[x], kt));
		foc_q ls = m28(FOC_Q_ONE - d, foc_q_add(m28(b->r_ls[x], kt), b->r_sh[x]));

		e[x] = foc_q_neg(m28(leg_of(i, x), foc_q_add(hs, ls)));
	}
	return foc_clarke(abc_set(e));
}
