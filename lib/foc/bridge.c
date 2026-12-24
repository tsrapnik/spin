/*
 * SPDX-License-Identifier: MIT
 *
 * Bridge model (v5, W3.1): dead time per leg from the leg current at its
 * edges, and the on-resistance drop; see struct foc_bridge in pmsm/foc.h.
 * Runs in the 1 ms thread, not in the per-cycle path.
 */

#include <pmsm/foc.h>

/* Finite and within [lo, hi], NaN-aware. */
static bool in_range(float x, float lo, float hi)
{
	return x >= lo && x <= hi;
}

bool foc_bridge_init(struct foc_bridge *b, const struct foc_bridge_params *p)
{
	bool ok = in_range(p->ts, FOC_BRIDGE_TS_MIN, FOC_BRIDGE_TS_MAX) &&
		  in_range(p->i_dead, 0.0f, FOC_BRIDGE_I_MAX) && in_range(p->alpha, -0.1f, 0.1f) &&
		  in_range(p->t_ref, FOC_BRIDGE_T_MIN, FOC_BRIDGE_T_MAX) &&
		  in_range(p->ld, FOC_BRIDGE_L_MIN, 1.0f) &&
		  in_range(p->lq, FOC_BRIDGE_L_MIN, 1.0f) &&
		  in_range(p->rs, 0.0f, FOC_BRIDGE_R_MAX);

	/* The first-order R term must stay small against L / ts. */
	ok = ok && p->rs * p->ts < 0.5f * fminf(p->ld, p->lq);

	for (unsigned int x = 0U; ok && x < 3U; x++) {
		ok = in_range(p->t_dead[x], 0.0f, 0.1f * p->ts) &&
		     in_range(p->r_hs[x], 0.0f, FOC_BRIDGE_R_MAX) &&
		     in_range(p->r_ls[x], 0.0f, FOC_BRIDGE_R_MAX) &&
		     in_range(p->r_shunt[x], 0.0f, FOC_BRIDGE_R_MAX);
	}

	*b = (struct foc_bridge){.ts = 1.0f};
	if (!ok) {
		return false;
	}
	for (unsigned int x = 0U; x < 3U; x++) {
		b->t_dead[x] = p->t_dead[x];
		b->k[x] = p->t_dead[x] / p->ts;
		b->r_hs[x] = p->r_hs[x];
		b->r_ls[x] = p->r_ls[x];
		b->r_sh[x] = p->r_shunt[x];
	}
	b->inv_i_dead = (p->i_dead > 0.0f) ? 1.0f / p->i_dead : 0.0f;
	b->alpha = p->alpha;
	b->t_ref = p->t_ref;
	b->rs = p->rs;
	b->inv_ld = 1.0f / p->ld;
	b->inv_lq = 1.0f / p->lq;
	b->ts = p->ts;
	return true;
}

/* Leg values as an array, and back. */
static void abc_get(struct foc_abc v, float x[3])
{
	x[0] = v.a;
	x[1] = v.b;
	x[2] = v.c;
}

static struct foc_abc abc_set(const float x[3])
{
	return (struct foc_abc){.a = x[0], .b = x[1], .c = x[2]};
}

/* Current of leg x (out of the leg positive) for an alpha/beta current. */
static float leg_of(struct foc_ab i, unsigned int x)
{
	static const float cs[3] = {1.0f, -0.5f, -0.5f};
	static const float sn[3] = {0.0f, FOC_SQRT3_2_F, -FOC_SQRT3_2_F};

	return cs[x] * i.alpha + sn[x] * i.beta;
}

/* Node delay weight: the sign of the leg current, linear within +-i_dead. */
static float node_sign(const struct foc_bridge *b, float i)
{
	if (b->inv_i_dead > 0.0f) {
		return foc_clampf(i * b->inv_i_dead, -1.0f, 1.0f);
	}
	return (i > 0.0f) ? 1.0f : ((i < 0.0f) ? -1.0f : 0.0f);
}

/* Everything one evaluation of the switching pattern needs. */
struct pattern {
	float d[3];    /* Duties, 0..1. */
	bool edges[3]; /* The leg switches in this period. */
	float rise[3]; /* Node edges as they happen, s from the sample (resolved so far). */
	float fall[3];
	struct foc_ab i0; /* Current at the start of the period, A. */
	struct foc_dq vf; /* e + R i0, rotor frame, V. */
	struct foc_sincos sc;
	float vbus;
};

/*
 * Flux the nodes applied up to t (psi, V s) and its integral (phi, V s^2),
 * rotor frame: each node is a ramp clamp(t - rise, 0, width).
 */
static void node_flux(const struct pattern *s, float t, struct foc_dq *psi, struct foc_dq *phi)
{
	float on[3], area[3];

	for (unsigned int y = 0U; y < 3U; y++) {
		float w = fmaxf(s->fall[y] - s->rise[y], 0.0f);
		float u = t - s->rise[y];

		on[y] = foc_clampf(u, 0.0f, w);
		area[y] = (u <= 0.0f) ? 0.0f : ((u <= w) ? 0.5f * u * u : w * (u - 0.5f * w));
	}

	struct foc_ab n = foc_clarke(abc_set(on));
	struct foc_ab m = foc_clarke(abc_set(area));

	*psi = foc_park((struct foc_ab){s->vbus * n.alpha, s->vbus * n.beta}, s->sc);
	*phi = foc_park((struct foc_ab){s->vbus * m.alpha, s->vbus * m.beta}, s->sc);
}

/*
 * Current change from the start of the period to t, rotor frame, to first
 * order in R: L di/dt = v - vf - R (i - i0) gives
 * di(t) = (psi - vf t) / L - R (phi - vf t^2 / 2) / L^2.
 */
static float axis_di(float psi, float phi, float vf, float t, float il, float r)
{
	return il * (psi - vf * t) - r * il * il * (phi - 0.5f * vf * t * t);
}

/* Current of leg x at time t of the period. */
static float leg_current_at(const struct foc_bridge *b, const struct pattern *s, unsigned int x,
			    float t)
{
	struct foc_dq psi, phi;

	node_flux(s, t, &psi, &phi);

	struct foc_dq di = {
		.d = axis_di(psi.d, phi.d, s->vf.d, t, b->inv_ld, b->rs),
		.q = axis_di(psi.q, phi.q, s->vf.q, t, b->inv_lq, b->rs),
	};
	struct foc_ab d = foc_inv_park(di, s->sc);
	struct foc_ab i = {.alpha = s->i0.alpha + d.alpha, .beta = s->i0.beta + d.beta};

	return leg_of(i, x);
}

/* vf on one axis such that axis_di() at ts equals di. */
static float axis_vf(float psi, float phi, float di, float ts, float il, float r)
{
	return (il * psi - r * il * il * phi - di) / (il * ts - 0.5f * r * il * il * ts * ts);
}

/* e + R i0 from the two samples, with the node edges in s. */
static struct foc_dq balance(const struct foc_bridge *b, const struct pattern *s, struct foc_ab i1)
{
	struct foc_dq psi, phi;
	struct foc_dq di =
		foc_park((struct foc_ab){i1.alpha - s->i0.alpha, i1.beta - s->i0.beta}, s->sc);

	node_flux(s, b->ts, &psi, &phi);
	return (struct foc_dq){
		.d = axis_vf(psi.d, phi.d, di.d, b->ts, b->inv_ld, b->rs),
		.q = axis_vf(psi.q, phi.q, di.q, b->ts, b->inv_lq, b->rs),
	};
}

/*
 * Walk the commanded edges in time order; each node edge is delayed by the
 * current of its leg at the commanded time, with the nodes as they switched
 * before. Writes the voltage each leg loses against its command, V.
 */
static void walk(const struct foc_bridge *b, struct pattern *s, float e[3])
{
	const float never = 2.0f * b->ts; /* An edge not yet resolved (or none). */
	float cmd[6];
	unsigned int ev[6]; /* Leg x rises at 2x, falls at 2x + 1. */
	float delay[3];     /* Rise delay of each leg, s. */
	unsigned int n = 0U;

	for (unsigned int x = 0U; x < 3U; x++) {
		if (s->edges[x]) {
			s->rise[x] = never;
			s->fall[x] = never;
			cmd[2U * x] = 0.5f * (1.0f - s->d[x]) * b->ts;
			cmd[2U * x + 1U] = 0.5f * (1.0f + s->d[x]) * b->ts;
			ev[n++] = 2U * x;
			ev[n++] = 2U * x + 1U;
		} else {
			/* Stays at its level all period: high if d = 1. */
			s->rise[x] = (s->d[x] >= 1.0f) ? 0.0f : never;
			s->fall[x] = never;
		}
		e[x] = 0.0f;
		delay[x] = 0.0f;
	}
	/* Insertion sort by commanded time; ties keep the leg order (as the plant). */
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
		float t = cmd[ev[k]];

		if (eaten[x]) {
			continue;
		}

		float g = node_sign(b, leg_current_at(b, s, x, t));

		if ((ev[k] & 1U) == 0U) {
			delay[x] = 0.5f * (1.0f + g) * b->t_dead[x];
			s->rise[x] = t + delay[x];
			if (s->rise[x] >= cmd[ev[k] + 1U]) {
				/* The pulse is shorter than the rise delay: no pulse. */
				eaten[x] = true;
				s->rise[x] = never;
				e[x] = -s->d[x] * s->vbus;
			}
		} else {
			float df = 0.5f * (1.0f - g) * b->t_dead[x];

			s->fall[x] = t + df;
			e[x] = s->vbus * (df - delay[x]) / b->ts;
		}
	}
}

struct foc_ab foc_bridge_dead_time(const struct foc_bridge *b, const struct foc_bridge_period *in)
{
	struct pattern s = {
		.i0 = {foc_sanitizef(in->i0.alpha, FOC_BRIDGE_I_MAX),
		       foc_sanitizef(in->i0.beta, FOC_BRIDGE_I_MAX)},
		.sc = in->sc,
		.vbus = (in->vbus > 0.0f) ? fminf(in->vbus, FOC_BRIDGE_VBUS_MAX) : 0.0f,
	};
	struct foc_ab i1 = {foc_sanitizef(in->i1.alpha, FOC_BRIDGE_I_MAX),
			    foc_sanitizef(in->i1.beta, FOC_BRIDGE_I_MAX)};
	float e[3];

	if (!(fabsf(s.sc.sin) <= 1.0f && fabsf(s.sc.cos) <= 1.0f)) {
		s.sc = (struct foc_sincos){.sin = 0.0f, .cos = 1.0f};
	}
	abc_get(in->duty, s.d);
	for (unsigned int x = 0U; x < 3U; x++) {
		float d = s.d[x];

		/* A NaN duty: a leg that does not switch, at 0 (no pulse to lose). */
		s.edges[x] = d > 0.0f && d < 1.0f;
		s.d[x] = (d == d) ? foc_clampf(d, 0.0f, 1.0f) : 0.0f;
	}

	/*
	 * e + R i follows from the two samples: first with the commanded
	 * edges, then with the edges as the first walk found them.
	 */
	for (unsigned int x = 0U; x < 3U; x++) {
		s.rise[x] = 0.5f * (1.0f - s.d[x]) * b->ts;
		s.fall[x] = 0.5f * (1.0f + s.d[x]) * b->ts;
	}
	s.vf = balance(b, &s, i1);
	walk(b, &s, e);
	s.vf = balance(b, &s, i1);
	walk(b, &s, e);
	return foc_clarke(abc_set(e));
}

struct foc_ab foc_bridge_drop(const struct foc_bridge *b, struct foc_ab i, struct foc_abc duty,
			      float t_pcb)
{
	float t =
		(t_pcb == t_pcb) ? foc_clampf(t_pcb, FOC_BRIDGE_T_MIN, FOC_BRIDGE_T_MAX) : b->t_ref;
	float kt = 1.0f + b->alpha * (t - b->t_ref);
	struct foc_ab is = {foc_sanitizef(i.alpha, FOC_BRIDGE_I_MAX),
			    foc_sanitizef(i.beta, FOC_BRIDGE_I_MAX)};
	float d[3];
	float e[3];

	abc_get(duty, d);
	for (unsigned int x = 0U; x < 3U; x++) {
		float dx = (d[x] == d[x]) ? foc_clampf(d[x], 0.0f, 1.0f) : 0.5f;
		float r = dx * b->r_hs[x] * kt + (1.0f - dx) * (b->r_ls[x] * kt + b->r_sh[x]);

		e[x] = -leg_of(is, x) * r;
	}
	return foc_clarke(abc_set(e));
}
