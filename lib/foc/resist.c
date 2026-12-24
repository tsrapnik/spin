/*
 * SPDX-License-Identifier: MIT
 *
 * Winding resistance and flux linkage from the fundamental voltage balance
 * (v5, W3.2); see struct foc_resist_params in pmsm/foc.h. Runs in the 1 ms
 * thread, not in the per-cycle path.
 */

#include <pmsm/foc.h>

/* Finite and within [lo, hi], NaN-aware. */
static bool in_range(float x, float lo, float hi)
{
	return x >= lo && x <= hi;
}

static bool finite(float x)
{
	return in_range(x, -FLT_MAX, FLT_MAX);
}

static void block_reset(struct foc_resist *e)
{
	e->n = 0U;
	e->nq = 0U;
	e->nd = 0U;
	e->zq = e->zq2 = e->iq = e->w = e->id_q = 0.0f;
	e->zd = e->zd2 = e->id = 0.0f;
	e->i_lo = FLT_MAX;
	e->i_hi = 0.0f;
	e->w_lo = FLT_MAX;
	e->w_hi = -FLT_MAX;
}

bool foc_resist_init(struct foc_resist *e, const struct foc_resist_params *p,
		     const struct foc_bridge *br)
{
	bool ok = in_range(p->r0, FLT_MIN, FOC_RESIST_R_MAX) &&
		  in_range(p->psi0, FLT_MIN, FOC_RESIST_PSI_MAX) &&
		  in_range(p->r_sigma0, FLT_MIN, p->r0) &&
		  in_range(p->psi_sigma0, FLT_MIN, p->psi0) && in_range(p->r_rate, 0.0f, p->r0) &&
		  in_range(p->psi_rate, 0.0f, p->psi0) && in_range(p->v_floor, 0.0f, 1e3f) &&
		  in_range(p->i_min, 0.0f, FOC_BRIDGE_I_MAX) &&
		  in_range(p->di_max, 0.0f, FOC_BRIDGE_I_MAX) && in_range(p->dw_max, 0.0f, 1e6f) &&
		  in_range(p->t_block, 0.0f, 1e3f) && p->n_block >= 2U &&
		  p->n_block <= FOC_RESIST_N_MAX && in_range(p->ld, FOC_BRIDGE_L_MIN, 1.0f) &&
		  in_range(p->lq, FOC_BRIDGE_L_MIN, 1.0f) &&
		  in_range(p->ts, FOC_BRIDGE_TS_MIN, FOC_BRIDGE_TS_MAX);

	*e = (struct foc_resist){0};
	block_reset(e);
	if (!ok) {
		e->p.n_block = 0U; /* Never closes a block. */
		return false;
	}
	e->p = *p;
	e->br = *br;
	e->r = p->r0;
	e->psi = p->psi0;
	e->p_rr = p->r_sigma0 * p->r_sigma0;
	e->p_pp = p->psi_sigma0 * p->psi_sigma0;
	e->q_rr = p->r_rate * p->r_rate * p->t_block;
	e->q_pp = p->psi_rate * p->psi_rate * p->t_block;
	return true;
}

/* Flux of the inductances for current i at the axis sc, alpha/beta. */
static struct foc_ab flux(const struct foc_resist *e, struct foc_ab i, struct foc_sincos sc)
{
	struct foc_dq x = foc_park(i, sc);

	return foc_inv_park((struct foc_dq){.d = e->p.ld * x.d, .q = e->p.lq * x.q}, sc);
}

/* sin/cos of the axis sc turned by a (small) angle. */
static struct foc_sincos turn(struct foc_sincos sc, float a)
{
	struct foc_sincos r = foc_sincos(a);

	return (struct foc_sincos){.sin = sc.sin * r.cos + sc.cos * r.sin,
				   .cos = sc.cos * r.cos - sc.sin * r.sin};
}

/* Welford step of mean m and squared deviations m2 for the n-th value x. */
static void welford(float *m, float *m2, unsigned int n, float x)
{
	float d = x - *m;

	*m += d / (float)n;
	*m2 += d * (x - *m);
}

static void add(struct foc_resist *e, const struct foc_resist_period *in)
{
	const struct foc_bridge_period *b = &in->b;
	bool ok = finite(b->i0.alpha) && finite(b->i0.beta) && finite(b->i1.alpha) &&
		  finite(b->i1.beta) && in_range(b->sc.sin, -1.0f, 1.0f) &&
		  in_range(b->sc.cos, -1.0f, 1.0f) && in_range(in->omega, -1e6f, 1e6f) &&
		  in_range(b->vbus, 0.0f, FOC_BRIDGE_VBUS_MAX) &&
		  in_range(in->t_pcb, FOC_BRIDGE_T_MIN, FOC_BRIDGE_T_MAX) &&
		  in_range(b->duty.a, 0.0f, 1.0f) && in_range(b->duty.b, 0.0f, 1.0f) &&
		  in_range(b->duty.c, 0.0f, 1.0f) && (in->use & FOC_RESIST_Q) != 0U;

	if (!ok) {
		return;
	}

	/* Large currents (beyond the bridge model's range) are not an operating point. */
	struct foc_ab im = {0.5f * (b->i0.alpha + b->i1.alpha), 0.5f * (b->i0.beta + b->i1.beta)};
	float imag = sqrtf(im.alpha * im.alpha + im.beta * im.beta);

	if (!(imag <= FOC_BRIDGE_I_MAX)) {
		return;
	}

	float dth = in->omega * e->p.ts;
	struct foc_sincos sc1 = turn(b->sc, dth);
	struct foc_sincos scm = turn(b->sc, 0.5f * dth);
	struct foc_ab v = foc_duty_to_ab(b->duty, b->vbus);
	struct foc_ab vdt = foc_bridge_dead_time(&e->br, b);
	struct foc_ab vr = foc_bridge_drop(&e->br, im, b->duty, in->t_pcb);
	struct foc_ab l0 = flux(e, b->i0, b->sc);
	struct foc_ab l1 = flux(e, b->i1, sc1);
	float inv_ts = 1.0f / e->p.ts;
	struct foc_ab za = {v.alpha + vdt.alpha + vr.alpha - (l1.alpha - l0.alpha) * inv_ts,
			    v.beta + vdt.beta + vr.beta - (l1.beta - l0.beta) * inv_ts};
	struct foc_dq z = foc_park(za, scm);
	struct foc_dq i = foc_park(im, scm);

	e->nq++;
	welford(&e->zq, &e->zq2, e->nq, z.q);
	e->iq += i.q;
	e->id_q += i.d;
	e->w += in->omega;
	e->i_lo = fminf(e->i_lo, imag);
	e->i_hi = fmaxf(e->i_hi, imag);
	e->w_lo = fminf(e->w_lo, in->omega);
	e->w_hi = fmaxf(e->w_hi, in->omega);
	if ((in->use & FOC_RESIST_D) != 0U) {
		e->nd++;
		welford(&e->zd, &e->zd2, e->nd, z.d);
		e->id += i.d;
	}
}

/* Kalman update with measurement y = h_r R + h_p psi, noise variance s. */
static void update(struct foc_resist *e, float y, float h_r, float h_p, float s)
{
	float ph_r = e->p_rr * h_r + e->p_rp * h_p;
	float ph_p = e->p_rp * h_r + e->p_pp * h_p;
	float sv = h_r * ph_r + h_p * ph_p + s;

	if (!(sv > 0.0f && sv <= FLT_MAX)) {
		return;
	}

	float k_r = ph_r / sv;
	float k_p = ph_p / sv;
	float res = y - h_r * e->r - h_p * e->psi;

	e->r += k_r * res;
	e->psi += k_p * res;
	e->p_rr -= k_r * ph_r;
	e->p_rp -= k_r * ph_p;
	e->p_pp -= k_p * ph_p;
}

/* Keep the state finite, in its span, and the covariance positive semi-definite. */
static void bound(struct foc_resist *e)
{
	float r0 = e->p.r0, p0 = e->p.psi0;
	float vr = e->p.r_sigma0 * e->p.r_sigma0, vp = e->p.psi_sigma0 * e->p.psi_sigma0;

	e->r = (e->r == e->r) ? foc_clampf(e->r, r0 / FOC_RESIST_R_SPAN, r0 * FOC_RESIST_R_SPAN)
			      : r0;
	e->psi = (e->psi == e->psi)
			 ? foc_clampf(e->psi, p0 / FOC_RESIST_PSI_SPAN, p0 * FOC_RESIST_PSI_SPAN)
			 : p0;
	e->p_rr = (e->p_rr == e->p_rr) ? foc_clampf(e->p_rr, 0.0f, vr) : vr;
	e->p_pp = (e->p_pp == e->p_pp) ? foc_clampf(e->p_pp, 0.0f, vp) : vp;

	float c = sqrtf(e->p_rr * e->p_pp);

	e->p_rp = (e->p_rp == e->p_rp) ? foc_clampf(e->p_rp, -c, c) : 0.0f;
}

/*
 * The block's own measurement of R: the scalar update that takes the prior
 * marginal (r_pri, p_pri) to the posterior one has the gain k = 1 - P / p_pri,
 * so z = r_pri + (r - r_pri) / k with variance p_pri P / (p_pri - P). Below a
 * gain of 1e-4 the block says nothing usable (z would amplify rounding).
 */
static void block_meas(struct foc_resist *e, float r_pri, float p_pri)
{
	float dp = p_pri - e->p_rr;

	if (!(dp >= 1e-4f * p_pri && p_pri > 0.0f)) {
		return;
	}

	float k = dp / p_pri;
	float z = r_pri + (e->r - r_pri) / k;
	float v = p_pri * e->p_rr / dp;

	if (finite(z) && finite(v) && v > 0.0f) {
		e->r_meas = z;
		e->r_meas_var = v;
	}
}

static enum foc_resist_gate block_close(struct foc_resist *e)
{
	const struct foc_resist_params *p = &e->p;
	float fl = p->v_floor * p->v_floor;

	/* Random walks first, whatever the block brings. */
	e->p_rr += e->q_rr;
	e->p_pp += e->q_pp;
	bound(e);
	e->r_meas_var = 0.0f;

	if (2U * e->nq < p->n_block) {
		return FOC_RESIST_FEW;
	}

	float nq = (float)e->nq;
	float iq = e->iq / nq, id = e->id_q / nq, w = e->w / nq;

	if (!(sqrtf(iq * iq + id * id) >= p->i_min)) {
		return FOC_RESIST_LOW_I;
	}
	if (!(e->i_hi - e->i_lo <= p->di_max && e->w_hi - e->w_lo <= p->dw_max)) {
		return FOC_RESIST_UNSTEADY;
	}

	float r_pri = e->r, p_pri = e->p_rr;

	update(e, e->zq, iq, w, e->zq2 / (nq * (nq - 1.0f + 1e-6f)) + fl);
	bound(e);
	if (2U * e->nd >= p->n_block) {
		float nd = (float)e->nd;
		float idd = e->id / nd;

		if (fabsf(idd) >= p->i_min) {
			update(e, e->zd, idd, 0.0f, e->zd2 / (nd * (nd - 1.0f + 1e-6f)) + fl);
			bound(e);
		}
	}
	block_meas(e, r_pri, p_pri);
	e->updates++;
	return FOC_RESIST_UPDATED;
}

enum foc_resist_gate foc_resist_period(struct foc_resist *e, const struct foc_resist_period *in)
{
	if (e->p.n_block == 0U) {
		return FOC_RESIST_OPEN;
	}
	add(e, in);
	if (++e->n < e->p.n_block) {
		return FOC_RESIST_OPEN;
	}

	enum foc_resist_gate g = block_close(e);

	e->gate = g;
	block_reset(e);
	return g;
}
