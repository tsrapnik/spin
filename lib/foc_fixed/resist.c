/*
 * SPDX-License-Identifier: MIT
 *
 * Winding resistance and flux linkage from the fundamental voltage balance,
 * fixed point (v5, W3.2, W3.5); the method is documented at struct
 * foc_resist_params in pmsm/foc.h, lib/foc/resist.c is the float version.
 * States Q3.28, variances int64 Q56, block sums int64. Thread only.
 */

#include <pmsm/foc_fixed.h>

#define Q28 ((int64_t)1 << FOC_Q_FRAC)

/* Exact rounded product, saturating (independent of FOC_Q_FAST). */
static foc_q m28(foc_q a, foc_q b)
{
	return foc_q_sat(((int64_t)a * b + ((int64_t)1 << (FOC_Q_FRAC - 1))) >> FOC_Q_FRAC);
}

/* Variance (or any int64) times a Q3.28 value. */
static int64_t vq(int64_t v, int64_t h)
{
	return foc_i64_muldiv(v, h, Q28);
}

static int64_t clamp64(int64_t x, int64_t lo, int64_t hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static void block_reset(struct foc_resist *e)
{
	e->n = e->nq = e->nd = 0U;
	e->zq_ref = e->zd_ref = 0;
	e->zq = e->zq2 = e->iq = e->w = e->id_q = 0;
	e->zd = e->zd2 = e->id = 0;
	e->i_lo = FOC_Q_MAX;
	e->i_hi = 0;
	e->w_lo = FOC_Q_MAX;
	e->w_hi = -FOC_Q_MAX;
}

bool foc_resist_init(struct foc_resist *e, const struct foc_resist_params *p,
		     const struct foc_bridge *br)
{
	bool ok = p->r0 > 0 && p->r0 < 4 * FOC_Q_ONE && p->psi0 > 0 && p->psi0 < 5 * FOC_Q_ONE &&
		  p->r_sigma0 > 0 && p->r_sigma0 <= p->r0 && p->psi_sigma0 > 0 &&
		  p->psi_sigma0 <= p->psi0 && p->r_rate >= 0 && p->r_rate <= p->r0 &&
		  p->psi_rate >= 0 && p->psi_rate <= p->psi0 && p->v_floor >= 0 && p->i_min >= 0 &&
		  p->di_max >= 0 && p->dw_max >= 0 && p->n_block >= 2U &&
		  p->n_block <= FOC_RESIST_N_MAX && p->ld > 0 && p->lq > 0 && p->ts > 0;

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
	e->var_r0 = (int64_t)p->r_sigma0 * p->r_sigma0;
	e->var_p0 = (int64_t)p->psi_sigma0 * p->psi_sigma0;
	e->p_rr = e->var_r0;
	e->p_pp = e->var_p0;
	e->q_rr = foc_i64_muldiv((int64_t)p->r_rate * p->r_rate, p->t_block_us, 1000000);
	e->q_pp = foc_i64_muldiv((int64_t)p->psi_rate * p->psi_rate, p->t_block_us, 1000000);
	return true;
}

/* Flux of the inductances for current i at the axis sc, alpha/beta. */
static struct foc_ab flux(const struct foc_resist *e, struct foc_ab i, struct foc_q_sincos sc)
{
	struct foc_dq x = foc_park(i, sc);

	return foc_inv_park((struct foc_dq){.d = m28(e->p.ld, x.d), .q = m28(e->p.lq, x.q)}, sc);
}

/* (l1 - l0) / ts in 64 bits: the difference is small, ts may be too. */
static int64_t flux_rate(foc_q l1, foc_q l0, foc_q ts)
{
	return (((int64_t)l1 - l0) * Q28) / ts;
}

/* sin/cos of the axis sc turned by the angle a. */
static struct foc_q_sincos turn(struct foc_q_sincos sc, foc_ang a)
{
	struct foc_q_sincos r = foc_q_sincos(a);

	return (struct foc_q_sincos){
		.sin = foc_q_add(m28(sc.sin, r.cos), m28(sc.cos, r.sin)),
		.cos = foc_q_sub(m28(sc.cos, r.cos), m28(sc.sin, r.sin)),
	};
}

/* Add z relative to the block's first value: sum, and squares (clamped to +-0.5) >> 10. */
static void acc(foc_q *ref, int64_t *sum, int64_t *sq, unsigned int n, foc_q z)
{
	if (n == 1U) {
		*ref = z;
	}

	int64_t d = (int64_t)z - *ref;
	int64_t c = clamp64(d, -(Q28 / 2), Q28 / 2);

	*sum += d;
	*sq += (c * c) >> 10;
}

static void add(struct foc_resist *e, const struct foc_resist_period *in)
{
	const struct foc_bridge_period *b = &in->b;

	if ((in->use & FOC_RESIST_Q) == 0U) {
		return;
	}

	struct foc_q_sincos sc0 = b->sc;

	if (!(sc0.sin >= -FOC_Q_ONE && sc0.sin <= FOC_Q_ONE && sc0.cos >= -FOC_Q_ONE &&
	      sc0.cos <= FOC_Q_ONE)) {
		return;
	}

	struct foc_ab im = {
		(foc_q)(((int64_t)b->i0.alpha + b->i1.alpha) / 2),
		(foc_q)(((int64_t)b->i0.beta + b->i1.beta) / 2),
	};
	foc_q imag = foc_q_mag(im.alpha, im.beta);
	foc_ang dth = foc_ang_from_rad(m28(in->omega, e->p.ts));
	struct foc_q_sincos sc1 = turn(sc0, dth);
	struct foc_q_sincos scm = turn(sc0, (foc_ang)(foc_ang_diff(dth, 0U) / 2));
	struct foc_ab v = foc_duty_to_ab(b->duty, foc_q_max(b->vbus, 0));
	struct foc_ab vdt = foc_bridge_dead_time(&e->br, b);
	struct foc_ab vr = foc_bridge_drop(&e->br, im, b->duty, in->t_pcb_mc);
	struct foc_ab l0 = flux(e, b->i0, sc0);
	struct foc_ab l1 = flux(e, b->i1, sc1);
	struct foc_ab za = {
		foc_q_sat((int64_t)v.alpha + vdt.alpha + vr.alpha -
			  flux_rate(l1.alpha, l0.alpha, e->p.ts)),
		foc_q_sat((int64_t)v.beta + vdt.beta + vr.beta -
			  flux_rate(l1.beta, l0.beta, e->p.ts)),
	};
	struct foc_dq z = foc_park(za, scm);
	struct foc_dq i = foc_park(im, scm);

	e->nq++;
	acc(&e->zq_ref, &e->zq, &e->zq2, e->nq, z.q);
	e->iq += i.q;
	e->id_q += i.d;
	e->w += in->omega;
	e->i_lo = foc_q_min(e->i_lo, imag);
	e->i_hi = foc_q_max(e->i_hi, imag);
	e->w_lo = foc_q_min(e->w_lo, in->omega);
	e->w_hi = foc_q_max(e->w_hi, in->omega);
	if ((in->use & FOC_RESIST_D) != 0U) {
		e->nd++;
		acc(&e->zd_ref, &e->zd, &e->zd2, e->nd, z.d);
		e->id += i.d;
	}
}

/* Kalman update with y = h_r R + h_p psi (Q3.28), noise variance s (Q56). */
static void update(struct foc_resist *e, foc_q y, foc_q h_r, foc_q h_p, int64_t s)
{
	int64_t ph_r = foc_i64_add_sat(vq(e->p_rr, h_r), vq(e->p_rp, h_p));
	int64_t ph_p = foc_i64_add_sat(vq(e->p_rp, h_r), vq(e->p_pp, h_p));
	int64_t sv = foc_i64_add_sat(foc_i64_add_sat(vq(ph_r, h_r), vq(ph_p, h_p)), s);

	if (sv <= 0) {
		return;
	}

	int64_t k_r = foc_i64_muldiv(ph_r, Q28, sv);
	int64_t k_p = foc_i64_muldiv(ph_p, Q28, sv);
	int64_t res = (int64_t)y - m28(h_r, e->r) - m28(h_p, e->psi);

	e->r = foc_q_sat(foc_i64_add_sat(e->r, vq(k_r, res)));
	e->psi = foc_q_sat(foc_i64_add_sat(e->psi, vq(k_p, res)));
	e->p_rr = foc_i64_add_sat(e->p_rr, -vq(ph_r, k_r));
	e->p_rp = foc_i64_add_sat(e->p_rp, -vq(ph_p, k_r));
	e->p_pp = foc_i64_add_sat(e->p_pp, -vq(ph_p, k_p));
}

/* Keep the state in its span and the covariance positive semi-definite. */
static void bound(struct foc_resist *e)
{
	foc_q r0 = e->p.r0, p0 = e->p.psi0;

	e->r = foc_q_clamp(e->r, r0 / 2, 2 * r0);
	e->psi = foc_q_clamp(e->psi, (foc_q)(((int64_t)p0 * 2) / 3), p0 + p0 / 2);
	e->p_rr = clamp64(e->p_rr, 0, e->var_r0);
	e->p_pp = clamp64(e->p_pp, 0, e->var_p0);

	int64_t c = (int64_t)(foc_i64_sqrt(e->p_rr) * foc_i64_sqrt(e->p_pp));

	e->p_rp = clamp64(e->p_rp, -c, c);
}

/* The block's own R measurement; as lib/foc/resist.c. */
static void block_meas(struct foc_resist *e, foc_q r_pri, int64_t p_pri)
{
	int64_t dp = p_pri - e->p_rr;

	if (!(p_pri > 0 && dp >= p_pri / 10000 && dp > 0)) {
		return;
	}

	int64_t k = foc_i64_muldiv(dp, Q28, p_pri);
	int64_t z = foc_i64_add_sat(r_pri, foc_i64_muldiv((int64_t)e->r - r_pri, Q28, k));
	int64_t v = foc_i64_muldiv(p_pri, e->p_rr, dp);

	if (v > 0 && z > 0 && z <= FOC_Q_MAX) {
		e->r_meas = (foc_q)z;
		e->r_meas_var = v;
	}
}

/* Mean of a block sum relative to ref, and the variance of that mean (Q56). */
static foc_q mean_of(foc_q ref, int64_t sum, unsigned int n)
{
	return foc_q_sat((int64_t)ref + sum / (int64_t)n);
}

static int64_t mean_var(int64_t sum, int64_t sq, unsigned int n)
{
	int64_t ss = sq - foc_i64_muldiv(sum, sum, (int64_t)n * 1024);

	if (ss <= 0 || n < 2U) {
		return 0;
	}
	return foc_i64_muldiv(ss, 1024, (int64_t)n * (int64_t)(n - 1U));
}

static enum foc_resist_gate block_close(struct foc_resist *e)
{
	const struct foc_resist_params *p = &e->p;
	int64_t fl = (int64_t)p->v_floor * p->v_floor;

	e->p_rr = foc_i64_add_sat(e->p_rr, e->q_rr);
	e->p_pp = foc_i64_add_sat(e->p_pp, e->q_pp);
	bound(e);
	e->r_meas_var = 0;

	if (2U * e->nq < p->n_block) {
		return FOC_RESIST_FEW;
	}

	foc_q iq = foc_q_sat(e->iq / (int64_t)e->nq);
	foc_q id = foc_q_sat(e->id_q / (int64_t)e->nq);
	foc_q w = foc_q_sat(e->w / (int64_t)e->nq);

	if (foc_q_mag(iq, id) < p->i_min) {
		return FOC_RESIST_LOW_I;
	}
	if (!((int64_t)e->i_hi - e->i_lo <= p->di_max && (int64_t)e->w_hi - e->w_lo <= p->dw_max)) {
		return FOC_RESIST_UNSTEADY;
	}

	foc_q r_pri = e->r;
	int64_t p_pri = e->p_rr;

	update(e, mean_of(e->zq_ref, e->zq, e->nq), iq, w,
	       foc_i64_add_sat(mean_var(e->zq, e->zq2, e->nq), fl));
	bound(e);
	if (2U * e->nd >= p->n_block) {
		foc_q idd = foc_q_sat(e->id / (int64_t)e->nd);

		if (foc_q_abs(idd) >= p->i_min) {
			update(e, mean_of(e->zd_ref, e->zd, e->nd), idd, 0,
			       foc_i64_add_sat(mean_var(e->zd, e->zd2, e->nd), fl));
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
