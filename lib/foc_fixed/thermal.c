/*
 * SPDX-License-Identifier: MIT
 *
 * Winding temperature, fixed point (v5, W3.3, W3.5): one-node thermal model
 * with a Kalman update from the winding resistance; the model is documented
 * at struct foc_thermal_params in pmsm/foc.h, lib/foc/thermal.c is the float
 * version. Temperatures in micro-deg C, variances in micro-K^2. Thread only.
 */

#include <pmsm/foc_fixed.h>

#define Q28 ((int64_t)1 << FOC_Q_FRAC)

static foc_q m28(foc_q a, foc_q b)
{
	return foc_q_sat(((int64_t)a * b + ((int64_t)1 << (FOC_Q_FRAC - 1))) >> FOC_Q_FRAC);
}

static int64_t vq(int64_t v, int64_t h)
{
	return foc_i64_muldiv(v, h, Q28);
}

static int64_t clamp64(int64_t x, int64_t lo, int64_t hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

bool foc_thermal_init(struct foc_thermal *t, const struct foc_thermal_params *p)
{
	bool ok = p->r_ref > 0 && p->alpha_ppm >= 1 && p->alpha_ppm <= 20000 && p->tau_ms > 0U &&
		  p->r_th_mk > 0 && p->p_w1 >= 0 && p->p_w2 >= 0 && p->t_sigma0_mk > 0 &&
		  p->t_sigma0_mk <= 100000 && p->w_rate_mk >= 0 && p->w_rate_mk <= 100000 &&
		  p->amb_rate_mk >= 0 && p->amb_rate_mk <= 100000 &&
		  (int64_t)p->t_ref_mc * 1000 >= FOC_THERMAL_T_MIN_UC &&
		  (int64_t)p->t_ref_mc * 1000 <= FOC_THERMAL_T_MAX_UC &&
		  (int64_t)p->t0_mc * 1000 >= FOC_THERMAL_T_MIN_UC &&
		  (int64_t)p->t0_mc * 1000 <= FOC_THERMAL_T_MAX_UC;

	*t = (struct foc_thermal){0};
	if (!ok) {
		t->p_ww = t->p_aa = FOC_THERMAL_VAR_MAX;
		return false;
	}
	t->p = *p;
	t->tw_uc = t->tamb_uc = (int64_t)p->t0_mc * 1000;

	int64_t s = (int64_t)p->t_sigma0_mk * 1000;

	t->p_ww = t->p_wa = t->p_aa = s * s;
	return true;
}

static void bound(struct foc_thermal *t)
{
	t->tw_uc = clamp64(t->tw_uc, FOC_THERMAL_T_MIN_UC, FOC_THERMAL_T_MAX_UC);
	t->tamb_uc = clamp64(t->tamb_uc, FOC_THERMAL_T_MIN_UC, FOC_THERMAL_T_MAX_UC);
	t->p_ww = clamp64(t->p_ww, 0, FOC_THERMAL_VAR_MAX);
	t->p_aa = clamp64(t->p_aa, 0, FOC_THERMAL_VAR_MAX);

	int64_t c = (int64_t)(foc_i64_sqrt(t->p_ww) * foc_i64_sqrt(t->p_aa));

	t->p_wa = clamp64(t->p_wa, -c, c);
}

/* R(T_w) per unit: r_ref (1 + alpha (T_w - t_ref)), not below 0. */
static foc_q r_at(const struct foc_thermal *t)
{
	const struct foc_thermal_params *p = &t->p;
	int64_t dt_mk = (t->tw_uc - (int64_t)p->t_ref_mc * 1000) / 1000; /* |.| < 3.1e5 */
	int64_t kt = Q28 + ((int64_t)p->alpha_ppm * dt_mk * Q28) / 1000000000;

	return (kt > 0) ? m28(p->r_ref, foc_q_sat(kt)) : 0;
}

void foc_thermal_predict(struct foc_thermal *t, uint32_t dt_us, foc_q i2, foc_q omega)
{
	const struct foc_thermal_params *p = &t->p;

	if (p->tau_ms == 0U) {
		return;
	}

	foc_q w = foc_q_abs(omega);
	int64_t loss = 3 * (int64_t)m28(r_at(t), foc_q_max(i2, 0)) / 2 + m28(p->p_w1, w) +
		       m28(p->p_w2, m28(w, w));
	foc_q lq = foc_q_sat(loss);
	int64_t pr = foc_i64_muldiv(lq, (int64_t)p->r_th_mk * 1000, Q28); /* micro-K */

	/* a = exp(-dt / tau); beyond 8 tau it is 0 within 3.4e-4. */
	int64_t x = ((int64_t)dt_us * Q28) / ((int64_t)p->tau_ms * 1000);
	int64_t a = (x >= 8 * Q28) ? 0 : foc_q_exp_neg((foc_q)x);
	int64_t b = Q28 - a;
	/* Temperatures and pr are below 2^48, the variances below 2^54 (bounded): no overflow. */
	int64_t tw = t->tamb_uc + pr + vq(t->tw_uc - t->tamb_uc - pr, a);
	int64_t p_ww = vq(vq(t->p_ww, a), a) + 2 * vq(vq(t->p_wa, a), b) + vq(vq(t->p_aa, b), b);
	int64_t p_wa = vq(t->p_wa, a) + vq(t->p_aa, b);
	/* Random walks: (milli-K)^2 / s x microseconds = micro-K^2; dt may be any uint32. */
	int64_t q_w = foc_i64_muldiv((int64_t)p->w_rate_mk * p->w_rate_mk, dt_us, 1);
	int64_t q_a = foc_i64_muldiv((int64_t)p->amb_rate_mk * p->amb_rate_mk, dt_us, 1);

	t->tw_uc = tw;
	t->p_ww = foc_i64_add_sat(p_ww, q_w);
	t->p_wa = p_wa;
	t->p_aa = foc_i64_add_sat(t->p_aa, q_a);
	t->p_loss = lq;
	bound(t);
}

bool foc_thermal_update(struct foc_thermal *t, foc_q r, int64_t r_var)
{
	const struct foc_thermal_params *p = &t->p;

	if (!(p->r_ref > 0 && r > 0 && r_var > 0)) {
		return false;
	}

	/* micro-K per unit of R: 1e12 / (r_ref alpha), r_ref as Q3.28. */
	int64_t g = foc_i64_muldiv(1000000000000LL, Q28, (int64_t)p->r_ref * p->alpha_ppm);
	int64_t z = foc_i64_add_sat((int64_t)p->t_ref_mc * 1000, vq(g, (int64_t)r - p->r_ref));
	int64_t s = foc_i64_add_sat(t->p_ww, vq(vq(r_var, g), g));

	if (s <= 0) {
		return false;
	}

	int64_t k_w = foc_i64_muldiv(t->p_ww, Q28, s);
	int64_t k_a = foc_i64_muldiv(t->p_wa, Q28, s);
	int64_t res = clamp64(z, FOC_THERMAL_T_MIN_UC, FOC_THERMAL_T_MAX_UC) - t->tw_uc;

	t->tw_uc += vq(k_w, res);
	t->tamb_uc += vq(k_a, res);
	t->p_aa -= vq(t->p_wa, k_a);
	t->p_wa -= vq(t->p_ww, k_a);
	t->p_ww -= vq(t->p_ww, k_w);
	t->updates++;
	bound(t);
	return true;
}
