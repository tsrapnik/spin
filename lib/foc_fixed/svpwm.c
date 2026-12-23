/*
 * SPDX-License-Identifier: MIT
 */

#include <pmsm/foc_fixed.h>

/* 32768 + x / vbus in Q16, clamped to [lo, hi]. */
static inline uint16_t duty(int64_t x, struct foc_q_gain inv, int32_t lo, int32_t hi)
{
	/* x is within +-2^33 (three Q3.28 terms): narrow to int32 first (Q3.28 -> Q5.26). */
	int32_t xn = (int32_t)(x >> 2);
	/* x / vbus in Q16: Q3.28 result shifted by 12, plus 2 for the narrowing. */
	int32_t d = 32768 + foc_q_gmul_sh(inv, xn, 10U);

	return (uint16_t)((d < lo) ? lo : ((d > hi) ? hi : d));
}

/* One duty set; inv = 1 / vbus. */
static inline struct foc_duty_q16 svpwm_set(struct foc_ab v, struct foc_q_gain inv, int32_t lo,
					    int32_t hi)
{
	struct foc_abc p = foc_inv_clarke(v);
	int64_t vmax = (p.a > p.b) ? p.a : p.b;
	int64_t vmin = (p.a < p.b) ? p.a : p.b;

	vmax = (p.c > vmax) ? p.c : vmax;
	vmin = (p.c < vmin) ? p.c : vmin;

	/* Zero-sequence offset that centres the phase voltages in the bus. */
	int64_t v0 = -((vmax + vmin) >> 1);

	return (struct foc_duty_q16){
		.a = duty(p.a + v0, inv, lo, hi),
		.b = duty(p.b + v0, inv, lo, hi),
		.c = duty(p.c + v0, inv, lo, hi),
	};
}

struct foc_duty_q16 foc_svpwm(struct foc_ab v, foc_q vbus, uint16_t max_duty)
{
	int32_t hi = (max_duty < 32768U) ? 32768 : (int32_t)max_duty;
	int32_t lo = 65536 - hi;

	if (vbus < FOC_SVPWM_VBUS_MIN) {
		return (struct foc_duty_q16){32768U, 32768U, 32768U};
	}
	return svpwm_set(v, foc_q_recip(vbus), lo, hi);
}

/* Q16 duty x clamped to [lo, hi]. */
static inline uint16_t clamp_q16(int32_t x, int32_t lo, int32_t hi)
{
	return (uint16_t)((x < lo) ? lo : ((x > hi) ? hi : x));
}

void foc_svpwm_hf(struct foc_ab v, foc_q vh, struct foc_q_sincos sc, foc_q vbus, uint16_t max_duty,
		  struct foc_duty_q16 d[2])
{
	int32_t hi = (max_duty < 32768U) ? 32768 : (int32_t)max_duty;
	int32_t lo = 65536 - hi;

	if (vbus < FOC_SVPWM_VBUS_MIN) {
		for (unsigned int k = 0U; k < 2U; k++) {
			d[k].a = 32768U;
			d[k].b = 32768U;
			d[k].c = 32768U;
		}
		return;
	}

	struct foc_q_gain inv = foc_q_recip(vbus);
	struct foc_ab va = {foc_q_add(v.alpha, foc_q_mul(vh, sc.cos)),
			    foc_q_add(v.beta, foc_q_mul(vh, sc.sin))};

	d[0] = svpwm_set(va, inv, lo, hi);

	/* 2 vh / vbus in Q16 (the Q3.28 quotient shifted by 11), at most one bus. */
	int32_t g = foc_q_gmul_sh(inv, vh, 11U);

	g = (g > 65536) ? 65536 : ((g < -65536) ? -65536 : g);

	/* Clarke^-1 of g (cos, sin), Q16; |.| <= 2^16, so int32 throughout. */
	int32_t qa = (int32_t)(((int64_t)g * sc.cos + ((int64_t)1 << 27)) >> FOC_Q_FRAC);
	int32_t qb = (int32_t)(((int64_t)g * sc.sin + ((int64_t)1 << 27)) >> FOC_Q_FRAC);
	int32_t k3 = (int32_t)(((int64_t)qb * FOC_Q_SQRT3_2 + ((int64_t)1 << 27)) >> FOC_Q_FRAC);
	int32_t h = qa / 2;

	d[1].a = clamp_q16((int32_t)d[0].a - qa, lo, hi);
	d[1].b = clamp_q16((int32_t)d[0].b + h - k3, lo, hi);
	d[1].c = clamp_q16((int32_t)d[0].c + h + k3, lo, hi);
}
