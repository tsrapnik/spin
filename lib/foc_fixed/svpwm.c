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

struct foc_duty_q16 foc_svpwm(struct foc_ab v, foc_q vbus, uint16_t max_duty)
{
	int32_t hi = (max_duty < 32768U) ? 32768 : (int32_t)max_duty;
	int32_t lo = 65536 - hi;

	if (vbus < FOC_SVPWM_VBUS_MIN) {
		return (struct foc_duty_q16){32768U, 32768U, 32768U};
	}

	struct foc_abc p = foc_inv_clarke(v);
	int64_t vmax = (p.a > p.b) ? p.a : p.b;
	int64_t vmin = (p.a < p.b) ? p.a : p.b;

	vmax = (p.c > vmax) ? p.c : vmax;
	vmin = (p.c < vmin) ? p.c : vmin;

	/* Zero-sequence offset that centres the phase voltages in the bus. */
	int64_t v0 = -((vmax + vmin) >> 1);
	struct foc_q_gain inv = foc_q_recip(vbus);

	return (struct foc_duty_q16){
		.a = duty(p.a + v0, inv, lo, hi),
		.b = duty(p.b + v0, inv, lo, hi),
		.c = duty(p.c + v0, inv, lo, hi),
	};
}
