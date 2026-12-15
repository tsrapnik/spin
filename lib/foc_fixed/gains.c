/*
 * SPDX-License-Identifier: MIT
 *
 * Gains from per-unit motor parameters, integers only (init time).
 */

#include <pmsm/foc_fixed.h>

#define Q56 ((int64_t)1 << 56)

struct foc_q_gain foc_q_gain_mul(foc_q a, foc_q b)
{
	return foc_q_gain_ratio((int64_t)a * b, Q56);
}

struct foc_q_gain foc_q_gain_mul3(foc_q a, foc_q b, foc_q c)
{
	/* a b keeps 56 fraction bits; drop 28 of them before the third factor. */
	int64_t ab = (int64_t)a * b;
	int64_t abr =
		(ab >= 0) ? (ab + ((int64_t)1 << 27)) >> 28 : -((-ab + ((int64_t)1 << 27)) >> 28);

	/* |abr| < 2^34, |c| < 2^31: the product fits only below 2^62; scale down if not. */
	int sh = 0;

	while ((abr > ((int64_t)1 << 31) || abr < -((int64_t)1 << 31)) && sh < 8) {
		abr /= 2;
		sh++;
	}
	return foc_q_gain_ratio(abr * c, Q56 >> sh);
}

foc_q foc_q_exp_neg(foc_q x)
{
	if (x <= 0) {
		return FOC_Q_ONE;
	}

	/* Q2.30 in int64: halve until y < 2^-4, Taylor to y^6, square back. */
	const int64_t one = (int64_t)1 << 30;
	int64_t y = (int64_t)x << 2;
	int k = 0;

	while (y > (one >> 4)) {
		y >>= 1;
		k++;
	}

	int64_t term = one;
	int64_t sum = one;

	for (int n = 1; n <= 6; n++) {
		term = -((term * y + (one >> 1)) >> 30) / n;
		sum += term;
	}
	for (int i = 0; i < k; i++) {
		sum = (sum * sum + (one >> 1)) >> 30;
	}
	return (foc_q)((sum + 2) >> 2);
}

static struct foc_pi_gains zero(void)
{
	return (struct foc_pi_gains){.kp = FOC_Q_GAIN_ZERO, .ki_ts = FOC_Q_GAIN_ZERO};
}

struct foc_pi_gains foc_gains_current(foc_q rs, foc_q ls, foc_q bw, foc_q ts)
{
	if (rs < 0 || ls < 0 || bw < 0 || ts < 0) {
		return zero();
	}
	return (struct foc_pi_gains){.kp = foc_q_gain_mul(ls, bw),
				     .ki_ts = foc_q_gain_mul3(rs, bw, ts)};
}

struct foc_pi_gains foc_gains_pll(foc_q bw, foc_q ts)
{
	if (bw < 0 || ts < 0) {
		return zero();
	}
	return (struct foc_pi_gains){.kp = foc_q_gain_ratio(2 * (int64_t)bw, FOC_Q_ONE),
				     .ki_ts = foc_q_gain_mul3(bw, bw, ts)};
}

/* 2 pi 2^44, rounded. */
#define TWO_PI_2_44 110534964875444LL

struct foc_q_gain foc_q_gain_ang(foc_q t)
{
	/* angle 2^-32 turns = w t / (2 pi) 2^32 with w = x 2^-28, t = t 2^-28: x t / (2 pi 2^24).
	 */
	if (t <= 0) {
		return FOC_Q_GAIN_ZERO;
	}
	return foc_q_gain_ratio((int64_t)t << 20, TWO_PI_2_44);
}
