/*
 * SPDX-License-Identifier: MIT
 *
 * Init-time helpers of the fixed core against double references: products
 * of per-unit values as gains, e^-x, speed-to-angle gains, the reciprocal,
 * controller gains from per-unit motor parameters.
 */

#include <zephyr/ztest.h>

#include "foc_test_core.h"

static double rel(double got, double want)
{
	return fabs(got - want) / fmax(fabs(want), 1e-300);
}

ZTEST(foc_fixed_gains, test_exp_neg)
{
	zassert_equal(foc_q_exp_neg(0), FOC_Q_ONE);
	zassert_equal(foc_q_exp_neg(-5), FOC_Q_ONE);
	zassert_equal(foc_q_exp_neg(INT32_MIN), FOC_Q_ONE);
	for (double x = 1e-6; x < 7.9; x *= 1.07) {
		foc_q y = foc_q_exp_neg(ft_q_of(x));

		zassert_within(ft_d_of(y), exp(-ft_d_of(ft_q_of(x))), 2e-8, "x %g", x);
	}
	zassert_within(ft_d_of(foc_q_exp_neg(INT32_MAX)), exp(-ft_d_of(INT32_MAX)), 2e-8);
}

ZTEST(foc_fixed_gains, test_products)
{
	const double v[] = {1e-4, 0.0123, 0.2, 1.0, 3.7, 7.99, -0.5, -7.99};

	for (size_t i = 0; i < ARRAY_SIZE(v); i++) {
		for (size_t j = 0; j < ARRAY_SIZE(v); j++) {
			foc_q a = ft_q_of(v[i]), b = ft_q_of(v[j]);
			double ab = ft_d_of(a) * ft_d_of(b);

			zassert_true(rel(ft_gain_d(foc_q_gain_mul(a, b)), ab) < 1e-8, "%g %g", v[i],
				     v[j]);
			for (size_t k = 0; k < ARRAY_SIZE(v); k++) {
				foc_q c = ft_q_of(v[k]);
				double abc = ab * ft_d_of(c);
				/* a b is rounded to 2^-28 first. */
				double tol = 2e-8 + 0x1p-28 / fabs(ab);

				zassert_true(rel(ft_gain_d(foc_q_gain_mul3(a, b, c)), abc) < tol,
					     "%g %g %g", v[i], v[j], v[k]);
			}
		}
	}
}

ZTEST(foc_fixed_gains, test_gain_ang)
{
	zassert_equal(foc_q_gain_ang(0).m, 0);
	zassert_equal(foc_q_gain_ang(-1).m, 0);
	zassert_equal(foc_q_gain_ang(INT32_MIN).m, 0);

	const double t[] = {1e-4, 0.05, 0.2, 1.0, 7.9};

	for (size_t i = 0; i < ARRAY_SIZE(t); i++) {
		foc_q tq = ft_q_of(t[i]);
		/* Angle per unit speed: t / (2 pi) turns, 2^32 per turn, per 2^28. */
		double want = ft_d_of(tq) / FT_TWO_PI * 4294967296.0 / 268435456.0;

		zassert_true(rel(ft_gain_d(foc_q_gain_ang(tq)), want) < 1e-8, "t %g", t[i]);
	}
	/* 1000 rad/s for 50 us at base 4000 rad/s: 0.05 rad. */
	int32_t a = foc_q_gmul(foc_q_gain_ang(ft_t(50e-6)), ft_w(1000.0f));

	zassert_within((double)a / 4294967296.0 * FT_TWO_PI, 0.05, 1e-8);
}

ZTEST(foc_fixed_gains, test_recip)
{
	zassert_equal(foc_q_recip(0).m, FOC_Q_GAIN_MAX.m);
	zassert_equal(foc_q_recip(-1).m, FOC_Q_GAIN_MAX.m);
	zassert_equal(foc_q_recip(INT32_MIN).m, FOC_Q_GAIN_MAX.m);

	uint32_t s = 7U;

	for (int k = 0; k < 100000; k++) {
		s = s * 1664525U + 1013904223U;

		foc_q b = (foc_q)(s >> (1U + (s & 31U) % 31U));

		if (b <= 0) {
			continue;
		}
		double got = ft_gain_d(foc_q_recip(b));

		zassert_true(rel(got, 1.0 / ft_d_of(b)) < 3e-9, "b %d: %.12g", b, got);
	}
	zassert_true(rel(ft_gain_d(foc_q_recip(1)), 268435456.0) < 3e-9);
	zassert_true(rel(ft_gain_d(foc_q_recip(INT32_MAX)), 268435456.0 / 2147483647.0) < 3e-9);
	/* foc_q_gmul_sh: extra shift. */
	zassert_equal(foc_q_gmul_sh(foc_q_recip(FOC_Q_ONE), 1 << 20, 4U), 1 << 16);
}

/* Current PI by pole cancellation, PLL from the natural frequency (SI checks). */
ZTEST(foc_fixed_gains, test_controller_gains)
{
	const double rs = 3.6, ls = 1.5e-3, ts = 50e-6, wc = 2.0 * 3.14159265358979 * 500.0;
	struct foc_pi_gains g = foc_gains_current(ft_r(rs), ft_l(ls), ft_bw(500.0), ft_t(ts));
	const double kp = ft_gain_d(g.kp) * FT_R_BASE;
	const double ki_ts = ft_gain_d(g.ki_ts) * FT_R_BASE;

	zassert_true(rel(kp, ls * wc) < 1e-6, "kp %g", kp);
	zassert_true(rel(ki_ts, rs * wc * ts) < 1e-6, "ki ts %g", ki_ts);

	g = foc_gains_current(ft_r(-1.0), ft_l(ls), ft_bw(500.0), ft_t(ts));
	zassert_true(g.kp.m == 0 && g.ki_ts.m == 0);
	g = foc_gains_current(INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX);
	zassert_true(g.kp.m > 0 && g.ki_ts.m > 0);

	const double wn = 2.0 * 3.14159265358979 * 150.0;

	g = foc_gains_pll(ft_bw(150.0), ft_t(ts));
	/* rad to speed per unit: Kp = 2 wn / w_base. */
	zassert_true(rel(ft_gain_d(g.kp), 2.0 * wn / FT_W_BASE) < 1e-6);
	zassert_true(rel(ft_gain_d(g.ki_ts), wn * wn * ts / FT_W_BASE) < 1e-6);
	g = foc_gains_pll(-1, ft_t(ts));
	zassert_true(g.kp.m == 0 && g.ki_ts.m == 0);
}

ZTEST_SUITE(foc_fixed_gains, NULL, NULL, NULL, NULL, NULL);
