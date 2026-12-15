/*
 * SPDX-License-Identifier: MIT
 *
 * Gains (mantissa and shift): construction from integer ratios and use.
 */

#include <zephyr/ztest.h>

#include "fx_test.h"

/* The gain holds num / den with 31 significant bits (relative error <= 2^-31). */
static void check_ratio(int64_t num, int64_t den)
{
	struct foc_q_gain g = foc_q_gain_ratio(num, den);
	double v = (double)num / (double)den;

	zassert_true(g.sh >= 1U && g.sh <= 62U, "%lld/%lld: sh %u", (long long)num, (long long)den,
		     g.sh);
	zassert_true(g.m != INT32_MIN);
	if (fabs(v) >= 0x1p-31) {
		zassert_true(fabs(fx_gain_d(g) - v) <= fabs(v) * 0x1p-30, "%lld/%lld: %g vs %g",
			     (long long)num, (long long)den, fx_gain_d(g), v);
		zassert_true(llabs(g.m) >= (1LL << 30), "not normalised");
	} else {
		/* Fewer bits below 2^-31: absolute error at most 2^-63. */
		zassert_true(fabs(fx_gain_d(g) - v) <= 0x1p-63, "%g vs %g", fx_gain_d(g), v);
	}
}

ZTEST(foc_fixed_gain, test_ratio_values)
{
	struct foc_q_gain g = foc_q_gain_ratio(1, 2);

	zassert_equal(g.m, 1 << 30);
	zassert_equal(g.sh, 31U);
	g = foc_q_gain_ratio(-3, 1);
	zassert_equal(fx_gain_d(g), -3.0);
	g = foc_q_gain_ratio(0, 5);
	zassert_equal(g.m, 0);
	zassert_equal(foc_q_gmul(g, FOC_Q(1.0)), 0);
	g = foc_q_gain_ratio(5, 0);
	zassert_equal(g.m, INT32_MAX);
	g = foc_q_gain_ratio(-5, 0);
	zassert_equal(g.m, -INT32_MAX);
	g = foc_q_gain_ratio(0, 0);
	zassert_equal(g.m, 0);
	g = foc_q_gain_ratio(1LL << 30, 1);
	zassert_equal(g.m, INT32_MAX);
	zassert_equal(g.sh, 1U);
	/* Just below 2^30: rounds up to 2^30 and saturates there. */
	g = foc_q_gain_ratio((1LL << 40) - 1, 1LL << 10);
	zassert_equal(g.m, INT32_MAX);

	check_ratio(1, 3);
	check_ratio(-2, 3);
	check_ratio(1, 1000000007);
	check_ratio(1000000007, 3);
	check_ratio((1LL << 30) - 1, 1);
	check_ratio(INT64_MAX, INT64_MAX);
	check_ratio(INT64_MIN, INT64_MAX);
	check_ratio(INT64_MIN, INT64_MIN);
	check_ratio(1, INT64_MAX);
	check_ratio(-1, 1LL << 40);
	check_ratio(1, 1LL << 62);
}

ZTEST(foc_fixed_gain, test_ratio_random)
{
	uint32_t s = 5U;

	for (int k = 0; k < 100000; k++) {
		int64_t num = (int64_t)(int32_t)fx_rand(&s) >> (fx_rand(&s) % 31U);
		int64_t den = (int64_t)(int32_t)fx_rand(&s) * (1LL << (fx_rand(&s) % 24U)) | 1;

		if (fabs((double)num / (double)den) < 0x1p30) {
			check_ratio(num, den);
		}
	}
}

/* g * x against the double product, rounded and saturated. */
ZTEST(foc_fixed_gain, test_gmul)
{
	uint32_t s = 9U;

	for (int k = 0; k < 100000; k++) {
		int64_t den = (int64_t)(fx_rand(&s) | 1U) << (fx_rand(&s) % 20U);
		struct foc_q_gain g = foc_q_gain_ratio((int32_t)fx_rand(&s) >> 8, den);
		foc_q x = (foc_q)fx_rand(&s);
		double want = fmax(fmin(round(fx_gain_d(g) * (double)x), (double)FOC_Q_MAX),
				   -(double)FOC_Q_MAX);

		zassert_true(fabs((double)foc_q_gmul(g, x) - want) <= 1.0, "g %d>>%u x %d", g.m,
			     g.sh, x);
	}

	struct foc_q_gain big = FOC_Q_GAIN_MAX;

	zassert_equal(foc_q_gmul(big, INT32_MIN), -FOC_Q_MAX);
	zassert_equal(foc_q_gmul(big, INT32_MAX), FOC_Q_MAX);
	zassert_equal(foc_q_gmul(big, 0), 0);
	big.m = -INT32_MAX;
	zassert_equal(foc_q_gmul(big, INT32_MIN), FOC_Q_MAX);
	zassert_equal(foc_q_gmul(foc_q_gain_ratio(1, 1LL << 62), INT32_MAX), 0);
	zassert_equal(foc_q_gmul(foc_q_gain_ratio(1, 2), 3), 2); /* 1.5 -> 2 (half up) */
	zassert_equal(foc_q_gmul(foc_q_gain_ratio(1, 2), -3), -1);
}

ZTEST_SUITE(foc_fixed_gain, NULL, NULL, NULL, NULL, NULL);
