/*
 * SPDX-License-Identifier: MIT
 *
 * Q3.28 arithmetic against double references: rounding, saturation.
 */

#include <zephyr/ztest.h>

#include "fx_test.h"

/* Saturated, rounded reference of a real result, per unit. */
static int64_t ref_q(double v)
{
	double r = round(v * FX_ONE);

	if (r > (double)FOC_Q_MAX) {
		return FOC_Q_MAX;
	}
	if (r < -(double)FOC_Q_MAX) {
		return -FOC_Q_MAX;
	}
	return (int64_t)r;
}

ZTEST(foc_fixed_arith, test_constants)
{
	zassert_equal(FOC_Q(1.0), FOC_Q_ONE);
	zassert_equal(FOC_Q(-0.5), -(FOC_Q_ONE / 2));
	zassert_equal(FOC_Q(0.1), 26843546); /* 26843545.6 */
	zassert_equal(FOC_Q(-0.1), -26843546);
	zassert_equal(FOC_Q_PI, 843314857); /* 843314856.5 */
	zassert_equal(FOC_ANG_TURNS(0.25), FOC_ANG_QUARTER);
	zassert_equal(FOC_ANG_TURNS(-0.25), 3U * FOC_ANG_QUARTER);
	zassert_equal(FOC_ANG_TURNS(0.5), FOC_ANG_HALF);
}

ZTEST(foc_fixed_arith, test_mul_random)
{
	uint32_t s = 1U;

	for (int k = 0; k < 200000; k++) {
		foc_q a = (foc_q)fx_rand(&s);
		/* Mostly small factors, so that most products stay in range. */
		foc_q b = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 8U);
		int64_t want = ref_q(fx_d(a) * fx_d(b));
		foc_q got = foc_q_mul(a, b);

		/* The double product is exact to 2^-53 relative: allow one LSB at ties. */
		zassert_true(llabs((int64_t)got - want) <= 1, "%d * %d: %d vs %lld", a, b, got,
			     (long long)want);
	}
}

ZTEST(foc_fixed_arith, test_mul_rounds_to_nearest)
{
	/* 1.5 LSB * 0.5 = 0.75 LSB -> 1; 1 LSB * 0.5 = 0.5 LSB -> 1 (half up); -0.5 -> 0. */
	zassert_equal(foc_q_mul(1, FOC_Q(0.75)), 1);
	zassert_equal(foc_q_mul(1, FOC_Q(0.5)), 1);
	zassert_equal(foc_q_mul(-1, FOC_Q(0.5)), 0);
	zassert_equal(foc_q_mul(1, FOC_Q(0.25)), 0);
	zassert_equal(foc_q_mul(FOC_Q(2.0), FOC_Q(-1.5)), FOC_Q(-3.0));
}

ZTEST(foc_fixed_arith, test_add_sub_neg_abs)
{
	for (size_t i = 0; i < FX_N_EDGE; i++) {
		for (size_t j = 0; j < FX_N_EDGE; j++) {
			int64_t a = fx_edge[i];
			int64_t b = fx_edge[j];
			int64_t sum = a + b;
			int64_t dif = a - b;

			sum = (sum > FOC_Q_MAX) ? FOC_Q_MAX
						: ((sum < -FOC_Q_MAX) ? -FOC_Q_MAX : sum);
			dif = (dif > FOC_Q_MAX) ? FOC_Q_MAX
						: ((dif < -FOC_Q_MAX) ? -FOC_Q_MAX : dif);
			zassert_equal(foc_q_add(fx_edge[i], fx_edge[j]), sum);
			zassert_equal(foc_q_sub(fx_edge[i], fx_edge[j]), dif);
		}
		zassert_true(foc_q_neg(fx_edge[i]) != INT32_MIN);
		zassert_true(foc_q_abs(fx_edge[i]) >= 0);
	}
	zassert_equal(foc_q_neg(INT32_MIN), FOC_Q_MAX);
	zassert_equal(foc_q_abs(INT32_MIN), FOC_Q_MAX);
	zassert_equal(foc_q_abs(-5), 5);
	zassert_equal(foc_q_clamp(5, -2, 3), 3);
	zassert_equal(foc_q_clamp(-5, -2, 3), -2);
	zassert_equal(foc_q_clamp(1, -2, 3), 1);
	zassert_equal(foc_q_min(-1, 2), -1);
	zassert_equal(foc_q_max(-1, 2), 2);
}

ZTEST(foc_fixed_arith, test_mul_int_from_int)
{
	zassert_equal(foc_q_from_int(3), FOC_Q(3.0));
	zassert_equal(foc_q_from_int(-7), FOC_Q(-7.0));
	zassert_equal(foc_q_from_int(8), FOC_Q_MAX);
	zassert_equal(foc_q_from_int(INT32_MIN), -FOC_Q_MAX);
	zassert_equal(foc_q_mul_int(FOC_Q(1.5), -3), FOC_Q(-4.5));
	zassert_equal(foc_q_mul_int(INT32_MIN, -1), FOC_Q_MAX);
	zassert_equal(foc_q_mul_int(INT32_MAX, INT32_MAX), FOC_Q_MAX);
}

ZTEST(foc_fixed_arith, test_div)
{
	uint32_t s = 7U;

	for (int k = 0; k < 100000; k++) {
		foc_q a = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 16U);
		foc_q b = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 24U);

		if (b == 0) {
			continue;
		}

		int64_t want = ref_q(fx_d(a) / fx_d(b));

		zassert_true(llabs((int64_t)foc_q_div(a, b) - want) <= 1, "%d / %d", a, b);
	}
	zassert_equal(foc_q_div(FOC_Q(1.0), FOC_Q(3.0)), 89478485); /* 89478485.3 */
	zassert_equal(foc_q_div(FOC_Q(-1.0), FOC_Q(3.0)), -89478485);
	zassert_equal(foc_q_div(1, 0), FOC_Q_MAX);
	zassert_equal(foc_q_div(-1, 0), -FOC_Q_MAX);
	zassert_equal(foc_q_div(0, 0), 0);
	zassert_equal(foc_q_div(INT32_MIN, 1), -FOC_Q_MAX);
	zassert_equal(foc_q_div(INT32_MIN, INT32_MIN), FOC_Q_ONE);
	zassert_equal(foc_q_div(INT32_MAX, INT32_MIN), -FOC_Q_ONE);
	zassert_equal(foc_q_div(1, INT32_MIN), 0);
}

ZTEST(foc_fixed_arith, test_sqrt)
{
	uint32_t s = 3U;
	double worst = 0.0;

	for (int k = 0; k < 100000; k++) {
		foc_q x = (foc_q)(fx_rand(&s) & 0x7FFFFFFFU) >> (fx_rand(&s) % 31U);
		double want = sqrt(fx_d(x)) * FX_ONE;
		foc_q got = foc_q_sqrt(x);

		/* Truncated: in (want - 1, want]. */
		zassert_true((double)got <= want + 1e-6 && (double)got > want - 1.0, "sqrt %d", x);
		worst = fmax(worst, want - (double)got);
	}
	zassert_equal(foc_q_sqrt(FOC_Q(4.0)), FOC_Q(2.0));
	zassert_equal(foc_q_sqrt(FOC_Q(0.25)), FOC_Q(0.5));
	zassert_equal(foc_q_sqrt(0), 0);
	zassert_equal(foc_q_sqrt(-1), 0);
	zassert_equal(foc_q_sqrt(INT32_MIN), 0);
	zassert_equal(foc_q_sqrt(INT32_MAX), 759250124); /* sqrt(8 - 2^-28) 2^28, truncated */
	TC_PRINT("sqrt: largest error %.3f LSB (truncation)\n", worst);
}

ZTEST(foc_fixed_arith, test_mag)
{
	uint32_t s = 11U;

	for (int k = 0; k < 100000; k++) {
		foc_q a = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 31U);
		foc_q b = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 31U);
		double want = fmin(hypot((double)a, (double)b), (double)FOC_Q_MAX);
		foc_q got = foc_q_mag(a, b);

		zassert_true((double)got <= want + 1e-6 && (double)got > want - 1.0, "mag %d %d", a,
			     b);
	}
	zassert_equal(foc_q_mag(FOC_Q(3.0), FOC_Q(-4.0)), FOC_Q(5.0));
	zassert_equal(foc_q_mag(FOC_Q(6.0), FOC_Q(6.0)), FOC_Q_MAX);
	zassert_equal(foc_q_mag(INT32_MIN, INT32_MIN), FOC_Q_MAX);
	zassert_equal(foc_q_mag(INT32_MIN, 0), FOC_Q_MAX);
	zassert_equal(foc_q_mag(0, 0), 0);
	zassert_equal(foc_q_mag(-1, 0), 1);
}

/* Square roots exact: floor, checked with integer squares (any input range). */
ZTEST(foc_fixed_arith, test_sqrt_exact)
{
	uint32_t s = 99U;

	for (int k = 0; k < 200000; k++) {
		foc_q x = (foc_q)(fx_rand(&s) >> (k % 31));
		foc_q a = (foc_q)fx_rand(&s) >> (k % 29), b = (foc_q)fx_rand(&s) >> (k % 23);

		if (x > 0) {
			uint64_t r = (uint64_t)foc_q_sqrt(x), v = (uint64_t)x << FOC_Q_FRAC;

			zassert_true(r * r <= v && (r + 1U) * (r + 1U) > v, "sqrt %d", x);
		}

		uint64_t m = (uint64_t)foc_q_mag(a, b);
		uint64_t ua = (uint64_t)llabs(a), ub = (uint64_t)llabs(b), v = ua * ua + ub * ub;

		if (m < (uint64_t)INT32_MAX) {
			zassert_true(m * m <= v && (m + 1U) * (m + 1U) > v, "mag %d %d", a, b);
		} else {
			zassert_true(m * m <= v, "mag %d %d", a, b);
		}
	}
}

ZTEST_SUITE(foc_fixed_arith, NULL, NULL, NULL, NULL, NULL);
