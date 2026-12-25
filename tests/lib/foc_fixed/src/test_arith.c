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

		/*
		 * The double product is exact to 2^-53 relative: allow one LSB at ties
		 * (CONFIG_PMSM_FOC_FIXED_FAST: 24 fractional bits, 8 LSB; saturation 15
		 * LSB below FOC_Q_MAX).
		 */
		zassert_true(llabs((int64_t)got - want) <=
				     (IS_ENABLED(CONFIG_PMSM_FOC_FIXED_FAST) ? 16 : 1),
			     "%d * %d: %d vs %lld", a, b, got, (long long)want);
	}
}

ZTEST(foc_fixed_arith, test_mul_rounds_to_nearest)
{
	if (IS_ENABLED(CONFIG_PMSM_FOC_FIXED_FAST)) {
		ztest_test_skip(); /* 24 fractional bits: rounds to 16 LSB */
	}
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

/*
 * Per-cycle approximations (v8): foc_q_sqrt_approx within [exact - 4, exact
 * + 1] LSB; foc_q_inv_mag: magnitude and gain below the exact value by at
 * most 1e-5 relative (+ 2 LSB); the magnitude at most 2^-28 relative + 1 LSB
 * above (truncated products), the gain never.
 */
ZTEST(foc_fixed_arith, test_sqrt_approx)
{
	uint32_t s = 123U;
	double worst = 0.0;

	for (int k = 0; k < 200000; k++) {
		foc_q x = (foc_q)(fx_rand(&s) >> (k % 31));
		foc_q a = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 31U);
		foc_q b = (foc_q)fx_rand(&s) >> (fx_rand(&s) % 31U);
		int64_t e = (int64_t)foc_q_sqrt_approx(x) - foc_q_sqrt(x);

		zassert_true(e >= -4 && e <= 1, "sqrt %d: %lld", x, (long long)e);

		foc_q m;
		struct foc_q_gain g = foc_q_inv_mag(a, b, &m);
		double want = hypot((double)a, (double)b);

		zassert_true(g.sh >= 1U && g.sh <= 62U && g.m > 0);
		if (want == 0.0) {
			zassert_equal(m, 0);
			continue;
		}
		zassert_true((double)m <= fmin(want, (double)FOC_Q_MAX) * (1.0 + 0x1p-28) + 1.0 &&
				     (double)m >=
					     fmin(want, (double)FOC_Q_MAX) * (1.0 - 1e-5) - 2.0,
			     "mag %d %d: %d vs %f", a, b, m, want);

		double inv = fx_gain_d(g) * want / (double)FOC_Q_ONE; /* 1 when exact */

		zassert_true(inv <= 1.0 && inv >= 1.0 - 1e-5, "inv %d %d: %.9f", a, b, inv);
		worst = fmax(worst, 1.0 - inv);
	}
	TC_PRINT("inv_mag: largest relative error %.2e\n", worst);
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

/* Reference a b / c, rounded to nearest, saturating: 128 bits where the host has them. */
static bool muldiv_ref(int64_t a, int64_t b, int64_t c, int64_t *out)
{
#ifdef __SIZEOF_INT128__
	__int128 p = (__int128)a * b;

	if (c == 0) {
		*out = (p == 0) ? 0 : ((p < 0) ? INT64_MIN + 1 : INT64_MAX);
		return true;
	}

	bool neg = (p < 0) != (c < 0);
	__int128 up = p < 0 ? -p : p, uc = c < 0 ? -(__int128)c : c;
	__int128 q = up / uc, r = up % uc;

	if (r >= uc - r) {
		q++;
	}
	*out = (q > (__int128)INT64_MAX) ? (neg ? INT64_MIN + 1 : INT64_MAX)
					 : (int64_t)(neg ? -q : q);
	return true;
#else
	/* 32-bit host: only products that fit 63 bits, exactly. */
	int64_t p;

	if (c == 0 || c == INT64_MIN || __builtin_mul_overflow(a, b, &p) || p == INT64_MIN) {
		return false;
	}

	bool neg = (p < 0) != (c < 0);
	uint64_t up = p < 0 ? (uint64_t)-p : (uint64_t)p, uc = c < 0 ? (uint64_t)-c : (uint64_t)c;
	uint64_t q = up / uc, r = up % uc;

	if (r >= uc - r) {
		q++;
	}
	*out = neg ? -(int64_t)q : (int64_t)q;
	return true;
#endif
}

/* foc_i64_muldiv() against the reference: random magnitudes, signs, edges. */
ZTEST(foc_fixed_arith, test_muldiv)
{
	static const int64_t edge[] = {0,
				       1,
				       -1,
				       2,
				       INT64_MAX,
				       -INT64_MAX,
				       INT64_MIN,
				       (int64_t)1 << 56,
				       -((int64_t)1 << 28),
				       1000000000000LL};
	uint64_t s = 88172645463325252ULL;
	unsigned int n = 0U;

	for (int k = 0; k < 200000; k++) {
		int64_t v[3];

		for (int j = 0; j < 3; j++) {
			s ^= s << 13;
			s ^= s >> 7;
			s ^= s << 17;
			if ((s & 15U) == 0U) {
				v[j] = edge[(s >> 8) % ARRAY_SIZE(edge)];
			} else {
				/* Any width from 1 to 63 bits, either sign. */
				unsigned int w = 1U + (unsigned int)((s >> 4) % 63U);
				int64_t m = (int64_t)((s >> 1) & (((uint64_t)1 << w) - 1U));

				v[j] = ((s >> 11) & 1U) ? -m : m;
			}
		}

		int64_t want;

		if (!muldiv_ref(v[0], v[1], v[2], &want)) {
			continue;
		}

		int64_t got = foc_i64_muldiv(v[0], v[1], v[2]);

		zassert_equal(got, want, "%lld * %lld / %lld: %lld, want %lld", (long long)v[0],
			      (long long)v[1], (long long)v[2], (long long)got, (long long)want);
		n++;
	}
	zassert_true(n > 20000U, "%u cases", n);

	/* Exact cases any host can check: the 2^56 scale of the estimator variances. */
	zassert_equal(foc_i64_muldiv((int64_t)1 << 56, (int64_t)1 << 56, (int64_t)1 << 56),
		      (int64_t)1 << 56);
	zassert_equal(foc_i64_muldiv(INT64_MAX, INT64_MAX, INT64_MAX), INT64_MAX);
	zassert_equal(foc_i64_muldiv(INT64_MIN, 1, 1), -INT64_MAX);
	zassert_equal(foc_i64_muldiv(3, 1, 2), 2);
	zassert_equal(foc_i64_muldiv(-3, 1, 2), -2);
	zassert_equal(foc_i64_muldiv(1, 1, 0), INT64_MAX);
}

ZTEST_SUITE(foc_fixed_arith, NULL, NULL, NULL, NULL, NULL);
