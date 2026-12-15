/*
 * SPDX-License-Identifier: MIT
 *
 * Angles, sin/cos and atan2 against double references; the tables against
 * libm.
 */

#include <zephyr/ztest.h>

#include "fx_test.h"

#define TWO_PI 6.28318530717958647692

ZTEST(foc_fixed_trig, test_tables)
{
	for (int k = 0; k <= FOC_Q_SIN_SEG; k++) {
		double want = round(sin(TWO_PI / 4.0 * k / FOC_Q_SIN_SEG) * 0x1p30);

		zassert_equal((double)foc_q_sin_tab[k], want, "sin[%d]", k);
	}
	for (int i = 0; i < FOC_Q_ATAN_N; i++) {
		double want = round(atan(ldexp(1.0, -i)) / TWO_PI * FX_TURN);

		zassert_equal((double)foc_q_atan_tab[i], want, "atan[%d]", i);
	}
}

ZTEST(foc_fixed_trig, test_angles)
{
	zassert_equal(foc_ang_diff(10U, 20U), -10);
	zassert_equal(foc_ang_diff(5U, UINT32_MAX), 6);
	zassert_equal(foc_ang_diff(FOC_ANG_HALF, 0U), INT32_MIN);
	zassert_equal(foc_ang_diff(0U, FOC_ANG_HALF), INT32_MIN);
	zassert_equal(foc_ang_diff(FOC_ANG_HALF - 1U, 0U), INT32_MAX);

	/* FOC_Q_PI / 2 is 0.27 LSB short of pi/2: within one angle LSB. */
	zassert_true(abs(foc_ang_diff(foc_ang_from_rad(FOC_Q_PI / 2), FOC_ANG_QUARTER)) <= 1);
	zassert_true(abs(foc_ang_diff(foc_ang_from_rad(-FOC_Q_PI / 2), 3U * FOC_ANG_QUARTER)) <= 1);
	/* -pi 2^28 = -843314856.5 rounds half up. */
	zassert_equal(foc_ang_to_rad(FOC_ANG_HALF), -FOC_Q_PI + 1);
	zassert_equal(foc_ang_to_rad(0U), 0);

	uint32_t s = 13U;

	for (int k = 0; k < 100000; k++) {
		foc_q r = (foc_q)fx_rand(&s);
		double want = fx_d(r) / TWO_PI;

		/* Rounded to nearest. */
		zassert_true(fx_turn_err(fx_turns(foc_ang_from_rad(r)), want) * FX_TURN <= 0.501,
			     "rad %d: %g LSB", r,
			     fx_turn_err(fx_turns(foc_ang_from_rad(r)), want) * FX_TURN);

		foc_ang a = fx_rand(&s);
		double back = fx_d(foc_ang_to_rad(a)) / TWO_PI;

		zassert_true(fx_turn_err(back, fx_turns(a)) <= 0.6 / FX_ONE / TWO_PI, "ang %u", a);
		zassert_true(fx_d(foc_ang_to_rad(a)) >= -3.15 && fx_d(foc_ang_to_rad(a)) < 3.15);
	}
}

ZTEST(foc_fixed_trig, test_sincos)
{
	double worst = 0.0;
	double worst_mag = 0.0;

	/* Every 2^12-th angle (2^20 of them) plus the neighbours of the quarter turns. */
	for (uint64_t k = 0U; k < (1ULL << 32); k += 4093U) {
		foc_ang a = (foc_ang)k;
		struct foc_q_sincos sc = foc_q_sincos(a);
		double t = fx_turns(a) * TWO_PI;
		double es = fabs(fx_d(sc.sin) - sin(t));
		double ec = fabs(fx_d(sc.cos) - cos(t));

		worst = fmax(worst, fmax(es, ec));
		worst_mag = fmax(worst_mag,
				 fx_d(sc.sin) * fx_d(sc.sin) + fx_d(sc.cos) * fx_d(sc.cos) - 1.0);
		zassert_true(sc.sin >= -FOC_Q_ONE && sc.sin <= FOC_Q_ONE);
		zassert_true(sc.cos >= -FOC_Q_ONE && sc.cos <= FOC_Q_ONE);
	}
	TC_PRINT("sincos: largest error %.3e, largest sin^2 + cos^2 - 1 %.3e\n", worst, worst_mag);
	zassert_true(worst <= 4.8e-6, "error %g", worst);
	zassert_true(worst_mag <= 0x1p-26, "magnitude above 1 by %g", worst_mag);

	const foc_ang q[] = {0U, FOC_ANG_QUARTER, FOC_ANG_HALF, 3U * FOC_ANG_QUARTER};
	const foc_q ws[] = {0, FOC_Q_ONE, 0, -FOC_Q_ONE};
	const foc_q wc[] = {FOC_Q_ONE, 0, -FOC_Q_ONE, 0};

	for (int i = 0; i < 4; i++) {
		struct foc_q_sincos sc = foc_q_sincos(q[i]);

		zassert_equal(sc.sin, ws[i], "quarter %d", i);
		zassert_equal(sc.cos, wc[i], "quarter %d", i);

		for (int d = -2; d <= 2; d++) {
			foc_ang a = q[i] + (uint32_t)d;
			double t = fx_turns(a) * TWO_PI;

			sc = foc_q_sincos(a);
			zassert_true(fabs(fx_d(sc.sin) - sin(t)) < 1e-8, "%u", a);
			zassert_true(fabs(fx_d(sc.cos) - cos(t)) < 1e-8, "%u", a);
		}
	}
	/* Odd and even symmetry. */
	for (uint32_t a = 1U; a < 0x7FFFFFFFU; a += 7777777U) {
		struct foc_q_sincos p = foc_q_sincos(a);
		struct foc_q_sincos n = foc_q_sincos(0U - a);

		zassert_equal(p.sin, -n.sin, "%u", a);
		zassert_equal(p.cos, n.cos, "%u", a);
	}
}

ZTEST(foc_fixed_trig, test_atan2)
{
	uint32_t s = 17U;
	double worst = 0.0;

	for (int k = 0; k < 200000; k++) {
		int sh = (int)(fx_rand(&s) % 24U);
		foc_q x = (foc_q)fx_rand(&s) >> sh;
		foc_q y = (foc_q)fx_rand(&s) >> sh;

		if (x == 0 && y == 0) {
			continue;
		}

		double want = atan2((double)y, (double)x) / TWO_PI;
		double e = fx_turn_err(fx_turns(foc_q_atan2(y, x)), want) * TWO_PI;

		if (fmax(fabs((double)x), fabs((double)y)) >= 256.0) {
			worst = fmax(worst, e);
		}
		/* Small vectors: the input resolution limits the angle. */
		zassert_true(e <= 3e-8 + 2.0 / hypot((double)x, (double)y), "atan2(%d, %d): %g", y,
			     x, e);
	}
	TC_PRINT("atan2: largest error %.3e rad (vectors >= 2^8)\n", worst);
	zassert_true(worst <= 3e-8, "%g", worst);

	zassert_equal(foc_q_atan2(0, 0), 0U);
	zassert_true(abs(foc_ang_diff(foc_q_atan2(0, 5), 0U)) <= 16);
	zassert_true(abs(foc_ang_diff(foc_q_atan2(5, 0), FOC_ANG_QUARTER)) <= 16);
	zassert_true(abs(foc_ang_diff(foc_q_atan2(0, -5), FOC_ANG_HALF)) <= 16);
	zassert_true(abs(foc_ang_diff(foc_q_atan2(-5, 0), 3U * FOC_ANG_QUARTER)) <= 16);

	/* Extreme inputs. */
	const struct {
		foc_q y, x;
		double turns;
	} ext[] = {
		{INT32_MIN, 0, 0.75},          {INT32_MAX, 0, 0.25},
		{0, INT32_MIN, 0.5},           {0, INT32_MAX, 0.0},
		{INT32_MIN, INT32_MIN, 0.625}, {INT32_MAX, INT32_MIN, 0.375},
		{INT32_MIN, INT32_MAX, 0.875}, {INT32_MAX, INT32_MAX, 0.125},
		{1, INT32_MIN, 0.5},           {-1, INT32_MAX, 0.0},
	};

	for (size_t i = 0; i < ARRAY_SIZE(ext); i++) {
		double e = fx_turn_err(fx_turns(foc_q_atan2(ext[i].y, ext[i].x)), ext[i].turns);

		zassert_true(e * TWO_PI <= 3e-8, "case %u: %g", (unsigned int)i, e);
	}

	/* Round trip through sincos: atan2 of (sin, cos) gives the angle back. */
	for (uint32_t a = 0U; a < 0xFFFF0000U; a += 65537U * 13U) {
		struct foc_q_sincos sc = foc_q_sincos(a);
		double e = fx_turn_err(fx_turns(foc_q_atan2(sc.sin, sc.cos)), fx_turns(a));

		zassert_true(e * TWO_PI <= 5e-6, "%u: %g", a, e);
	}
}

ZTEST_SUITE(foc_fixed_trig, NULL, NULL, NULL, NULL, NULL);
