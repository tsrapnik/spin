/*
 * SPDX-License-Identifier: MIT
 *
 * Shared by both cores (foc_test_core.h); the float-only helpers at the end.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include "foc_test_core.h"

#define TOL  1e-6f
#define PI_F FT_PI_F

/* Fixed core: within a few LSB of the current base (10 A 2^-28) and the sin table. */
#define TOL_FX 1e-5f

static struct foc_abc balanced(float amp, float theta)
{
	return (struct foc_abc){
		.a = ft_i(amp * cosf(theta)),
		.b = ft_i(amp * cosf(theta - 2.0f * PI_F / 3.0f)),
		.c = ft_i(amp * cosf(theta + 2.0f * PI_F / 3.0f)),
	};
}

#if !FT_FIXED

ZTEST(foc_transforms, test_clampf)
{
	zassert_equal(foc_clampf(0.5f, 0.0f, 1.0f), 0.5f);
	zassert_equal(foc_clampf(-1.0f, 0.0f, 1.0f), 0.0f);
	zassert_equal(foc_clampf(2.0f, 0.0f, 1.0f), 1.0f);
	zassert_equal(foc_clampf(1.0f, 0.0f, 1.0f), 1.0f);
	zassert_equal(foc_clampf(NAN, -1.0f, 1.0f), -1.0f);
}

ZTEST(foc_transforms, test_sincos_exact_points)
{
	struct foc_sincos sc = foc_sincos(0.0f);

	zassert_equal(sc.sin, 0.0f);
	zassert_equal(sc.cos, 1.0f);
}

ZTEST(foc_transforms, test_sincos_accuracy)
{
	double max_err = 0.0;

	for (int i = -200000; i <= 200000; i++) {
		float x = (float)i * 1e-4f; /* -20 .. 20 rad */
		struct foc_sincos sc = foc_sincos(x);

		max_err = fmax(max_err, fabs((double)sc.sin - sin((double)x)));
		max_err = fmax(max_err, fabs((double)sc.cos - cos((double)x)));
	}
	zassert_true(max_err < 2e-7, "max error %e", max_err);

	for (float x = -3000.0f; x <= 3000.0f; x += 0.37f) {
		struct foc_sincos sc = foc_sincos(x);

		max_err = fmax(max_err, fabs((double)sc.sin - sin((double)x)));
		max_err = fmax(max_err, fabs((double)sc.cos - cos((double)x)));
	}
	zassert_true(max_err < (double)TOL, "max error %e", max_err);
}

ZTEST(foc_transforms, test_wrap_pi)
{
	zassert_within(foc_wrap_pi(0.0f), 0.0f, TOL);
	zassert_within(foc_wrap_pi(3.0f), 3.0f, TOL);
	zassert_within(foc_wrap_pi(-3.0f), -3.0f, TOL);
	zassert_within(foc_wrap_pi(FOC_PI_F + 0.1f), -FOC_PI_F + 0.1f, TOL);
	zassert_within(foc_wrap_pi(-FOC_PI_F - 0.1f), FOC_PI_F - 0.1f, TOL);
	zassert_within(foc_wrap_pi(5.0f * FOC_2PI_F + 1.0f), 1.0f, 1e-5f);
}

#endif /* !FT_FIXED */

ZTEST(foc_transforms, test_clarke_balanced)
{
	for (float th = -PI_F; th < PI_F; th += 0.1f) {
		struct foc_ab v = foc_clarke(balanced(2.0f, th));

		zassert_within(ft_si_i(v.alpha), 2.0f * cosf(th), FT_TOL(TOL * 4, TOL_FX));
		zassert_within(ft_si_i(v.beta), 2.0f * sinf(th), FT_TOL(TOL * 4, TOL_FX));
	}
}

ZTEST(foc_transforms, test_clarke_ignores_common_mode)
{
	struct foc_abc x = {.a = ft_i(1.5f), .b = ft_i(-0.25f), .c = ft_i(0.75f)};
	struct foc_abc y = {
		.a = ft_i(1.5f + 7.0f), .b = ft_i(-0.25f + 7.0f), .c = ft_i(0.75f + 7.0f)};
	struct foc_ab vx = foc_clarke(x);
	struct foc_ab vy = foc_clarke(y);
	struct foc_abc back = foc_inv_clarke(vx);
	float mean = (1.5f - 0.25f + 0.75f) / 3.0f;

	zassert_within(ft_si_i(vx.alpha), ft_si_i(vy.alpha), FT_TOL(TOL * 10, TOL_FX));
	zassert_within(ft_si_i(vx.beta), ft_si_i(vy.beta), FT_TOL(TOL * 10, TOL_FX));
	zassert_within(ft_si_i(back.a), 1.5f - mean, FT_TOL(TOL, TOL_FX));
	zassert_within(ft_si_i(back.b), -0.25f - mean, FT_TOL(TOL, TOL_FX));
	zassert_within(ft_si_i(back.c), 0.75f - mean, FT_TOL(TOL, TOL_FX));
}

ZTEST(foc_transforms, test_park_aligned)
{
	/* A vector rotating with theta is constant (A, 0) in dq. */
	for (float th = -PI_F; th < PI_F; th += 0.1f) {
		struct foc_dq dq = foc_park(foc_clarke(balanced(3.0f, th)), ft_sincos(th));

		zassert_within(ft_si_i(dq.d), 3.0f, FT_TOL(TOL * 10, 1e-4f));
		zassert_within(ft_si_i(dq.q), 0.0f, FT_TOL(TOL * 10, 1e-4f));
	}
}

ZTEST(foc_transforms, test_park_q_leads_d)
{
	ft_sincos_t sc = ft_sincos(0.3f);
	struct foc_ab ab = foc_inv_park((struct foc_dq){.d = ft_pu(0.0f), .q = ft_pu(1.0f)}, sc);

	zassert_within(ft_si_pu(ab.alpha), cosf(0.3f + PI_F / 2.0f), FT_TOL(TOL, TOL_FX));
	zassert_within(ft_si_pu(ab.beta), sinf(0.3f + PI_F / 2.0f), FT_TOL(TOL, TOL_FX));
}

ZTEST(foc_transforms, test_park_round_trip)
{
	struct foc_dq in = {.d = ft_pu(-0.7f), .q = ft_pu(1.3f)};

	for (float th = -4.0f; th < 4.0f; th += 0.25f) {
		ft_sincos_t sc = ft_sincos(th);
		struct foc_dq out = foc_park(foc_inv_park(in, sc), sc);

		/* Fixed: |sc| = 1 within the table's 4.8e-6, squared. */
		zassert_within(ft_si_pu(out.d), -0.7f, FT_TOL(TOL, TOL_FX * 2));
		zassert_within(ft_si_pu(out.q), 1.3f, FT_TOL(TOL, TOL_FX * 2));
	}
}

ZTEST(foc_transforms, test_limit_circle)
{
	struct foc_dq v;

	v = foc_limit_circle((struct foc_dq){.d = ft_pu(0.3f), .q = ft_pu(-0.4f)}, ft_pu(1.0f));
	zassert_equal(v.d, ft_pu(0.3f));
	zassert_equal(v.q, ft_pu(-0.4f));

	v = foc_limit_circle((struct foc_dq){.d = ft_pu(0.6f), .q = ft_pu(5.0f)}, ft_pu(1.0f));
	zassert_within(ft_si_pu(v.d), 0.6f, FT_TOL(TOL, TOL_FX));
	zassert_within(ft_si_pu(v.q), 0.8f, FT_TOL(TOL, TOL_FX));

	v = foc_limit_circle((struct foc_dq){.d = ft_pu(-2.0f), .q = ft_pu(2.0f)}, ft_pu(1.0f));
	zassert_within(ft_si_pu(v.d), -1.0f, FT_TOL(TOL, TOL_FX));
	zassert_within(ft_si_pu(v.q), 0.0f, FT_TOL(TOL, TOL_FX));

	zassert_equal(foc_q_limit(ft_pu(2.0f), ft_pu(1.0f)), ft_pu(0.0f));
}

ZTEST_SUITE(foc_transforms, NULL, NULL, NULL, NULL, NULL);
