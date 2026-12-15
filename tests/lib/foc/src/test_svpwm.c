/*
 * SPDX-License-Identifier: MIT
 *
 * Shared by both cores (foc_test_core.h); the float Q16 conversion at the end.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include "foc_test_core.h"

#define VBUS     24.0f
#define MAX_DUTY 0.95f

/* Fixed core: Q16 duties, one step is 24 V / 65536 = 0.37 mV. */
#define Q16_V (VBUS / 65536.0f)

ZTEST(foc_svpwm, test_zero_vector)
{
	struct ft_duty d =
		ft_duty_si(foc_svpwm((struct foc_ab){0}, ft_v(VBUS), ft_max_duty(MAX_DUTY)));

	zassert_equal(d.a, 0.5f);
	zassert_equal(d.b, 0.5f);
	zassert_equal(d.c, 0.5f);
}

ZTEST(foc_svpwm, test_vmax)
{
	/* max duty 1: classic linear limit Vbus / sqrt(3). Q16 max is 65535/65536. */
	zassert_within(ft_si_v(foc_svpwm_vmax(ft_v(VBUS), ft_max_duty(1.0f))), VBUS / sqrtf(3.0f),
		       FT_TOL(1e-5f, 2.0f * Q16_V));
	zassert_within(ft_si_v(foc_svpwm_vmax(ft_v(VBUS), ft_max_duty(0.5f))), 0.0f,
		       FT_TOL(1e-6f, 1e-6f));
}

ZTEST(foc_svpwm, test_linear_circle)
{
	ft_q vmax_c = foc_svpwm_vmax(ft_v(VBUS), ft_max_duty(MAX_DUTY));
	float vmax = ft_si_v(vmax_c);
	float hi_max = 0.0f;

	for (float th = -FT_PI_F; th < FT_PI_F; th += 0.01f) {
		ft_sincos_t sc = ft_sincos(th);
		struct foc_ab v = {.alpha = ft_v(vmax * ft_si_pu(sc.cos)),
				   .beta = ft_v(vmax * ft_si_pu(sc.sin))};
		ft_duty_t dc = foc_svpwm(v, ft_v(VBUS), ft_max_duty(MAX_DUTY));
		struct ft_duty d = ft_duty_si(dc);
		float hi = fmaxf(fmaxf(d.a, d.b), d.c);
		float lo = fminf(fminf(d.a, d.b), d.c);
		struct foc_ab back = foc_duty_to_ab(dc, ft_v(VBUS));

		zassert_true(hi <= MAX_DUTY + 1e-6f, "th %f hi %f", (double)th, (double)hi);
		hi_max = fmaxf(hi_max, hi);
		zassert_within(0.5f * (hi + lo), 0.5f, FT_TOL(1e-6f, 1.0f / 65536.0f));
		zassert_within(ft_si_v(back.alpha), ft_si_v(v.alpha), FT_TOL(1e-4f, 2.0f * Q16_V));
		zassert_within(ft_si_v(back.beta), ft_si_v(v.beta), FT_TOL(1e-4f, 2.0f * Q16_V));
	}

	/* The circle touches the limit at 30 deg + k * 60 deg. */
	zassert_within(hi_max, MAX_DUTY, 1e-4f, "hi_max %f", (double)hi_max);
}

ZTEST(foc_svpwm, test_overmodulation_clamps)
{
	float vmax = ft_si_v(foc_svpwm_vmax(ft_v(VBUS), ft_max_duty(MAX_DUTY)));
	/* The fixed core clamps to max_duty in Q16 (62259 = 0.949997). */
	float hi = ft_duty_si(ft_duty_core(MAX_DUTY, 0.5f, 0.5f)).a;
	float lo = 1.0f - hi;

	for (float th = -FT_PI_F; th < FT_PI_F; th += 0.05f) {
		struct foc_ab v = {.alpha = ft_v(3.0f * vmax * cosf(th)),
				   .beta = ft_v(3.0f * vmax * sinf(th))};
		struct ft_duty d = ft_duty_si(foc_svpwm(v, ft_v(VBUS), ft_max_duty(MAX_DUTY)));

		zassert_true(d.a >= lo && d.a <= hi);
		zassert_true(d.b >= lo && d.b <= hi);
		zassert_true(d.c >= lo && d.c <= hi);
	}
}

ZTEST(foc_svpwm, test_duty_to_ab_ignores_common_mode)
{
	ft_duty_t d = ft_duty_core(0.7f, 0.4f, 0.5f);
	ft_duty_t e = ft_duty_core(0.8f, 0.5f, 0.6f);
	struct foc_ab vd = foc_duty_to_ab(d, ft_v(VBUS));
	struct foc_ab ve = foc_duty_to_ab(e, ft_v(VBUS));

	/* v_a = (d_a - mean) * Vbus = (0.7 - 0.5333) * 24 = 4 V */
	zassert_within(ft_si_v(vd.alpha), 4.0f, FT_TOL(1e-5f, 2.0f * Q16_V));
	zassert_within(ft_si_v(vd.alpha), ft_si_v(ve.alpha), FT_TOL(1e-5f, 2.0f * Q16_V));
	zassert_within(ft_si_v(vd.beta), ft_si_v(ve.beta), FT_TOL(1e-5f, 2.0f * Q16_V));
}

#if !FT_FIXED
/* Q16 duties for the power stage: rounded to nearest, saturating, exact back. */
ZTEST(foc_svpwm, test_duty_q16)
{
	zassert_equal(foc_q16_from_duty(0.0f), 0U);
	zassert_equal(foc_q16_from_duty(0.5f), 32768U);
	zassert_equal(foc_q16_from_duty(0.25f), 16384U);
	zassert_equal(foc_q16_from_duty(0.95f), 62259U); /* 62259.2 */
	zassert_equal(foc_q16_from_duty(0.3f), 19661U);  /* 19660.8 */
	zassert_equal(foc_q16_from_duty(1.0f), 65535U);
	zassert_equal(foc_q16_from_duty(65535.4f / 65536.0f), 65535U);
	zassert_equal(foc_q16_from_duty(-0.1f), 0U);
	zassert_equal(foc_q16_from_duty(1.1f), 65535U);
	zassert_equal(foc_q16_from_duty(0.4f / 65536.0f), 0U);
	zassert_equal(foc_q16_from_duty(0.6f / 65536.0f), 1U);

	for (uint32_t q = 0U; q <= UINT16_MAX; q++) {
		zassert_equal(foc_q16_from_duty(foc_duty_from_q16((uint16_t)q)), q, "q %u", q);
	}

	/* Error of a duty in [0, 1): at most half a step. */
	for (float d = 0.0f; d < 1.0f; d += 0.000731f) {
		float e = foc_duty_from_q16(foc_q16_from_duty(d)) - d;

		zassert_true(fabsf(e) <= 0.5f / 65536.0f + 1e-7f, "d %f e %e", (double)d,
			     (double)e);
	}

	struct foc_duty_q16 q = foc_duty_q16((struct foc_abc){.a = 0.25f, .b = 0.5f, .c = 0.75f});

	zassert_equal(q.a, 16384U);
	zassert_equal(q.b, 32768U);
	zassert_equal(q.c, 49152U);
}
#endif /* !FT_FIXED */

ZTEST_SUITE(foc_svpwm, NULL, NULL, NULL, NULL, NULL);
