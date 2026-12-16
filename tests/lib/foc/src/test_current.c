/*
 * SPDX-License-Identifier: MIT
 *
 * Shared by both cores (foc_test_core.h).
 */

#include <math.h>
#include <zephyr/ztest.h>
#include "foc_test_core.h"

#define VBUS     24.0f
#define MAX_DUTY 0.95f
#define TS       50e-6f
#define KP       10.0f
#define KI       20000.0f
/* A large current reference: 100 A is beyond the fixed range (8 x 10 A). */
#define I_BIG    FT_TOL(100.0f, 50.0f)

/* Fixed core: Q16 duties, one step is 24 V / 65536 = 0.37 mV. */
#define Q16_V (VBUS / 65536.0f)

static struct foc_abc zero_i(void)
{
	return (struct foc_abc){0};
}

static float wrap(float x)
{
	return x - 2.0f * FT_PI_F * roundf(x / (2.0f * FT_PI_F));
}

static ft_duty_t step(struct foc_current *c, float th, float w, float ref_d, float ref_q)
{
	return foc_current_step(c, zero_i(), ft_v(VBUS), ft_ang(th), ft_w(w),
				(struct foc_dq){.d = ft_i(ref_d), .q = ft_i(ref_q)});
}

ZTEST(foc_current, test_zero_ref_zero_voltage)
{
	struct foc_current c;
	struct ft_duty d;

	ft_current_init(&c, KP, KI, TS, MAX_DUTY, 1.5f * TS);
	d = ft_duty_si(step(&c, 0.3f, 100.0f, 0.0f, 0.0f));
	zassert_equal(d.a, 0.5f);
	zassert_equal(d.b, 0.5f);
	zassert_equal(d.c, 0.5f);
}

/* Measured current is reported in the rotor frame. */
ZTEST(foc_current, test_measured_park)
{
	struct foc_current c;
	const float th = 0.7f;
	struct foc_abc i = foc_inv_clarke(
		foc_inv_park((struct foc_dq){.d = ft_i(0.2f), .q = ft_i(-1.1f)}, ft_sincos(th)));

	ft_current_init(&c, KP, KI, TS, MAX_DUTY, 0.0f);
	(void)foc_current_step(&c, i, ft_v(VBUS), ft_ang(th), ft_w(0.0f), (struct foc_dq){0});
	zassert_within(ft_si_i(c.i.d), 0.2f, FT_TOL(1e-5f, 1e-4f));
	zassert_within(ft_si_i(c.i.q), -1.1f, FT_TOL(1e-5f, 1e-4f));
}

/* The applied voltage points along q, rotated by the angle advance. */
ZTEST(foc_current, test_angle_advance)
{
	struct foc_current c;
	const float th = 1.0f, w = 1000.0f, t_adv = 1.5f * TS;
	struct foc_ab v;

	ft_current_init(&c, KP, KI, TS, MAX_DUTY, t_adv);
	v = foc_duty_to_ab(step(&c, th, w, 0.0f, 0.5f), ft_v(VBUS));

	float va = ft_si_v(v.alpha), vb = ft_si_v(v.beta);
	float ang = atan2f(vb, va);
	float expect = th + w * t_adv + 0.5f * FT_PI_F;

	zassert_true(c.v.q > 0 && c.v.d == 0);
	/* Fixed: Q16 duties on a 5 V vector, 1e-4 rad. */
	zassert_within(wrap(ang - expect), 0.0f, FT_TOL(1e-4f, 1e-3f), "ang %f", (double)ang);
	zassert_within(hypotf(va, vb), ft_si_v(c.v.q), FT_TOL(1e-4f, 2.0f * Q16_V));
}

/* Large references: the voltage stays on the SVPWM circle, d first. */
ZTEST(foc_current, test_voltage_limit_d_first)
{
	struct foc_current c;
	const float vmax = ft_si_v(foc_svpwm_vmax(ft_v(VBUS), ft_max_duty(MAX_DUTY)));
	const float lo = 1.0f - ft_duty_si(ft_duty_core(MAX_DUTY, 0.5f, 0.5f)).a;
	struct ft_duty d;

	ft_current_init(&c, KP, KI, TS, MAX_DUTY, 0.0f);
	for (int k = 0; k < 50; k++) {
		d = ft_duty_si(step(&c, 0.0f, 0.0f, 0.1f, I_BIG));
		zassert_true(hypotf(ft_si_v(c.v.d), ft_si_v(c.v.q)) <=
			     vmax * (1.0f + FT_TOL(1e-6f, 1e-6f)));
		zassert_true(d.a <= MAX_DUTY && d.a >= lo);
	}
	zassert_true(c.v.d > 0 && ft_si_v(c.v.d) < vmax);
	zassert_within(hypotf(ft_si_v(c.v.d), ft_si_v(c.v.q)), vmax, FT_TOL(1e-4f, 1e-5f),
		       "q takes what d leaves");

	for (int k = 0; k < 50; k++) {
		(void)step(&c, 0.0f, 0.0f, I_BIG, I_BIG);
	}
	zassert_within(ft_si_v(c.v.d), vmax, FT_TOL(1e-5f, 1e-6f));
	zassert_within(ft_si_v(c.v.q), 0.0f, FT_TOL(1e-5f, 1e-6f));
}

/* After saturation the integrators sit at the limit, not beyond it. */
ZTEST(foc_current, test_no_windup)
{
	const ft_q vmax = foc_svpwm_vmax(ft_v(VBUS), ft_max_duty(MAX_DUTY));
	struct foc_current c;

	ft_current_init(&c, KP, KI, TS, MAX_DUTY, 0.0f);
	for (int k = 0; k < 1000; k++) {
		(void)step(&c, 0.0f, 0.0f, 0.0f, I_BIG);
	}
	zassert_true(c.q.integ <= vmax);
	/* Reference to 0 with the current at 0: the output drops at once. */
	(void)step(&c, 0.0f, 0.0f, 0.0f, 0.0f);
	zassert_true(c.v.q <= vmax);
	foc_current_reset(&c);
	zassert_equal(c.d.integ, 0);
	zassert_equal(c.q.integ, 0);
}

#if FT_FIXED
ZTEST(foc_current, test_init_sanitizes)
{
	struct foc_current c;
	struct foc_pi_gains g = {ft_gain(1.0), ft_gain(0.1)};

	foc_current_init(&c, g, 1000U, -5);
	zassert_equal(c.max_duty, 32768U);
	zassert_equal(c.k_adv.m, 0);
	foc_current_init(&c, g, 65535U, INT32_MIN);
	zassert_equal(c.max_duty, 65535U);
	zassert_equal(c.k_adv.m, 0);
}
#else
ZTEST(foc_current, test_init_sanitizes)
{
	struct foc_current c;
	const struct foc_pi_gains g = {.kp = KP, .ki = KI};

	foc_current_init(&c, g, TS, NAN, NAN);
	zassert_equal(c.max_duty, 0.5f);
	zassert_equal(c.t_adv, 0.0f);
	foc_current_init(&c, g, TS, 2.0f, -1.0f);
	zassert_equal(c.max_duty, 1.0f);
	zassert_equal(c.t_adv, 0.0f);
}
#endif

ZTEST_SUITE(foc_current, NULL, NULL, NULL, NULL, NULL);
