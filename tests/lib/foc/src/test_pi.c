/*
 * SPDX-License-Identifier: MIT
 *
 * Shared by both cores (foc_test_core.h): plain per-unit numbers.
 */

#include <zephyr/ztest.h>
#include "foc_test_core.h"

/*
 * Fixed core: values scaled by 1/16 into the Q3.28 range (the PI is linear);
 * gains rounded to 31 bits, values to 2^-28.
 */
#define TOL   FT_TOL(1e-6f, 1e-6f)
#define SCALE FT_TOL(1.0f, 0.0625f)

#define P(x) ft_pu((x) * SCALE)
#define F(x) (ft_si_pu(x) / SCALE)

ZTEST(foc_pi, test_proportional)
{
	struct foc_pi pi;

	ft_pi_init(&pi, 2.0f, 0.0f, 1e-3f);
	zassert_within(F(foc_pi_step(&pi, P(0.25f), P(-10.0f), P(10.0f))), 0.5f, TOL);
	zassert_within(F(foc_pi_step(&pi, P(-1.0f), P(-10.0f), P(10.0f))), -2.0f, TOL);
	zassert_within(F(foc_pi_step(&pi, P(100.0f), P(-10.0f), P(10.0f))), 10.0f, TOL);
}

ZTEST(foc_pi, test_integral)
{
	struct foc_pi pi;
	ft_q u = 0.0f;

	ft_pi_init(&pi, 0.0f, 10.0f, 0.01f);
	for (int i = 0; i < 5; i++) {
		u = foc_pi_step(&pi, P(1.0f), P(-10.0f), P(10.0f));
	}
	zassert_within(F(u), 0.5f, TOL);
	zassert_within(F(pi.integ), 0.5f, TOL);
}

ZTEST(foc_pi, test_anti_windup)
{
	struct foc_pi pi;
	ft_q u;

	ft_pi_init(&pi, 0.1f, 100.0f, 1e-3f);

	/* Integrate up to the limit, then stay saturated for a long time. */
	for (int i = 0; i < 1000; i++) {
		u = foc_pi_step(&pi, P(5.0f), P(-1.0f), P(1.0f));
		zassert_true(pi.integ <= P(1.0f));
	}
	zassert_equal(u, P(1.0f));

	/* Error reverses: the output must leave the limit at once. */
	u = foc_pi_step(&pi, P(-0.5f), P(-1.0f), P(1.0f));
	zassert_true(u < P(1.0f), "u %f", (double)F(u));
	zassert_within(F(u), -0.05f + F(pi.integ), TOL);
}

/* An integration step that overshoots the limit must still reach it. */
ZTEST(foc_pi, test_integrator_reaches_limit)
{
	struct foc_pi pi;

	ft_pi_init(&pi, 0.0f, 200.0f, 1e-3f);
	foc_pi_reset(&pi, P(0.9f));
	zassert_equal(foc_pi_step(&pi, P(1.0f), P(-1.0f), P(1.0f)), P(1.0f));
	zassert_equal(pi.integ, P(1.0f));

	foc_pi_reset(&pi, P(-0.9f));
	zassert_equal(foc_pi_step(&pi, P(-1.0f), P(-1.0f), P(1.0f)), P(-1.0f));
	zassert_equal(pi.integ, P(-1.0f));

	/* With some kp: output lands on the limit, integrator = hi - p. */
	ft_pi_init(&pi, 0.25f, 500.0f, 1e-3f);
	foc_pi_reset(&pi, P(0.5f));
	zassert_within(F(foc_pi_step(&pi, P(1.0f), P(-1.0f), P(1.0f))), 1.0f, 1e-6f);
	zassert_within(F(pi.integ), 0.75f, 1e-6f);
}

ZTEST(foc_pi, test_shrinking_limit)
{
	struct foc_pi pi;
	ft_q u;

	ft_pi_init(&pi, 0.0f, 1.0f, 1e-3f);
	foc_pi_reset(&pi, P(0.8f));
	u = foc_pi_step(&pi, P(0.0f), P(-0.5f), P(0.5f));
	zassert_equal(u, P(0.5f));
	zassert_equal(pi.integ, P(0.5f));
}

ZTEST(foc_pi, test_reset_preload)
{
	struct foc_pi pi;

	ft_pi_init(&pi, 1.0f, 1.0f, 1e-3f);
	foc_pi_reset(&pi, P(0.3f));
	zassert_within(F(foc_pi_step(&pi, P(0.0f), P(-1.0f), P(1.0f))), 0.3f, TOL);
}

ZTEST_SUITE(foc_pi, NULL, NULL, NULL, NULL, NULL);
