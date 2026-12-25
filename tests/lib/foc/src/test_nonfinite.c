/*
 * SPDX-License-Identifier: MIT
 *
 * Non-finite and extreme inputs: every function that keeps state, sets a
 * limit or produces duties must return finite values in its documented range.
 */

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>
#include <pmsm/motors/fit1036.h>

/* NaN, Inf, overflow when squared or scaled, outside the sincos range, and
 * underflow: smallest normal and subnormal numbers.
 */
static const float bad[] = {NAN,   -NAN,   INFINITY,     -INFINITY,    FLT_MAX, -FLT_MAX,
			    1e30f, -1e30f, 3001.0f,      -3001.0f,     FLT_MIN, -FLT_MIN,
			    -0.0f, 1e20f,  FLT_TRUE_MIN, -FLT_TRUE_MIN};

#define N_BAD ARRAY_SIZE(bad)

static bool in_range(float x, float lo, float hi)
{
	return isfinite(x) && x >= lo && x <= hi;
}

ZTEST(foc_nonfinite, test_sanitizef)
{
	zassert_equal(foc_sanitizef(NAN, 2.0f), 0.0f);
	zassert_equal(foc_sanitizef(INFINITY, 2.0f), 2.0f);
	zassert_equal(foc_sanitizef(-INFINITY, 2.0f), -2.0f);
	zassert_equal(foc_sanitizef(1.5f, 2.0f), 1.5f);
}

ZTEST(foc_nonfinite, test_wrap_pi)
{
	for (size_t i = 0; i < N_BAD; i++) {
		float r = foc_wrap_pi(bad[i]);

		zassert_true(in_range(r, -FOC_PI_F, FOC_PI_F), "x %e -> %e", (double)bad[i],
			     (double)r);
	}
	zassert_equal(foc_wrap_pi(NAN), 0.0f);
	zassert_equal(foc_wrap_pi(INFINITY), 0.0f);
}

ZTEST(foc_nonfinite, test_sincos)
{
	for (size_t i = 0; i < N_BAD; i++) {
		struct foc_sincos sc = foc_sincos(bad[i]);

		zassert_true(in_range(sc.sin, -1.0f, 1.0f), "x %e", (double)bad[i]);
		zassert_true(in_range(sc.cos, -1.0f, 1.0f), "x %e", (double)bad[i]);
	}

	struct foc_sincos sc = foc_sincos(NAN);

	zassert_equal(sc.sin, 0.0f);
	zassert_equal(sc.cos, 1.0f);
}

ZTEST(foc_nonfinite, test_sincos_bounded)
{
	for (float x = -FOC_SINCOS_MAX_ARG; x <= FOC_SINCOS_MAX_ARG; x += 0.0137f) {
		struct foc_sincos sc = foc_sincos(x);

		zassert_true(fabsf(sc.sin) <= 1.0f && fabsf(sc.cos) <= 1.0f, "x %f", (double)x);
	}
}

ZTEST(foc_nonfinite, test_limit_circle)
{
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			struct foc_dq v =
				foc_limit_circle((struct foc_dq){.d = bad[i], .q = bad[j]}, 2.0f);

			zassert_true(in_range(v.d, -2.0f, 2.0f));
			zassert_true(in_range(v.q, -2.0f, 2.0f));
			zassert_true(v.d * v.d + v.q * v.q <= 4.0f * (1.0f + 1e-6f));
		}
		/* Bad vmax: result finite; NaN or negative vmax means 0. */
		struct foc_dq v = foc_limit_circle((struct foc_dq){.d = 1.0f, .q = 1.0f}, bad[i]);

		zassert_true(isfinite(v.d) && isfinite(v.q), "vmax %e", (double)bad[i]);
	}
	struct foc_dq v = foc_limit_circle((struct foc_dq){.d = NAN, .q = NAN}, 2.0f);

	zassert_equal(v.d, 0.0f);
	zassert_equal(v.q, 0.0f);
	v = foc_limit_circle((struct foc_dq){.d = 1.0f, .q = 1.0f}, NAN);
	zassert_equal(v.d, 0.0f);
	zassert_equal(v.q, 0.0f);
}

ZTEST(foc_nonfinite, test_q_limit)
{
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			float q = foc_q_limit(bad[i], bad[j]);

			zassert_true(in_range(q, 0.0f, FLT_MAX));
		}
	}
}

ZTEST(foc_nonfinite, test_svpwm_vmax)
{
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			zassert_true(in_range(foc_svpwm_vmax(bad[i], bad[j]), 0.0f, FLT_MAX));
		}
		zassert_true(in_range(foc_svpwm_vmax(bad[i], 0.95f), 0.0f, FLT_MAX));
		zassert_true(in_range(foc_svpwm_vmax(24.0f, bad[i]), 0.0f, FLT_MAX));
	}
	zassert_equal(foc_svpwm_vmax(NAN, 0.95f), 0.0f);
	zassert_equal(foc_svpwm_vmax(-24.0f, 0.95f), 0.0f);
}

ZTEST(foc_nonfinite, test_svpwm)
{
	const float good[] = {0.0f, 3.0f, -5.0f};

	for (size_t i = 0; i < N_BAD + 3; i++) {
		float a = i < N_BAD ? bad[i] : good[i - N_BAD];

		for (size_t j = 0; j < N_BAD + 3; j++) {
			float b = j < N_BAD ? bad[j] : good[j - N_BAD];
			struct foc_ab v = {.alpha = a, .beta = b};
			const float vb[] = {24.0f, NAN, 0.0f, -24.0f, INFINITY, FLT_MIN};
			const float md[] = {0.95f, NAN, INFINITY, -1.0f, 2.0f};

			for (size_t k = 0; k < ARRAY_SIZE(vb); k++) {
				for (size_t m = 0; m < ARRAY_SIZE(md); m++) {
					struct foc_abc d = foc_svpwm(v, vb[k], md[m]);

					zassert_true(in_range(d.a, 0.0f, 1.0f) &&
							     in_range(d.b, 0.0f, 1.0f) &&
							     in_range(d.c, 0.0f, 1.0f),
						     "v %e %e vbus %e md %e", (double)a, (double)b,
						     (double)vb[k], (double)md[m]);
				}
			}
		}
	}
}

ZTEST(foc_nonfinite, test_duty_q16)
{
	for (size_t i = 0; i < N_BAD; i++) {
		struct foc_duty_q16 q = foc_duty_q16(
			(struct foc_abc){.a = bad[i], .b = 0.5f, .c = bad[N_BAD - 1U - i]});

		zassert_equal(q.b, 32768U, "x %e", (double)bad[i]);
		zassert_equal(q.a, foc_q16_from_duty(bad[i]));
		zassert_equal(q.c, foc_q16_from_duty(bad[N_BAD - 1U - i]));
	}
	zassert_equal(foc_q16_from_duty(NAN), 32768U);
	zassert_equal(foc_q16_from_duty(-NAN), 32768U);
	zassert_equal(foc_q16_from_duty(INFINITY), 65535U);
	zassert_equal(foc_q16_from_duty(FLT_MAX), 65535U);
	zassert_equal(foc_q16_from_duty(-INFINITY), 0U);
	zassert_equal(foc_q16_from_duty(-FLT_MAX), 0U);
	zassert_equal(foc_q16_from_duty(FLT_TRUE_MIN), 0U);
	zassert_equal(foc_q16_from_duty(-0.0f), 0U);
}

ZTEST(foc_nonfinite, test_svpwm_zero_voltage_cases)
{
	struct foc_ab v = {.alpha = 5.0f, .beta = -3.0f};
	const float vb[] = {NAN, 0.0f, -24.0f, 0.05f};
	struct foc_abc d;

	for (size_t k = 0; k < ARRAY_SIZE(vb); k++) {
		d = foc_svpwm(v, vb[k], 0.95f);
		zassert_true(d.a == 0.5f && d.b == 0.5f && d.c == 0.5f, "vbus %e", (double)vb[k]);
	}
	d = foc_svpwm(v, 24.0f, NAN);
	zassert_true(d.a == 0.5f && d.b == 0.5f && d.c == 0.5f);
	d = foc_svpwm((struct foc_ab){.alpha = NAN, .beta = NAN}, 24.0f, 0.95f);
	zassert_true(d.a == 0.5f && d.b == 0.5f && d.c == 0.5f);
}

ZTEST(foc_nonfinite, test_pi)
{
	struct foc_pi pi;

	for (size_t i = 0; i < N_BAD; i++) {
		foc_pi_init(&pi, (struct foc_pi_gains){.kp = 2.0f, .ki = 100.0f}, 1e-3f);
		foc_pi_reset(&pi, 0.25f);
		for (int n = 0; n < 3; n++) {
			float u = foc_pi_step(&pi, bad[i], -1.0f, 1.0f);

			zassert_true(in_range(u, -1.0f, 1.0f), "err %e", (double)bad[i]);
			zassert_true(in_range(pi.integ, -1.0f, 1.0f));
		}
	}

	/* NaN error holds the integrator. */
	foc_pi_init(&pi, (struct foc_pi_gains){.kp = 2.0f, .ki = 100.0f}, 1e-3f);
	foc_pi_reset(&pi, 0.25f);
	zassert_equal(foc_pi_step(&pi, NAN, -1.0f, 1.0f), 0.25f);
	zassert_equal(pi.integ, 0.25f);

	/* Inf error saturates in its own direction, also with kp = 0. */
	foc_pi_init(&pi, (struct foc_pi_gains){.kp = 0.0f, .ki = 100.0f}, 1e-3f);
	zassert_equal(foc_pi_step(&pi, INFINITY, -1.0f, 1.0f), 1.0f);
	zassert_equal(foc_pi_step(&pi, -INFINITY, -1.0f, 1.0f), -1.0f);
}

ZTEST(foc_nonfinite, test_pi_init_and_reset)
{
	struct foc_pi pi;

	for (size_t i = 0; i < N_BAD; i++) {
		foc_pi_init(&pi, (struct foc_pi_gains){.kp = bad[i], .ki = bad[i]}, bad[i]);
		zassert_true(in_range(pi.kp, 0.0f, FLT_MAX));
		zassert_true(in_range(pi.ki_ts, 0.0f, FLT_MAX));
		zassert_true(in_range(foc_pi_step(&pi, 1.0f, -1.0f, 1.0f), -1.0f, 1.0f));

		foc_pi_reset(&pi, bad[i]);
		zassert_true(in_range(pi.integ, -FLT_MAX, FLT_MAX));
	}
	foc_pi_reset(&pi, NAN);
	zassert_equal(pi.integ, 0.0f);
}

ZTEST(foc_nonfinite, test_gains)
{
	for (size_t i = 0; i < N_BAD; i++) {
		struct foc_pi_gains g[] = {
			foc_gains_current(bad[i], 1e-3f, 1000.0f),
			foc_gains_current(1.0f, bad[i], 1000.0f),
			foc_gains_current(1.0f, 1e-3f, bad[i]),
			foc_gains_speed(bad[i], 0.18f, 10.0f),
			foc_gains_speed(6e-6f, bad[i], 10.0f),
			foc_gains_speed(6e-6f, 0.18f, bad[i]),
		};

		for (size_t k = 0; k < ARRAY_SIZE(g); k++) {
			zassert_true(in_range(g[k].kp, 0.0f, FLT_MAX), "in %e k %zu",
				     (double)bad[i], k);
			zassert_true(in_range(g[k].ki, 0.0f, FLT_MAX), "in %e k %zu",
				     (double)bad[i], k);
		}
	}
	struct foc_pi_gains g = foc_gains_speed(6e-6f, 0.0f, 10.0f);

	zassert_true(g.kp == 0.0f && g.ki == 0.0f);
}

ZTEST(foc_nonfinite, test_current_step)
{
	const float good[] = {0.0f, 1.0f, -2.0f};
	struct foc_current c;

	for (size_t i = 0; i < N_BAD + 3; i++) {
		float x = i < N_BAD ? bad[i] : good[i - N_BAD];
		/* Each input bad in turn, the others good. */
		struct {
			struct foc_abc i;
			float vbus, theta, omega;
			struct foc_dq ref;
		} cases[] = {
			{{x, 0.1f, -0.1f}, 24.0f, 0.5f, 100.0f, {0.0f, 1.0f}},
			{{0.1f, x, x}, 24.0f, 0.5f, 100.0f, {0.0f, 1.0f}},
			{{0.1f, 0.0f, -0.1f}, x, 0.5f, 100.0f, {0.0f, 1.0f}},
			{{0.1f, 0.0f, -0.1f}, 24.0f, x, 100.0f, {0.0f, 1.0f}},
			{{0.1f, 0.0f, -0.1f}, 24.0f, 0.5f, x, {0.0f, 1.0f}},
			{{0.1f, 0.0f, -0.1f}, 24.0f, 0.5f, 100.0f, {x, x}},
		};

		for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
			foc_current_init(&c, (struct foc_pi_gains){.kp = 5.0f, .ki = 1e4f}, 50e-6f,
					 0.95f, 75e-6f);
			for (int n = 0; n < 3; n++) {
				struct foc_abc d = foc_current_step(&c, cases[k].i, cases[k].vbus,
								    cases[k].theta, cases[k].omega,
								    cases[k].ref);

				zassert_true(in_range(d.a, 0.05f, 0.95f) &&
						     in_range(d.b, 0.05f, 0.95f) &&
						     in_range(d.c, 0.05f, 0.95f),
					     "x %e case %zu", (double)x, k);
				zassert_true(isfinite(c.v.d) && isfinite(c.v.q));
				zassert_true(isfinite(c.d.integ) && isfinite(c.q.integ));
			}
		}
	}
}

/*
 * A bad speed only affects the angle advance: NaN counts as 0, so the
 * duties equal those for omega = 0. Also with t_adv = 0, where Inf * 0 is
 * NaN.
 */
ZTEST(foc_nonfinite, test_current_bad_speed_is_zero_advance)
{
	const struct foc_pi_gains g = {.kp = 5.0f, .ki = 1e4f};
	const struct foc_abc i = {.a = 0.1f, .b = 0.0f, .c = -0.1f};
	const struct foc_dq ref = {.d = 0.0f, .q = 1.0f};
	const float t_adv[] = {75e-6f, 0.0f};

	for (size_t t = 0; t < ARRAY_SIZE(t_adv); t++) {
		struct foc_current c0, c1;
		const float w_bad[] = {NAN, -NAN};

		for (size_t k = 0; k < ARRAY_SIZE(w_bad); k++) {
			foc_current_init(&c0, g, 50e-6f, 0.95f, t_adv[t]);
			foc_current_init(&c1, g, 50e-6f, 0.95f, t_adv[t]);

			struct foc_abc d0 = foc_current_step(&c0, i, 24.0f, 0.5f, 0.0f, ref);
			struct foc_abc d1 = foc_current_step(&c1, i, 24.0f, 0.5f, w_bad[k], ref);

			zassert_true(d0.a == d1.a && d0.b == d1.b && d0.c == d1.c,
				     "t_adv %e: %f %f %f vs %f %f %f", (double)t_adv[t],
				     (double)d0.a, (double)d0.b, (double)d0.c, (double)d1.a,
				     (double)d1.b, (double)d1.c);
		}

		/* +-Inf speed with t_adv = 0: no advance at all. */
		if (t_adv[t] == 0.0f) {
			foc_current_init(&c0, g, 50e-6f, 0.95f, 0.0f);
			foc_current_init(&c1, g, 50e-6f, 0.95f, 0.0f);

			struct foc_abc d0 = foc_current_step(&c0, i, 24.0f, 0.5f, 0.0f, ref);
			struct foc_abc d1 = foc_current_step(&c1, i, 24.0f, 0.5f, INFINITY, ref);

			zassert_true(d0.a == d1.a && d0.b == d1.b && d0.c == d1.c);
		}
	}
}

/*
 * The linear transforms propagate NaN and Inf on purpose (header comment):
 * a broken measurement must stay visible to the fault checks.
 */
ZTEST(foc_nonfinite, test_linear_transforms_propagate)
{
	const float nonfinite[] = {NAN, INFINITY, -INFINITY};
	struct foc_sincos sc = foc_sincos(0.3f);

	for (size_t i = 0; i < ARRAY_SIZE(nonfinite); i++) {
		float x = nonfinite[i];
		struct foc_ab ab = foc_clarke((struct foc_abc){.a = x, .b = 0.1f, .c = 0.2f});
		struct foc_abc abc = foc_inv_clarke((struct foc_ab){.alpha = x, .beta = 0.1f});
		struct foc_dq dq = foc_park((struct foc_ab){.alpha = x, .beta = 0.1f}, sc);
		struct foc_ab iab = foc_inv_park((struct foc_dq){.d = x, .q = 0.1f}, sc);
		struct foc_ab vab =
			foc_duty_to_ab((struct foc_abc){.a = x, .b = 0.5f, .c = 0.5f}, 24.0f);
		struct foc_ab vbus =
			foc_duty_to_ab((struct foc_abc){.a = 0.6f, .b = 0.5f, .c = 0.4f}, x);

		zassert_false(isfinite(ab.alpha), "clarke %e", (double)x);
		zassert_false(isfinite(abc.a), "inv_clarke %e", (double)x);
		zassert_false(isfinite(dq.d) && isfinite(dq.q), "park %e", (double)x);
		zassert_false(isfinite(iab.alpha) && isfinite(iab.beta), "inv_park %e", (double)x);
		zassert_false(isfinite(vab.alpha), "duty_to_ab duty %e", (double)x);
		zassert_false(isfinite(vbus.alpha), "duty_to_ab vbus %e", (double)x);
	}
	/* Finite overflow becomes Inf, also visible. */
	zassert_false(isfinite(foc_clarke((struct foc_abc){.a = FLT_MAX, .b = -FLT_MAX}).alpha));
}

/*
 * foc_pos_diff() is linear in the angles: a non-finite angle gives a
 * non-finite difference (NaN stays NaN), each angle alone and both.
 */
ZTEST(foc_nonfinite, test_pos_diff)
{
	for (size_t i = 0; i < N_BAD; i++) {
		float x = bad[i];

		for (int k = 0; k <= 2; k++) {
			float a = (k == 0 || k == 2) ? x : 0.5f;
			float b = (k == 1 || k == 2) ? x : -0.5f;
			float d = foc_pos_diff(5U, a, UINT32_MAX, b);

			if (isnan(x)) {
				zassert_true(isnan(d), "x %e arg %d", (double)x, k);
			} else if (isinf(x)) {
				zassert_false(isfinite(d), "x %e arg %d", (double)x, k);
			}
		}
	}
}

ZTEST(foc_nonfinite, test_clampf_inf)
{
	zassert_equal(foc_clampf(INFINITY, -1.0f, 1.0f), 1.0f);
	zassert_equal(foc_clampf(-INFINITY, -1.0f, 1.0f), -1.0f);
	zassert_equal(foc_clampf(FLT_TRUE_MIN, 0.0f, 1.0f), FLT_TRUE_MIN);
}

/* Kt is a plain product; foc_gains_speed() rejects whatever it yields. */
ZTEST(foc_nonfinite, test_torque_constant_into_gains)
{
	const unsigned int pp[] = {0U, 1U, 11U, UINT_MAX};

	zassert_true(isnan(foc_torque_constant(NAN, 11)));
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t k = 0; k < ARRAY_SIZE(pp); k++) {
			struct foc_pi_gains g =
				foc_gains_speed(6e-6f, foc_torque_constant(bad[i], pp[k]), 10.0f);

			zassert_true(in_range(g.kp, 0.0f, FLT_MAX) && in_range(g.ki, 0.0f, FLT_MAX),
				     "psi %e pp %u", (double)bad[i], pp[k]);
		}
	}
}

/* Extreme gains, errors and finite limits: no overflow escapes. */
ZTEST(foc_nonfinite, test_pi_extreme)
{
	const float gains[] = {0.0f, 1.0f, 1e20f, FLT_MAX};
	const float lims[] = {0.0f, 1.0f, 1e30f, FLT_MAX};
	struct foc_pi pi;

	for (size_t a = 0; a < ARRAY_SIZE(gains); a++) {
		for (size_t b = 0; b < ARRAY_SIZE(gains); b++) {
			for (size_t l = 0; l < ARRAY_SIZE(lims); l++) {
				float lim = lims[l];

				foc_pi_init(&pi,
					    (struct foc_pi_gains){.kp = gains[a], .ki = gains[b]},
					    1.0f);
				for (size_t i = 0; i < N_BAD; i++) {
					float u = foc_pi_step(&pi, bad[i], -lim, lim);

					zassert_true(in_range(u, -lim, lim),
						     "kp %e ki %e lim %e err %e", (double)gains[a],
						     (double)gains[b], (double)lim, (double)bad[i]);
					zassert_true(in_range(pi.integ, -lim, lim));
				}
			}
		}
	}
}

ZTEST(foc_nonfinite, test_current_init)
{
	struct foc_current c;

	for (size_t i = 0; i < N_BAD; i++) {
		foc_current_init(&c, (struct foc_pi_gains){.kp = bad[i], .ki = bad[i]}, bad[i],
				 bad[i], bad[i]);
		zassert_true(in_range(c.max_duty, 0.5f, 1.0f), "%e", (double)bad[i]);
		zassert_true(in_range(c.t_adv, 0.0f, FLT_MAX));
		zassert_true(in_range(c.d.kp, 0.0f, FLT_MAX) && in_range(c.d.ki_ts, 0.0f, FLT_MAX));

		struct foc_abc d = foc_current_step(&c, (struct foc_abc){.a = 1.0f}, 24.0f, 0.5f,
						    100.0f, (struct foc_dq){.q = 1.0f});

		zassert_true(in_range(d.a, 0.0f, 1.0f) && in_range(d.b, 0.0f, 1.0f) &&
			     in_range(d.c, 0.0f, 1.0f));
	}
	foc_current_init(&c, (struct foc_pi_gains){0}, 1e-4f, INFINITY, INFINITY);
	zassert_equal(c.max_duty, 1.0f);
	zassert_equal(c.t_adv, 0.0f);
}

/* Every input bad at once, with extreme gains: duties and state stay finite. */
ZTEST(foc_nonfinite, test_current_step_all_bad)
{
	const float gains[] = {1.0f, FLT_MAX};
	struct foc_current c;

	for (size_t gi = 0; gi < ARRAY_SIZE(gains); gi++) {
		for (size_t i = 0; i < N_BAD; i++) {
			float x = bad[i];

			foc_current_init(&c,
					 (struct foc_pi_gains){.kp = gains[gi], .ki = gains[gi]},
					 50e-6f, 0.95f, 75e-6f);
			for (size_t j = 0; j < N_BAD; j++) {
				float y = bad[j];
				struct foc_abc d = foc_current_step(&c, (struct foc_abc){x, y, x},
								    y, x, y, (struct foc_dq){x, y});

				zassert_true(in_range(d.a, 0.05f, 0.95f) &&
						     in_range(d.b, 0.05f, 0.95f) &&
						     in_range(d.c, 0.05f, 0.95f),
					     "x %e y %e", (double)x, (double)y);
				zassert_true(isfinite(c.v.d) && isfinite(c.v.q));
				zassert_true(isfinite(c.d.integ) && isfinite(c.q.integ));
			}
		}
	}
}

static bool ab_in(struct foc_ab x, float lim)
{
	return in_range(x.alpha, -lim, lim) && in_range(x.beta, -lim, lim);
}

static bool obs_ok(const struct foc_obs *o)
{
	return ab_in(o->i, o->i_lim) && ab_in(o->e, o->v_lim) && ab_in(o->err, 2.0f * o->i_lim) &&
	       isfinite(o->a) && isfinite(o->b) && isfinite(o->g_i) && isfinite(o->g_e) &&
	       isfinite(o->ts_half);
}

/* Each init argument bad in turn: either a valid observer or an inert one. */
ZTEST(foc_nonfinite, test_obs_init)
{
	const float good[] = {3.6f, 1.5e-3f, 50e-6f, 2000.0f, 6.0f, 48.0f};

	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t k = 0; k <= ARRAY_SIZE(good); k++) {
			float a[ARRAY_SIZE(good)];
			struct foc_obs o;

			for (size_t n = 0; n < ARRAY_SIZE(good); n++) {
				a[n] = (n == k || k == ARRAY_SIZE(good)) ? bad[i] : good[n];
			}
			foc_obs_init(&o, a[0], a[1], a[2], a[3], a[4], a[5]);
			zassert_true(obs_ok(&o), "x %e arg %zu", (double)bad[i], k);
			for (int n = 0; n < 3; n++) {
				struct foc_ab e = foc_obs_step(&o, (struct foc_ab){1.0f, -1.0f},
							       (struct foc_ab){5.0f, 2.0f}, 500.0f);

				zassert_true(ab_in(e, FLT_MAX) && obs_ok(&o), "x %e arg %zu",
					     (double)bad[i], k);
			}
		}
	}
	/* Inert observer: estimates stay 0. */
	struct foc_obs o;

	foc_obs_init(&o, 3.6f, 0.0f, 50e-6f, 2000.0f, 6.0f, 48.0f);
	struct foc_ab e =
		foc_obs_step(&o, (struct foc_ab){1.0f, 1.0f}, (struct foc_ab){5.0f, 0.0f}, 100.0f);

	zassert_true(e.alpha == 0.0f && e.beta == 0.0f && o.i.alpha == 0.0f);
}

/* Each step input bad in turn, then all at once; state stays in its limits. */
ZTEST(foc_nonfinite, test_obs_step)
{
	struct foc_obs o;

	for (size_t i = 0; i < N_BAD; i++) {
		float x = bad[i];
		struct {
			struct foc_ab i, v;
			float w;
		} cases[] = {
			{{x, 0.5f}, {5.0f, 2.0f}, 500.0f}, {{0.5f, x}, {5.0f, 2.0f}, 500.0f},
			{{1.0f, 0.5f}, {x, 2.0f}, 500.0f}, {{1.0f, 0.5f}, {5.0f, x}, 500.0f},
			{{1.0f, 0.5f}, {5.0f, 2.0f}, x},   {{x, x}, {x, x}, x},
		};

		for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
			foc_obs_init(&o, 3.6f, 1.5e-3f, 50e-6f, 2000.0f, 6.0f, 48.0f);
			for (int n = 0; n < 5; n++) {
				(void)foc_obs_step(&o, cases[k].i, cases[k].v, cases[k].w);
				zassert_true(obs_ok(&o), "x %e case %zu", (double)x, k);
			}
		}
		for (size_t j = 0; j < N_BAD; j++) {
			float y = bad[j];

			(void)foc_obs_step(&o, (struct foc_ab){x, y}, (struct foc_ab){y, x}, y);
			zassert_true(obs_ok(&o), "x %e y %e", (double)x, (double)y);
		}
	}
}

static bool pll_ok(const struct foc_pll *p)
{
	return in_range(p->theta, -FOC_PI_F, FOC_PI_F) && in_range(p->omega, -p->w_max, p->w_max) &&
	       in_range(p->err, -1.0f, 1.0f) && isfinite(p->f_err) && isfinite(p->pi.integ) &&
	       isfinite(p->e_prev.d) && isfinite(p->e_prev.q);
}

ZTEST(foc_nonfinite, test_pll_gains_init_reset)
{
	for (size_t i = 0; i < N_BAD; i++) {
		struct foc_pi_gains g = foc_gains_pll(bad[i]);
		struct foc_pll p;

		zassert_true(in_range(g.kp, 0.0f, FLT_MAX) && in_range(g.ki, 0.0f, FLT_MAX));

		const struct {
			struct foc_pi_gains g;
			float ts, w_max, e_min;
		} cases[] = {
			{{bad[i], bad[i]}, 50e-6f, 3000.0f, 0.1f},
			{foc_gains_pll(150.0f), bad[i], 3000.0f, 0.1f},
			{foc_gains_pll(150.0f), 50e-6f, bad[i], 0.1f},
			{foc_gains_pll(150.0f), 50e-6f, 3000.0f, bad[i]},
			{{bad[i], bad[i]}, bad[i], bad[i], bad[i]},
		};

		for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
			foc_pll_init(&p, cases[k].g, cases[k].ts, cases[k].w_max, cases[k].e_min);
			zassert_true(in_range(p.ts, 0.0f, FLT_MAX) &&
					     in_range(p.w_max, 0.0f, FLT_MAX) &&
					     in_range(p.e_min, FLT_MIN, FLT_MAX) &&
					     in_range(p.k_f_ts, 0.0f, FLT_MAX) &&
					     in_range(p.inv_ts, 0.0f, FLT_MAX),
				     "x %e case %zu", (double)bad[i], k);
			for (int n = 0; n < 3; n++) {
				foc_pll_step(&p, (struct foc_ab){-1.0f, 5.0f});
				zassert_true(pll_ok(&p), "x %e case %zu", (double)bad[i], k);
			}
			foc_pll_reset(&p, bad[i], bad[i]);
			zassert_true(pll_ok(&p), "x %e case %zu", (double)bad[i], k);
			foc_pll_step(&p, (struct foc_ab){-1.0f, 5.0f});
			zassert_true(pll_ok(&p), "x %e case %zu", (double)bad[i], k);
		}
	}
}

ZTEST(foc_nonfinite, test_pll_step)
{
	const float gains[] = {1.0f, FLT_MAX};
	struct foc_pll p;

	for (size_t gi = 0; gi < ARRAY_SIZE(gains); gi++) {
		for (size_t i = 0; i < N_BAD; i++) {
			foc_pll_init(&p, (struct foc_pi_gains){gains[gi], gains[gi]}, 50e-6f,
				     3000.0f, 0.1f);
			foc_pll_reset(&p, 0.5f, 300.0f);
			for (size_t j = 0; j < N_BAD; j++) {
				const struct foc_ab e[] = {
					{bad[i], 1.0f}, {1.0f, bad[i]}, {bad[i], bad[j]}};

				for (size_t k = 0; k < ARRAY_SIZE(e); k++) {
					foc_pll_step(&p, e[k]);
					zassert_true(pll_ok(&p), "x %e y %e k %zu", (double)bad[i],
						     (double)bad[j], k);
				}
			}
		}
	}
	/* A NaN EMF is no error: the speed coasts. */
	foc_pll_init(&p, foc_gains_pll(150.0f), 50e-6f, 3000.0f, 0.1f);
	foc_pll_reset(&p, 0.5f, 300.0f);
	foc_pll_step(&p, (struct foc_ab){NAN, NAN});
	zassert_equal(p.err, 0.0f);
	zassert_equal(p.omega, 300.0f);
}

ZTEST(foc_nonfinite, test_pll_step_err)
{
	const float gains[] = {1.0f, FLT_MAX};
	struct foc_pll p;

	for (size_t gi = 0; gi < ARRAY_SIZE(gains); gi++) {
		foc_pll_init(&p, (struct foc_pi_gains){gains[gi], gains[gi]}, 50e-6f, 3000.0f,
			     0.1f);
		foc_pll_reset(&p, 0.5f, 300.0f);
		for (size_t i = 0; i < N_BAD; i++) {
			for (size_t j = 0; j < N_BAD; j++) {
				foc_pll_step_err(&p, bad[i], 0.3f);
				zassert_true(pll_ok(&p), "err %e", (double)bad[i]);
				foc_pll_step_err(&p, 0.1f, bad[i]);
				zassert_true(pll_ok(&p), "ref %e", (double)bad[i]);
				foc_pll_step_err(&p, bad[i], bad[j]);
				zassert_true(pll_ok(&p), "err %e ref %e", (double)bad[i],
					     (double)bad[j]);
			}
		}
	}
}

ZTEST(foc_nonfinite, test_pll_step_mix)
{
	struct foc_pll p;
	const float w[] = {0.0f, 0.5f, 1.0f};

	foc_pll_init(&p, foc_gains_pll(150.0f), 50e-6f, 3000.0f, 0.1f);
	foc_pll_reset(&p, 0.5f, 300.0f);
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			for (size_t k = 0; k < ARRAY_SIZE(w); k++) {
				foc_pll_step_mix(&p, (struct foc_ab){bad[i], bad[j]}, 0.1f, 0.3f,
						 w[k]);
				zassert_true(pll_ok(&p));
				foc_pll_step_mix(&p, (struct foc_ab){-1.0f, 5.0f}, bad[i], bad[j],
						 w[k]);
				zassert_true(pll_ok(&p));
			}
			foc_pll_step_mix(&p, (struct foc_ab){-1.0f, 5.0f}, 0.1f, 0.3f, bad[i]);
			zassert_true(pll_ok(&p), "w %e", (double)bad[i]);
			foc_pll_step_mix(&p, (struct foc_ab){bad[i], bad[j]}, bad[i], bad[j],
					 bad[i]);
			zassert_true(pll_ok(&p));
		}
	}
	/* NaN weight or external error: EMF only, as foc_pll_step(). */
	struct foc_pll q;

	foc_pll_init(&p, foc_gains_pll(150.0f), 50e-6f, 3000.0f, 0.1f);
	foc_pll_reset(&p, 0.5f, 300.0f);
	q = p;
	foc_pll_step(&p, (struct foc_ab){-1.0f, 5.0f});
	foc_pll_step_mix(&q, (struct foc_ab){-1.0f, 5.0f}, NAN, 0.3f, 1.0f);
	zassert_equal(p.omega, q.omega);
	zassert_equal(p.err, q.err);
}

ZTEST(foc_nonfinite, test_current_step_ab)
{
	struct foc_current c;

	foc_current_init(&c, foc_gains_current(3.6f, 1.5e-3f, 500.0f), 50e-6f, 0.95f, 75e-6f);
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			struct foc_ab v =
				foc_current_step_ab(&c, (struct foc_ab){bad[i], bad[j]}, 10.0f,
						    0.3f, 100.0f, (struct foc_dq){1.0f, 0.5f});

			zassert_true(in_range(v.alpha, -10.0f, 10.0f) &&
				     in_range(v.beta, -10.0f, 10.0f));
			v = foc_current_step_ab(&c, (struct foc_ab){0.1f, 0.2f}, bad[i], bad[j],
						bad[i], (struct foc_dq){bad[j], bad[i]});
			zassert_true(isfinite(v.alpha) && isfinite(v.beta), "x %e y %e",
				     (double)bad[i], (double)bad[j]);
			zassert_true(v.alpha * v.alpha + v.beta * v.beta <=
						     fmaxf(bad[i], 0.0f) * fmaxf(bad[i], 0.0f) *
							     1.0001f ||
					     !(bad[i] <= 1e18f),
				     "vmax %e", (double)bad[i]);
			zassert_true(in_range(c.sc_v.sin, -1.0f, 1.0f) &&
				     in_range(c.sc_v.cos, -1.0f, 1.0f));
		}
	}
	/* NaN limit: no voltage. */
	foc_current_reset(&c);
	struct foc_ab v = foc_current_step_ab(&c, (struct foc_ab){0.0f, 0.0f}, NAN, 0.3f, 0.0f,
					      (struct foc_dq){1.0f, 0.5f});

	zassert_equal(v.alpha, 0.0f);
	zassert_equal(v.beta, 0.0f);
}

/* With the sin/cos given (foc_current_step_sc): any bad pair, output finite within vmax. */
ZTEST(foc_nonfinite, test_current_step_sc)
{
	struct foc_current c;

	foc_current_init(&c, foc_gains_current(3.6f, 1.5e-3f, 500.0f), 50e-6f, 0.95f, 75e-6f);
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			struct foc_ab v =
				foc_current_step_sc(&c, (struct foc_ab){0.1f, 0.2f}, 10.0f, 0.3f,
						    (struct foc_sincos){bad[i], bad[j]}, 100.0f,
						    (struct foc_dq){1.0f, 0.5f});

			zassert_true(in_range(v.alpha, -10.0f, 10.0f) &&
					     in_range(v.beta, -10.0f, 10.0f),
				     "sin %e cos %e", (double)bad[i], (double)bad[j]);
			v = foc_current_step_sc(&c, (struct foc_ab){bad[i], bad[j]}, bad[i], bad[j],
						(struct foc_sincos){bad[j], bad[i]}, bad[i],
						(struct foc_dq){bad[j], bad[i]});
			zassert_true(isfinite(v.alpha) && isfinite(v.beta), "x %e y %e",
				     (double)bad[i], (double)bad[j]);
		}
	}
}

static bool hfi_ok(const struct foc_hfi *h)
{
	bool ok = h->delay <= FOC_DUTY_DELAY_MAX && isfinite(h->k_eps) &&
		  in_range(h->di_min, 0.0f, FLT_MAX) && isfinite(h->u_prev);

	for (unsigned int k = 0; k < FOC_DUTY_RING; k++) {
		ok = ok && isfinite(h->h[k].u) && in_range(h->h[k].theta, -FOC_PI_F, FOC_PI_F) &&
		     in_range(h->h[k].sc.sin, -1.0f, 1.0f) && in_range(h->h[k].sc.cos, -1.0f, 1.0f);
	}
	return ok;
}

ZTEST(foc_nonfinite, test_hfi_init)
{
	struct foc_hfi h;
	const unsigned int delays[] = {0U, 1U, FOC_DUTY_DELAY_MAX + 1U, UINT_MAX};

	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t d = 0; d < ARRAY_SIZE(delays); d++) {
			foc_hfi_init(&h, bad[i], delays[d], 0.01f);
			zassert_true(hfi_ok(&h), "ks %e", (double)bad[i]);
			/* |ks| out of range (all of bad[] is): error disabled. */
			zassert_equal(h.k_eps, 0.0f, "ks %e", (double)bad[i]);
			foc_hfi_init(&h, 0.26f, delays[d], bad[i]);
			zassert_true(hfi_ok(&h), "di_min %e", (double)bad[i]);
			foc_hfi_init(&h, bad[i], delays[d], bad[i]);
			zassert_true(hfi_ok(&h), "x %e", (double)bad[i]);
		}
	}
}

ZTEST(foc_nonfinite, test_hfi_step)
{
	struct foc_hfi h;
	const float ks[] = {0.26f, -FOC_HFI_KS_MAX, FOC_HFI_KS_MIN};

	for (size_t q = 0; q < ARRAY_SIZE(ks); q++) {
		foc_hfi_init(&h, ks[q], 1U, 0.0f);
		for (size_t i = 0; i < N_BAD; i++) {
			for (size_t j = 0; j < N_BAD; j++) {
				const struct foc_ab in[] = {
					{bad[i], 0.1f}, {0.1f, bad[i]}, {bad[i], bad[j]}};
				const struct foc_sincos sc[] = {foc_sincos(0.3f),
								{bad[i], 0.5f},
								{0.5f, bad[i]},
								{bad[i], bad[j]}};

				for (size_t k = 0; k < ARRAY_SIZE(in); k++) {
					/* Split propagates NaN; the error stays bounded. */
					(void)foc_hfi_split(&h, in[k]);
					zassert_true(
						in_range(foc_hfi_error(&h, in[k]), -1.0f, 1.0f),
						"x %e y %e k %zu", (double)bad[i], (double)bad[j],
						k);
				}
				for (size_t k = 0; k < ARRAY_SIZE(sc); k++) {
					struct foc_ab u = foc_hfi_inject(&h, bad[i], sc[k], bad[j]);

					zassert_true(isfinite(u.alpha) && isfinite(u.beta),
						     "x %e y %e k %zu", (double)bad[i],
						     (double)bad[j], k);
					u = foc_hfi_inject(&h, 0.3f, sc[k], 2.0f);
					zassert_true(isfinite(u.alpha) && isfinite(u.beta));
					zassert_true(hfi_ok(&h), "x %e y %e k %zu", (double)bad[i],
						     (double)bad[j], k);
				}
				zassert_true(
					in_range(foc_hfi_error(&h, (struct foc_ab){bad[i], bad[j]}),
						 -1.0f, 1.0f));
				zassert_true(in_range(foc_hfi_axis(&h), -FOC_PI_F, FOC_PI_F));
			}
		}
	}
	/* NaN amplitude or a broken sin/cos: no injection. */
	foc_hfi_init(&h, 0.26f, 0U, 0.0f);
	struct foc_ab u = foc_hfi_inject(&h, 0.3f, foc_sincos(0.3f), NAN);

	zassert_equal(u.alpha, 0.0f);
	zassert_equal(u.beta, 0.0f);
	u = foc_hfi_inject(&h, 0.3f, (struct foc_sincos){NAN, 1.0f}, 2.0f);
	zassert_equal(u.alpha, 0.0f);
	zassert_equal(u.beta, 0.0f);
	/* A NaN response gives no error. */
	foc_hfi_reset(&h);
	zassert_equal(foc_hfi_error(&h, (struct foc_ab){NAN, 0.1f}), 0.0f);
}

ZTEST(foc_nonfinite, test_duty_hist_init)
{
	struct foc_duty_hist h;

	foc_duty_hist_init(&h, UINT_MAX);
	zassert_equal(h.delay, FOC_DUTY_DELAY_MAX);
	foc_duty_hist_push(&h, (struct foc_abc){0.1f, 0.2f, 0.3f});
	zassert_equal(foc_duty_hist_applied(&h).a, 0.5f);
}

static const struct foc_cycle_cfg cyc_cfg = {
	.ts = 50e-6f,
	.rs = 3.6f,
	.ls = 1.5e-3f,
	.max_duty = 0.95f,
	.t_adv = 75e-6f,
	.delay = 1U,
	.bw_current_hz = 500.0f,
	.bw_obs_hz = 2000.0f,
	.bw_pll_hz = 150.0f,
	.bw_omega_hz = 300.0f,
	.omega_avg_angle = FOC_PI_F / 3.0f,
	.w_max = 3000.0f,
	.e_min = 0.1f,
	.i_trip = 3.0f,
	.vbus_min = 10.0f,
	.vbus_max = 30.0f,
};

/* With HF injection: same plus hfi_*. */
static struct foc_cycle_cfg cyc_cfg_hfi(void)
{
	struct foc_cycle_cfg c = cyc_cfg;

	c.hfi_vh = 2.0f;
	c.hfi_ks = 0.26f;
	c.hfi_w_lo = 100.0f;
	c.hfi_w_hi = 200.0f;
	c.hfi_w_off = 300.0f;
	c.hfi_t_fade = 0.02f;
	c.hfi_psi = 0.0096f;
	/* HF angle correction on, so the bad values reach it. */
	c.hfi_k_cross = 0.16f;
	c.hfi_offset = 0.01f;
	c.hfi_map[0] = (struct foc_harm){.n = 6U, .a = 0.004f, .b = 0.11f};
	c.hfi_map[1] = (struct foc_harm){.n = 64U, .a = 0.01f};
	return c;
}

/* Float fields of foc_cycle_cfg, by offset. */
static const size_t cyc_fields[] = {
	offsetof(struct foc_cycle_cfg, ts),
	offsetof(struct foc_cycle_cfg, rs),
	offsetof(struct foc_cycle_cfg, ls),
	offsetof(struct foc_cycle_cfg, max_duty),
	offsetof(struct foc_cycle_cfg, t_adv),
	offsetof(struct foc_cycle_cfg, bw_current_hz),
	offsetof(struct foc_cycle_cfg, bw_obs_hz),
	offsetof(struct foc_cycle_cfg, bw_pll_hz),
	offsetof(struct foc_cycle_cfg, w_max),
	offsetof(struct foc_cycle_cfg, e_min),
	offsetof(struct foc_cycle_cfg, i_trip),
	offsetof(struct foc_cycle_cfg, vbus_min),
	offsetof(struct foc_cycle_cfg, vbus_max),
	offsetof(struct foc_cycle_cfg, bw_omega_hz),
	offsetof(struct foc_cycle_cfg, omega_avg_angle),
	offsetof(struct foc_cycle_cfg, hfi_vh),
	offsetof(struct foc_cycle_cfg, hfi_ks),
	offsetof(struct foc_cycle_cfg, hfi_w_lo),
	offsetof(struct foc_cycle_cfg, hfi_w_hi),
	offsetof(struct foc_cycle_cfg, hfi_w_off),
	offsetof(struct foc_cycle_cfg, hfi_t_fade),
	offsetof(struct foc_cycle_cfg, hfi_psi),
	offsetof(struct foc_cycle_cfg, hfi_k_cross),
	offsetof(struct foc_cycle_cfg, hfi_offset),
	offsetof(struct foc_cycle_cfg, hfi_map[0].a),
	offsetof(struct foc_cycle_cfg, hfi_map[0].b),
	offsetof(struct foc_cycle_cfg, hfi_map[1].a),
};

static bool cycle_hfi_ok(const struct foc_cycle *c)
{
	return in_range(c->hfi_level, 0.0f, 1.0f) && in_range(c->hfi_s, 0.0f, 1.0f) &&
	       in_range(c->hfi_w, 0.0f, 1.0f) && in_range(c->hfi_eps, -1.0f, 1.0f) &&
	       in_range(c->hfi_vh, 0.0f, FLT_MAX) && in_range(c->hfi_k_fade, 0.0f, 1.0f) &&
	       in_range(c->hfi_w_lo, 0.0f, FLT_MAX) && c->hfi_w_hi >= c->hfi_w_lo &&
	       c->hfi_w_off >= c->hfi_w_hi && isfinite(c->hfi_w_off) &&
	       in_range(c->th_prev, -FOC_PI_F, FOC_PI_F) && in_range(c->e_mag, 0.0f, FLT_MAX) &&
	       in_range(c->hfi_inv_psi, 0.0f, FLT_MAX) && isfinite(c->hfi_k_cross) &&
	       in_range(c->hfi_offset, -FOC_HFI_CORR_MAX, FOC_HFI_CORR_MAX) &&
	       isfinite(c->hfi_tab[0]) && isfinite(c->hfi_tab[FOC_HFI_TAB_N / 3U]);
}

static void set_field(void *cfg, size_t off, float x)
{
	memcpy((char *)cfg + off, &x, sizeof(x));
}

static bool duty_ok(struct foc_abc d)
{
	return in_range(d.a, 0.0f, 1.0f) && in_range(d.b, 0.0f, 1.0f) && in_range(d.c, 0.0f, 1.0f);
}

/* Everything but the measurements (i, vbus) is finite. */
static bool status_ok(const struct foc_status *st)
{
	return (unsigned int)st->state <= (unsigned int)FOC_STATE_FAULT &&
	       in_range(st->theta, -FOC_PI_F, FOC_PI_F) && isfinite(st->omega) &&
	       isfinite(st->omega_f) && in_range(st->delta, -FOC_PI_F, FOC_PI_F) &&
	       in_range(st->e_mag, 0.0f, FLT_MAX) && isfinite(st->v.d) && isfinite(st->v.q) &&
	       isfinite(st->hf_par) && in_range(st->hf_w, 0.0f, 1.0f);
}

/* Run through ALIGN, IF (held and free) and RUN on plausible inputs. */
static void cycle_drive(struct foc_cycle *c, const char *what, double x)
{
	const struct foc_cmd cmds[] = {
		{.state = FOC_STATE_ALIGN, .i_ref = {.d = 1.0f}, .pll_hold = 1U},
		{.state = FOC_STATE_IF, .i_ref = {.d = 1.0f}, .w_forced = 300.0f, .pll_hold = 1U},
		{.state = FOC_STATE_IF, .i_ref = {.d = 1.0f}, .w_forced = 300.0f},
		{.state = FOC_STATE_RUN, .i_ref = {.q = 0.5f}},
		{.state = FOC_STATE_STOP},
		{.state = FOC_STATE_HF_LOCK, .hf_meas = 1U},
		{.state = FOC_STATE_POLARITY, .i_ref = {.d = 0.5f}, .hf_meas = 2U, .flip = 1U},
		{.state = FOC_STATE_RUN, .i_ref = {.q = 0.5f}, .flip = 2U},
		{.state = FOC_STATE_STOP},
	};
	struct foc_status st;

	for (size_t k = 0; k < ARRAY_SIZE(cmds); k++) {
		for (int n = 0; n < 3; n++) {
			struct foc_abc d = foc_cycle_step(
				c, &cmds[k], (struct foc_abc){0.5f, -0.2f, -0.3f}, 24.0f, &st);

			zassert_true(duty_ok(d) && status_ok(&st) && cycle_hfi_ok(c),
				     "%s %e cmd %zu", what, x, k);
		}
	}
}

/* Each float setting bad in turn, then all at once; without and with HF injection. */
ZTEST(foc_nonfinite, test_cycle_init)
{
	const struct foc_cycle_cfg base[] = {cyc_cfg, cyc_cfg_hfi()};

	for (size_t i = 0; i < N_BAD * ARRAY_SIZE(base); i++) {
		for (size_t k = 0; k <= ARRAY_SIZE(cyc_fields); k++) {
			struct foc_cycle_cfg cfg = base[i / N_BAD];
			struct foc_cycle c;

			for (size_t n = 0; n < ARRAY_SIZE(cyc_fields); n++) {
				if (n == k || k == ARRAY_SIZE(cyc_fields)) {
					set_field(&cfg, cyc_fields[n], bad[i % N_BAD]);
				}
			}
			cfg.delay = (k == ARRAY_SIZE(cyc_fields)) ? UINT_MAX : cfg.delay;
			cfg.div = (k == ARRAY_SIZE(cyc_fields)) ? UINT_MAX : cfg.div;
			foc_cycle_init(&c, &cfg);
			zassert_true(in_range(c.i_trip, 0.0f, FLT_MAX) &&
					     in_range(c.vbus_min, 0.0f, FLT_MAX) &&
					     in_range(c.vbus_max, 0.0f, FLT_MAX) &&
					     in_range(c.w_max, 0.0f, FLT_MAX) &&
					     in_range(c.ts, 0.0f, FLT_MAX),
				     "x %e field %zu", (double)bad[i % N_BAD], k);
			cycle_drive(&c, "field", (double)k);
		}
	}
}

/*
 * Speed average: each float setting bad in turn, then all at once; the
 * cycle runs through its states between the steps. Always finite, within
 * w_max.
 */
ZTEST(foc_nonfinite, test_speed)
{
	const struct foc_cmd cmds[] = {
		{.state = FOC_STATE_IF, .i_ref = {.d = 1.0f}, .w_forced = 300.0f},
		{.state = FOC_STATE_RUN, .i_ref = {.q = 0.5f}},
		{.state = FOC_STATE_STOP},
		{.state = FOC_STATE_RUN, .i_ref = {.q = 0.5f}, .flip = 1U},
	};

	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t k = 0; k <= ARRAY_SIZE(cyc_fields); k++) {
			struct foc_cycle_cfg cfg = cyc_cfg;
			struct foc_cycle c;
			struct foc_speed sp;
			struct foc_status st;

			for (size_t n = 0; n < ARRAY_SIZE(cyc_fields); n++) {
				if (n == k || k == ARRAY_SIZE(cyc_fields)) {
					set_field(&cfg, cyc_fields[n], bad[i]);
				}
			}
			foc_cycle_init(&c, &cfg);
			foc_speed_init(&sp, &cfg);
			for (size_t m = 0; m < ARRAY_SIZE(cmds); m++) {
				struct foc_cmd cmd = cmds[m];

				for (int n = 0; n < 30; n++) {
					float w = foc_speed_step(&sp, &c);

					zassert_true(isfinite(w) && fabsf(w) <= sp.w_max &&
							     isfinite(sp.k),
						     "x %e field %zu", (double)bad[i], k);
					cmd.omega_f = w;
					(void)foc_cycle_step(&c, &cmd,
							     (struct foc_abc){0.5f, -0.2f, -0.3f},
							     24.0f, &st);
				}
			}
		}
	}
}

/* Each step input bad in turn (currents, vbus, command), then all at once. */
ZTEST(foc_nonfinite, test_cycle_step)
{
	const enum foc_state states[] = {FOC_STATE_ALIGN, FOC_STATE_IF, FOC_STATE_RUN,
					 FOC_STATE_HF_LOCK, FOC_STATE_POLARITY};
	const struct foc_cycle_cfg base[] = {cyc_cfg, cyc_cfg_hfi()};

	for (size_t m = 0; m < N_BAD * ARRAY_SIZE(base); m++) {
		float x = bad[m % N_BAD];

		for (size_t s = 0; s < ARRAY_SIZE(states); s++) {
			for (int k = 0; k <= 7; k++) {
				struct foc_cmd cmd = {.state = states[s],
						      .i_ref = {.d = 1.0f, .q = 0.5f},
						      .w_forced = 300.0f,
						      .hf_meas = 1U};
				struct foc_abc i = {0.5f, -0.2f, -0.3f};
				float vbus = 24.0f;
				struct foc_cycle c;
				struct foc_status st;

				foc_cycle_init(&c, &base[m / N_BAD]);
				(void)foc_cycle_step(&c, &cmd, i, vbus, &st);
				i.a = (k == 0 || k == 7) ? x : i.a;
				i.b = (k == 1 || k == 7) ? x : i.b;
				i.c = (k == 2 || k == 7) ? x : i.c;
				vbus = (k == 3 || k == 7) ? x : vbus;
				cmd.i_ref.d = (k == 4 || k == 7) ? x : cmd.i_ref.d;
				cmd.i_ref.q = (k == 5 || k == 7) ? x : cmd.i_ref.q;
				cmd.w_forced = (k == 6 || k == 7) ? x : cmd.w_forced;
				cmd.omega_f = (k == 6 || k == 7) ? x : cmd.omega_f;
				for (int n = 0; n < 5; n++) {
					struct foc_abc d = foc_cycle_step(&c, &cmd, i, vbus, &st);

					zassert_true(
						duty_ok(d) && status_ok(&st) && cycle_hfi_ok(&c),
						"x %e state %d input %d", (double)x, states[s], k);
				}
				/* A non-finite measurement always trips. */
				if (k <= 3 && !isfinite(x)) {
					zassert_equal(st.state, FOC_STATE_FAULT, "x %e input %d",
						      (double)x, k);
				}
			}
		}
	}
}

static const struct foc_seq_cfg seq_cfg = {
	.ts = 1e-3f,
	.pole_pairs = 11U,
	.j = 6e-6f,
	.psi = 0.011f,
	.bw_speed_hz = 50.0f,
	.i_max = 1.4f,
	.i_start = 1.0f,
	.t_align = 0.1f,
	.accel_start = 300.0f,
	.w_handover = 30.0f,
	.accel = 500.0f,
	.w_max = 100.0f,
};

static const size_t seq_fields[] = {
	offsetof(struct foc_seq_cfg, ts),         offsetof(struct foc_seq_cfg, j),
	offsetof(struct foc_seq_cfg, psi),        offsetof(struct foc_seq_cfg, bw_speed_hz),
	offsetof(struct foc_seq_cfg, i_max),      offsetof(struct foc_seq_cfg, i_start),
	offsetof(struct foc_seq_cfg, t_align),    offsetof(struct foc_seq_cfg, accel_start),
	offsetof(struct foc_seq_cfg, w_handover), offsetof(struct foc_seq_cfg, accel),
	offsetof(struct foc_seq_cfg, w_max),      offsetof(struct foc_seq_cfg, t_lock),
	offsetof(struct foc_seq_cfg, i_pol),      offsetof(struct foc_seq_cfg, t_pol_ramp),
	offsetof(struct foc_seq_cfg, t_pol_meas), offsetof(struct foc_seq_cfg, bw_pos_hz),
	offsetof(struct foc_seq_cfg, lag),        offsetof(struct foc_seq_cfg, bw_wfb_hz),
	offsetof(struct foc_seq_cfg, bw_obs_hz),  offsetof(struct foc_seq_cfg, bw_obs_loop_hz),
};

/* Zero-speed start: HF_LOCK 20 ms, POLARITY 4 x 10 ms. */
static struct foc_seq_cfg seq_cfg_hfi(void)
{
	struct foc_seq_cfg c = seq_cfg;

	c.hfi = 1U;
	c.t_lock = 0.02f;
	c.i_pol = 0.5f;
	c.t_pol_ramp = 0.01f;
	c.t_pol_meas = 0.01f;
	return c;
}

static bool cmd_ok(const struct foc_cmd *c)
{
	return (unsigned int)c->state <= (unsigned int)FOC_STATE_FAULT && isfinite(c->i_ref.d) &&
	       isfinite(c->i_ref.q) && isfinite(c->w_forced) && isfinite(c->omega_f);
}

/* Through every state with a status that follows the command. */
static void seq_drive(struct foc_seq *s, struct foc_status st, const char *what, double x)
{
	foc_seq_start(s, 50.0f);
	for (int k = 0; k < 400; k++) {
		const struct foc_cmd *c = foc_seq_step(s, &st);

		zassert_true(cmd_ok(c) && isfinite(s->w_ref) && isfinite(s->speed.integ),
			     "%s %e step %d", what, x, k);
		st.state = (c->state == FOC_STATE_FAULT) ? FOC_STATE_STOP : c->state;
		/* Echo the measurement window, so the polarity test gets results. */
		st.hf_meas = c->hf_meas;
	}
	foc_seq_stop(s);
	zassert_true(cmd_ok(foc_seq_step(s, &st)));
}

ZTEST(foc_nonfinite, test_seq_init)
{
	const struct foc_seq_cfg base[] = {seq_cfg, seq_cfg_hfi()};

	for (size_t m = 0; m < N_BAD * ARRAY_SIZE(base); m++) {
		size_t i = m % N_BAD;

		for (size_t k = 0; k <= ARRAY_SIZE(seq_fields); k++) {
			struct foc_seq_cfg cfg = base[m / N_BAD];
			struct foc_seq s;

			for (size_t n = 0; n < ARRAY_SIZE(seq_fields); n++) {
				if (n == k || k == ARRAY_SIZE(seq_fields)) {
					set_field(&cfg, seq_fields[n], bad[i]);
				}
			}
			foc_seq_init(&s, &cfg);
			zassert_true(s.w_handover <= s.w_max, "x %e field %zu", (double)bad[i], k);
			seq_drive(&s,
				  (struct foc_status){.omega = 330.0f, .hf_n = 5U, .hf_par = 0.1f},
				  "field", (double)k);
		}
	}
	/* Zero pole pairs. */
	struct foc_seq_cfg cfg = seq_cfg;
	struct foc_seq s;

	cfg.pole_pairs = 0U;
	foc_seq_init(&s, &cfg);
	seq_drive(&s, (struct foc_status){0}, "pp", 0.0);
}

/* Bad start/set_speed arguments and bad status fields, each alone and all at once. */
ZTEST(foc_nonfinite, test_seq_step)
{
	for (size_t i = 0; i < N_BAD; i++) {
		float x = bad[i];
		struct foc_seq s;

		foc_seq_init(&s, &seq_cfg);
		foc_seq_start(&s, x);
		zassert_true(in_range(s.target, -seq_cfg.w_max, seq_cfg.w_max));
		foc_seq_set_speed(&s, x);
		zassert_true(in_range(s.target, -seq_cfg.w_max, seq_cfg.w_max));
		seq_drive(&s, (struct foc_status){0}, "w", (double)x);

		for (int k = 0; k <= 3; k++) {
			struct foc_status st = {
				.theta = (k == 0 || k == 3) ? x : 0.0f,
				.omega = (k == 1 || k == 3) ? x : 330.0f,
				.delta = (k == 2 || k == 3) ? x : 0.2f,
			};

			foc_seq_init(&s, &seq_cfg);
			seq_drive(&s, st, "status", (double)x);
		}

		/* Zero-speed start: bad HF results and speeds. */
		const struct foc_seq_cfg hc = seq_cfg_hfi();

		foc_seq_init(&s, &hc);
		foc_seq_start(&s, x);
		zassert_true(in_range(s.target, -hc.w_max, hc.w_max));
		for (int k = 0; k <= 2; k++) {
			struct foc_status st = {
				.omega_f = (k == 0 || k == 2) ? x : 0.0f,
				.hf_par = (k == 1 || k == 2) ? x : 0.1f,
				.hf_n = 5U,
			};

			foc_seq_init(&s, &hc);
			seq_drive(&s, st, "hfi status", (double)x);
			zassert_true(isfinite(s.pol_ratio) && isfinite(s.par_ref), "x %e k %d",
				     (double)x, k);
		}
	}
}

/* Position-loop state after a step: everything finite, the reference angle wrapped. */
static bool seq_pos_ok(const struct foc_seq *s)
{
	return cmd_ok(&s->cmd) && isfinite(s->w_ref) && isfinite(s->speed.integ) &&
	       isfinite(s->pos) && isfinite(s->pos_ref) && isfinite(s->w_cmd) &&
	       isfinite(s->i_ff) && in_range(s->ref.theta, -FOC_PI_F, FOC_PI_F) &&
	       in_range(s->origin.theta, -FOC_PI_F, FOC_PI_F) && isfinite(s->pos_target) &&
	       isfinite(s->w_move) && in_range(s->iq_target, -s->i_max, s->i_max) &&
	       isfinite(s->w_fb) && s->a_wfb > 0.0f && s->a_wfb <= 1.0f && isfinite(s->w_obs) &&
	       isfinite(s->d_obs) && isfinite(s->obs_e) && isfinite(s->i_acc) &&
	       isfinite(s->obs_g[0]) && isfinite(s->obs_g[1]) && isfinite(s->obs_g[2]) &&
	       isfinite(s->obs_gl[0]) && isfinite(s->obs_gl[1]) && isfinite(s->obs_gl[2]);
}

/* RUN with the position loop: n steps on status st, both modes. */
static void seq_pos_drive(struct foc_seq *s, struct foc_status st, const char *what, double x)
{
	s->state = FOC_STATE_RUN;
	s->run = 1U;
	st.state = FOC_STATE_RUN;
	for (int k = 0; k < 60; k++) {
		if (k == 20) {
			(void)foc_seq_set_position(s, 3.0f, 10.0f);
		}
		if (k == 40) {
			foc_seq_set_speed(s, -5.0f);
		}
		if (k == 50) {
			(void)foc_seq_set_current(s, 0.5f);
		}
		(void)foc_seq_step(s, &st);
		zassert_true(seq_pos_ok(s), "%s %e step %d", what, x, k);
		st.turns += 3U;
	}
}

/* Position loop: bad settings, set_position arguments and status fields, alone and together. */
ZTEST(foc_nonfinite, test_seq_position)
{
	struct foc_seq_cfg pc = seq_cfg_hfi();

	pc.bw_pos_hz = 10.0f;
	pc.lag = 0.5f;
	pc.bw_wfb_hz = 70.0f;
	for (size_t i = 0; i < N_BAD; i++) {
		float x = bad[i];
		struct foc_seq s;

		for (size_t k = 0; k <= ARRAY_SIZE(seq_fields); k++) {
			struct foc_seq_cfg cfg = pc;

			for (size_t n = 0; n < ARRAY_SIZE(seq_fields); n++) {
				if (n == k || k == ARRAY_SIZE(seq_fields)) {
					set_field(&cfg, seq_fields[n], x);
				}
			}
			foc_seq_init(&s, &cfg);
			zassert_true(isfinite(s.k_pos) && isfinite(s.k_ff) && isfinite(s.lag));
			seq_pos_drive(&s, (struct foc_status){.theta = 1.0f, .omega_f = 30.0f},
				      "field", (double)k);
		}
		for (int k = 0; k <= 2; k++) {
			foc_seq_init(&s, &pc);
			(void)foc_seq_set_position(&s, (k == 0 || k == 2) ? x : 1.0f,
						   (k == 1 || k == 2) ? x : 5.0f);
			zassert_true(seq_pos_ok(&s) && in_range(s.w_move, 0.0f, pc.w_max),
				     "set_position x %e k %d", (double)x, k);
			seq_pos_drive(&s, (struct foc_status){.theta = 1.0f}, "set_position",
				      (double)x);
		}
		for (int k = 0; k <= 2; k++) {
			if (k == 0) {
				foc_seq_init(&s, &pc);
				foc_seq_set_speed_filter(&s, x);
				zassert_true(seq_pos_ok(&s), "set_speed_filter x %e", (double)x);
				seq_pos_drive(&s, (struct foc_status){.theta = 1.0f},
					      "set_speed_filter", (double)x);
				for (int fb = 0; fb <= 1; fb++) {
					foc_seq_init(&s, &pc);
					foc_seq_set_observer(&s, x);
					foc_seq_set_observer_feedback(&s, (fb != 0) ? x : 0.0f);
					zassert_true(seq_pos_ok(&s), "set_observer x %e",
						     (double)x);
					seq_pos_drive(&s, (struct foc_status){.theta = 1.0f},
						      "set_observer", (double)x);
					/* On, with bad angles and speeds. */
					foc_seq_set_observer(&s, 30.0f);
					foc_seq_set_observer_feedback(&s, (fb != 0) ? 60.0f : 0.0f);
					seq_pos_drive(&s,
						      (struct foc_status){.theta = x, .omega_f = x},
						      "observer", (double)x);
				}
			}
			foc_seq_init(&s, &pc);
			foc_seq_set_gains(&s, (k == 0 || k == 2) ? x : 20.0f,
					  (k == 1 || k == 2) ? x : 15.0f);
			zassert_true(isfinite(s.speed.kp) && isfinite(s.speed.ki_ts) &&
					     isfinite(s.k_pos),
				     "set_gains x %e k %d", (double)x, k);
			seq_pos_drive(&s, (struct foc_status){.theta = 1.0f}, "set_gains",
				      (double)x);
		}
		foc_seq_init(&s, &pc);
		zassert_true(foc_seq_set_current(&s, x), "set_current x %e", (double)x);
		zassert_true(seq_pos_ok(&s), "set_current x %e", (double)x);
		seq_pos_drive(&s, (struct foc_status){.theta = 1.0f}, "set_current", (double)x);
		for (int k = 0; k <= 2; k++) {
			struct foc_status st = {
				.theta = (k == 0 || k == 2) ? x : 1.0f,
				.omega_f = (k == 1 || k == 2) ? x : 30.0f,
			};

			foc_seq_init(&s, &pc);
			seq_pos_drive(&s, st, "status", (double)x);
		}
	}
}

/* Harmonics: bad angles, coefficients and samples, alone and together. */
ZTEST(foc_nonfinite, test_harm)
{
	const unsigned int n[FOC_HARM_MAX] = {2U, 4U, 1U};

	for (size_t i = 0; i < N_BAD; i++) {
		float x = bad[i];

		for (int k = 0; k <= 3; k++) {
			struct foc_harm h[FOC_HARM_MAX] = {{.n = 2U,
							    .a = (k == 0 || k == 3) ? x : 0.1f,
							    .b = (k == 1 || k == 3) ? x : 0.1f},
							   {.n = 4U, .a = 0.05f},
							   {.n = 1U, .b = 0.02f}};
			float th = (k == 2 || k == 3) ? x : 0.5f;

			zassert_true(isfinite(foc_harm_eval(h, th)), "x %e k %d", (double)x, k);
			zassert_true(isfinite(foc_harm_eval_n(h, 2U, th)), "x %e k %d", (double)x,
				     k);

			struct foc_harm_fit f;
			struct foc_harm r[FOC_HARM_MAX];

			foc_harm_fit_init(&f, n);
			foc_harm_fit_add(&f, th, (k == 0 || k == 3) ? x : 0.3f);
			foc_harm_fit_add(&f, 0.2f, 0.1f);
			foc_harm_fit_get(&f, r);
			for (unsigned int m = 0; m < FOC_HARM_MAX; m++) {
				zassert_true(isfinite(r[m].a) && isfinite(r[m].b), "x %e k %d",
					     (double)x, k);
			}

			struct foc_seq s;
			struct foc_seq_cfg pc = seq_cfg_hfi();

			pc.bw_pos_hz = 10.0f;
			foc_seq_init(&s, &pc);
			foc_seq_set_detent(&s, h);
			seq_pos_drive(&s, (struct foc_status){.theta = th, .omega_f = 30.0f},
				      "detent", (double)x);
			zassert_true(isfinite(s.i_det), "x %e k %d", (double)x, k);

			/* The sequencer's fit: bad angles and speeds while it collects. */
			unsigned int cnt = 0U;

			foc_seq_fit_start(&s, n);
			seq_pos_drive(&s, (struct foc_status){.theta = th, .omega_f = x}, "fit",
				      (double)x);
			foc_seq_fit_stop(&s, r, &cnt);
			for (unsigned int m = 0; m < FOC_HARM_MAX; m++) {
				zassert_true(isfinite(r[m].a) && isfinite(r[m].b), "fit x %e k %d",
					     (double)x, k);
			}

			/* Per-turn terms: set, fit and align with bad terms, angles and speeds. */
			foc_seq_init(&s, &pc);
			foc_seq_set_detent_mech(&s, h);
			seq_pos_drive(&s, (struct foc_status){.theta = th, .omega_f = 30.0f},
				      "detent_mech", (double)x);
			zassert_true(isfinite(s.i_det) && isfinite(s.i_det_m) &&
					     isfinite(s.mech_off),
				     "mech x %e k %d", (double)x, k);
			foc_seq_fit_start_mech(&s, n);
			seq_pos_drive(&s, (struct foc_status){.theta = th, .omega_f = x},
				      "fit_mech", (double)x);
			foc_seq_fit_stop_mech(&s, r, &cnt);
			for (unsigned int m = 0; m < FOC_HARM_MAX; m++) {
				zassert_true(isfinite(r[m].a) && isfinite(r[m].b),
					     "fit_mech x %e k %d", (double)x, k);
			}

			float corr = 0.0f;

			foc_seq_mech_align_start(&s, h);
			seq_pos_drive(&s, (struct foc_status){.theta = th, .omega_f = x}, "align",
				      (double)x);
			int best = foc_seq_mech_align_stop(&s, &corr);

			zassert_true(best >= -1 && best < (int)FOC_SEQ_ALIGN_MAX,
				     "align x %e k %d: %d", (double)x, k, best);
			zassert_true(isfinite(corr) && isfinite(s.mech_off) && isfinite(s.i_det),
				     "align x %e k %d", (double)x, k);
		}
	}
}

/* foc_hfi_eps(): each argument bad, then both. */
ZTEST(foc_nonfinite, test_hfi_eps)
{
	struct foc_hfi h;

	foc_hfi_init(&h, 0.26f, 1U, 0.01f);
	for (size_t i = 0; i < N_BAD; i++) {
		float x = bad[i];

		zassert_true(
			in_range(foc_hfi_eps(&h, (struct foc_dq){x, 0.1f}, 2.0f), -1.0f, 1.0f));
		zassert_true(
			in_range(foc_hfi_eps(&h, (struct foc_dq){0.1f, x}, 2.0f), -1.0f, 1.0f));
		zassert_true(
			in_range(foc_hfi_eps(&h, (struct foc_dq){0.1f, 0.1f}, x), -1.0f, 1.0f));
		zassert_true(in_range(foc_hfi_eps(&h, (struct foc_dq){x, x}, x), -1.0f, 1.0f));
	}
}

static bool fast_out_ok(struct foc_fast_out o)
{
	return o.on <= 1U && o.done <= 1U && o.duty.a <= 65535U;
}

static bool pair_ok(const struct foc_pair *p, const struct foc_cycle *c)
{
	const struct foc_duty_q16 *d = p->d;
	uint16_t m = foc_q16_from_duty(c->cur.max_duty);

	for (int k = 0; k < 2; k++) {
		if (p->on != 0U && (d[k].a > m || d[k].b > m || d[k].c > m)) {
			return false;
		}
	}
	return p->on <= 1U;
}

/* Split cycle: each input bad in turn (currents, vbus, command), then all at once. */
ZTEST(foc_nonfinite, test_cycle_split)
{
	const enum foc_state states[] = {FOC_STATE_ALIGN, FOC_STATE_IF, FOC_STATE_RUN,
					 FOC_STATE_HF_LOCK, FOC_STATE_POLARITY};
	const struct foc_cycle_cfg base[] = {cyc_cfg, cyc_cfg_hfi()};

	for (size_t m = 0; m < N_BAD * ARRAY_SIZE(base); m++) {
		float x = bad[m % N_BAD];

		for (size_t s = 0; s < ARRAY_SIZE(states); s++) {
			for (int k = 0; k <= 7; k++) {
				struct foc_cycle_cfg cfg = base[m / N_BAD];
				struct foc_cmd cmd = {.state = states[s],
						      .i_ref = {.d = 1.0f, .q = 0.5f},
						      .w_forced = 300.0f,
						      .hf_meas = 1U};
				struct foc_abc i = {0.5f, -0.2f, -0.3f};
				float vbus = 24.0f;
				struct foc_cycle c;
				struct foc_fast f;
				struct foc_pair p = {0};
				struct foc_status st = {0};

				cfg.div = 2U;
				foc_cycle_init(&c, &cfg);
				foc_fast_init(&f, &c);
				for (int n = 0; n < 4; n++) {
					if (foc_cycle_fast(&f, &p, i, vbus).done != 0U) {
						foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
					}
				}
				i.a = (k == 0 || k == 7) ? x : i.a;
				i.b = (k == 1 || k == 7) ? x : i.b;
				i.c = (k == 2 || k == 7) ? x : i.c;
				vbus = (k == 3 || k == 7) ? x : vbus;
				cmd.i_ref.d = (k == 4 || k == 7) ? x : cmd.i_ref.d;
				cmd.i_ref.q = (k == 5 || k == 7) ? x : cmd.i_ref.q;
				cmd.w_forced = (k == 6 || k == 7) ? x : cmd.w_forced;
				for (int n = 0; n < 10; n++) {
					struct foc_fast_out o = foc_cycle_fast(&f, &p, i, vbus);

					zassert_true(fast_out_ok(o), "x %e input %d", (double)x, k);
					/* A non-finite measurement switches off at once. */
					if (k <= 3 && !isfinite(x)) {
						zassert_equal(o.on, 0U, "x %e input %d", (double)x,
							      k);
					}
					if (o.done != 0U) {
						foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
						zassert_true(pair_ok(&p, &c) && status_ok(&st) &&
								     cycle_hfi_ok(&c),
							     "x %e state %d input %d", (double)x,
							     states[s], k);
					}
				}
				if (k <= 3 && !isfinite(x)) {
					zassert_equal(st.state, FOC_STATE_FAULT, "x %e input %d",
						      (double)x, k);
				}
			}
		}
	}
}

/* A window the slow step cannot trust (bad n, unknown tags, bad samples) gives a sane pair. */
ZTEST(foc_nonfinite, test_cycle_slow_window)
{
	const unsigned int ns[] = {0U, 1U, 2U, FOC_DIV_MAX, FOC_DIV_MAX + 1U, UINT_MAX};
	struct foc_cycle_cfg cfg = cyc_cfg_hfi();

	cfg.div = 2U;
	for (size_t m = 0; m < N_BAD; m++) {
		for (size_t j = 0; j < ARRAY_SIZE(ns); j++) {
			struct foc_cycle c;
			struct foc_pair p = {0};
			struct foc_status st = {0};
			struct foc_cmd cmd = {.state = FOC_STATE_HF_LOCK, .hf_meas = 1U};
			struct foc_win w = {.vbus = bad[m], .n = ns[j], .seq = 1U};

			foc_cycle_init(&c, &cfg);
			for (unsigned int k = 0; k <= FOC_DIV_MAX; k++) {
				w.i[k] = (struct foc_abc){bad[m], -bad[m], 0.0f};
				w.tag[k] = (struct foc_tag){
					.pair = 0xdead0000U + k, .set = 7U, .on = 1U};
			}
			for (int n = 0; n < 4; n++) {
				foc_cycle_slow(&c, &cmd, &w, &st, &p);
				zassert_true(pair_ok(&p, &c) && status_ok(&st) && cycle_hfi_ok(&c),
					     "x %e n %u", (double)bad[m], ns[j]);
				w.seq++;
			}
			/* Same with plausible samples: tags only. */
			foc_cycle_init(&c, &cfg);
			w.vbus = 24.0f;
			for (unsigned int k = 0; k <= FOC_DIV_MAX; k++) {
				w.i[k] = (struct foc_abc){0.1f, -0.1f, 0.0f};
			}
			for (int n = 0; n < 4; n++) {
				foc_cycle_slow(&c, &cmd, &w, &st, &p);
				zassert_true(pair_ok(&p, &c) && status_ok(&st) && cycle_hfi_ok(&c));
				zassert_equal(st.state, FOC_STATE_HF_LOCK);
			}
		}
	}
}

static struct foc_bridge_params bridge_params(void)
{
	return (struct foc_bridge_params){
		.t_dead = {FIT1036_T_DEAD, FIT1036_T_DEAD, FIT1036_T_DEAD},
		.i_dead = 0.02f,
		.r_hs = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
		.r_ls = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
		.alpha = 0.005f,
		.t_ref = 25.0f,
		.ld = FIT1036_LD,
		.lq = FIT1036_LQ,
		.rs = FIT1036_RS,
		.ts = 1.0f / 36000.0f,
	};
}

/* Every parameter alone: rejected, and the model stays an ideal bridge. */
ZTEST(foc_nonfinite, test_bridge_init)
{
	const struct foc_bridge_period in = {
		.duty = {0.6f, 0.45f, 0.45f},
		.i0 = {1.0f, 0.0f},
		.i1 = {1.0f, 0.0f},
		.sc = {.sin = 0.0f, .cos = 1.0f},
		.vbus = 24.0f,
	};
	struct foc_bridge b;

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f < 18U; f++) {
			struct foc_bridge_params p = bridge_params();
			float *fields[18] = {
				&p.t_dead[0],  &p.t_dead[1],  &p.t_dead[2],  &p.i_dead,  &p.r_hs[0],
				&p.r_hs[1],    &p.r_hs[2],    &p.r_ls[0],    &p.r_ls[1], &p.r_ls[2],
				&p.r_shunt[0], &p.r_shunt[1], &p.r_shunt[2], &p.alpha,   &p.t_ref,
				&p.ld,         &p.lq,         &p.ts,
			};

			*fields[f] = bad[i];

			bool ok = foc_bridge_init(&b, &p);
			struct foc_ab e = foc_bridge_dead_time(&b, &in);
			struct foc_ab r = foc_bridge_drop(&b, in.i0, in.duty, 30.0f);

			zassert_true(in_range(e.alpha, -24.0f, 24.0f) &&
					     in_range(e.beta, -24.0f, 24.0f),
				     "field %u x %e", f, (double)bad[i]);
			zassert_true(isfinite(r.alpha) && isfinite(r.beta), "field %u x %e", f,
				     (double)bad[i]);
			if (!ok) {
				zassert_true(e.alpha == 0.0f && e.beta == 0.0f && r.alpha == 0.0f &&
					     r.beta == 0.0f);
			}
		}
	}

	struct foc_bridge_params p = bridge_params();

	zassert_true(foc_bridge_init(&b, &p));
	p.rs = 1e3f; /* R ts against L: the first-order R term would not hold. */
	zassert_false(foc_bridge_init(&b, &p));
}

/* Each input alone and all at once: finite, at most vbus (or its limit) per leg. */
ZTEST(foc_nonfinite, test_bridge_dead_time)
{
	struct foc_bridge_params p = bridge_params();
	struct foc_bridge b;

	zassert_true(foc_bridge_init(&b, &p));
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 10U; f++) {
			struct foc_bridge_period in = {
				.duty = {0.6f, 0.45f, 0.45f},
				.i0 = {0.01f, -0.02f},
				.i1 = {0.03f, 0.01f},
				.sc = foc_sincos(0.3f),
				.vbus = 24.0f,
			};
			float *fields[10] = {
				&in.duty.a,   &in.duty.b,  &in.duty.c, &in.i0.alpha, &in.i0.beta,
				&in.i1.alpha, &in.i1.beta, &in.sc.sin, &in.sc.cos,   &in.vbus,
			};

			if (f < 10U) {
				*fields[f] = bad[i];
			} else {
				for (unsigned int k = 0U; k < 10U; k++) {
					*fields[k] = bad[i];
				}
			}

			struct foc_ab e = foc_bridge_dead_time(&b, &in);
			float lim = (f == 9U || f == 10U) ? FOC_BRIDGE_VBUS_MAX : 24.0f;

			zassert_true(in_range(e.alpha, -lim, lim) && in_range(e.beta, -lim, lim),
				     "field %u x %e -> %e %e", f, (double)bad[i], (double)e.alpha,
				     (double)e.beta);
		}
	}
}

ZTEST(foc_nonfinite, test_bridge_drop)
{
	struct foc_bridge_params p = bridge_params();
	struct foc_bridge b;

	zassert_true(foc_bridge_init(&b, &p));
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 6U; f++) {
			struct foc_ab cur = {0.5f, -0.2f};
			struct foc_abc d = {0.6f, 0.45f, 0.45f};
			float t = 40.0f;
			float *fields[6] = {&cur.alpha, &cur.beta, &d.a, &d.b, &d.c, &t};

			if (f < 6U) {
				*fields[f] = bad[i];
			} else {
				for (unsigned int k = 0U; k < 6U; k++) {
					*fields[k] = bad[i];
				}
			}

			struct foc_ab r = foc_bridge_drop(&b, cur, d, t);
			/* |i_x| <= 2 I_MAX, r <= 2 r_bridge (1 + alpha (T_MAX - t_ref)). */
			float lim = 4.0f * FOC_BRIDGE_I_MAX * FIT1036_R_BRIDGE * 2.0f;

			zassert_true(in_range(r.alpha, -lim, lim) && in_range(r.beta, -lim, lim),
				     "field %u x %e", f, (double)bad[i]);
		}
	}
	/* NaN temperature counts as t_ref. */
	struct foc_ab a = foc_bridge_drop(&b, (struct foc_ab){1.0f, 0.0f},
					  (struct foc_abc){0.5f, 0.5f, 0.5f}, NAN);

	zassert_within((double)a.alpha, -(double)FIT1036_R_BRIDGE, 1e-6);
}

static struct foc_resist_params resist_params(void)
{
	return (struct foc_resist_params){
		.r0 = FIT1036_RW,
		.psi0 = FIT1036_PSI,
		.r_sigma0 = 0.2f,
		.psi_sigma0 = 0.05f * FIT1036_PSI,
		.r_rate = 2e-3f,
		.psi_rate = 1e-6f,
		.v_floor = 2e-3f,
		.i_min = 0.1f,
		.di_max = 0.1f,
		.dw_max = 30.0f,
		.t_block = 0.002f,
		.n_block = 4U,
		.ld = FIT1036_LD,
		.lq = FIT1036_LQ,
		.ts = 1.0f / 36000.0f,
	};
}

static bool resist_ok(const struct foc_resist *e, const struct foc_resist_params *p)
{
	return in_range(e->r, p->r0 / FOC_RESIST_R_SPAN, p->r0 * FOC_RESIST_R_SPAN) &&
	       in_range(e->psi, p->psi0 / FOC_RESIST_PSI_SPAN, p->psi0 * FOC_RESIST_PSI_SPAN) &&
	       in_range(e->p_rr, 0.0f, p->r_sigma0 * p->r_sigma0) &&
	       in_range(e->p_pp, 0.0f, p->psi_sigma0 * p->psi_sigma0) && isfinite(e->p_rp) &&
	       isfinite(e->r_meas) && in_range(e->r_meas_var, 0.0f, FLT_MAX);
}

/* A loaded hold period: 0.5 A along alpha, the voltage R i plus the dead time. */
static struct foc_resist_period resist_in(void)
{
	return (struct foc_resist_period){
		.b = {.duty = {0.56f, 0.47f, 0.47f},
		      .i0 = {0.5f, 0.0f},
		      .i1 = {0.5f, 0.0f},
		      .sc = {.sin = 0.0f, .cos = 1.0f},
		      .vbus = 24.0f},
		.omega = 0.0f,
		.t_pcb = 25.0f,
		.use = FOC_RESIST_Q | FOC_RESIST_D,
	};
}

/* Every parameter alone: rejected, and the estimator never updates. */
ZTEST(foc_nonfinite, test_resist_init)
{
	struct foc_bridge_params bp = bridge_params();
	struct foc_bridge b;
	struct foc_resist e;
	const struct foc_resist_period in = resist_in();

	zassert_true(foc_bridge_init(&b, &bp));
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f < 14U; f++) {
			struct foc_resist_params p = resist_params();
			float *fields[14] = {
				&p.r0,       &p.psi0,    &p.r_sigma0, &p.psi_sigma0, &p.r_rate,
				&p.psi_rate, &p.v_floor, &p.i_min,    &p.di_max,     &p.dw_max,
				&p.t_block,  &p.ld,      &p.lq,       &p.ts,
			};

			*fields[f] = bad[i];

			bool ok = foc_resist_init(&e, &p, &b);

			for (int k = 0; k < 8; k++) {
				(void)foc_resist_period(&e, &in);
			}
			if (ok) {
				zassert_true(resist_ok(&e, &p), "field %u x %e", f, (double)bad[i]);
			} else {
				zassert_true(e.r == 0.0f && e.psi == 0.0f && e.updates == 0U);
			}
		}
	}

	struct foc_resist_params p = resist_params();

	p.n_block = 1U;
	zassert_false(foc_resist_init(&e, &p, &b));
	p.n_block = FOC_RESIST_N_MAX + 1U;
	zassert_false(foc_resist_init(&e, &p, &b));
}

/* Each input alone and all at once, also as whole blocks: the estimate stays finite and in span. */
ZTEST(foc_nonfinite, test_resist_period)
{
	struct foc_bridge_params bp = bridge_params();
	struct foc_resist_params p = resist_params();
	struct foc_bridge b;
	struct foc_resist e;

	zassert_true(foc_bridge_init(&b, &bp));
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 12U; f++) {
			zassert_true(foc_resist_init(&e, &p, &b));
			for (int k = 0; k < 12; k++) {
				struct foc_resist_period in = resist_in();
				float *fields[12] = {
					&in.b.duty.a,   &in.b.duty.b,  &in.b.duty.c,
					&in.b.i0.alpha, &in.b.i0.beta, &in.b.i1.alpha,
					&in.b.i1.beta,  &in.b.sc.sin,  &in.b.sc.cos,
					&in.b.vbus,     &in.omega,     &in.t_pcb,
				};

				/* Alternate bad and good periods, then whole bad blocks. */
				bool hit = k % 2 == 0 || k >= 8;

				for (unsigned int n = 0U; hit && n < 12U; n++) {
					if (f == 12U || f == n) {
						*fields[n] = bad[i];
					}
				}
				(void)foc_resist_period(&e, &in);
				zassert_true(resist_ok(&e, &p), "field %u x %e k %d: r %e psi %e",
					     f, (double)bad[i], k, (double)e.r, (double)e.psi);
			}
		}
	}

	/* Good periods only: blocks are taken. */
	zassert_true(foc_resist_init(&e, &p, &b));
	for (int k = 0; k < 40; k++) {
		struct foc_resist_period in = resist_in();

		(void)foc_resist_period(&e, &in);
	}
	zassert_equal(e.updates, 10U);
	zassert_equal(e.gate, FOC_RESIST_UPDATED);
	zassert_true(resist_ok(&e, &p));
}

static struct foc_thermal_params thermal_params(void)
{
	return (struct foc_thermal_params){
		.r_ref = FIT1036_RW,
		.t_ref = 20.0f,
		.alpha = FIT1036_ALPHA,
		.c_th = 10.0f,
		.r_th = 20.0f,
		.p_w1 = 1e-4f,
		.p_w2 = 1e-7f,
		.t0 = 25.0f,
		.t_sigma0 = 5.0f,
		.w_rate = 0.1f,
		.amb_rate = 0.05f,
	};
}

static bool thermal_ok(const struct foc_thermal *t)
{
	float c = sqrtf(t->p_ww * t->p_aa);

	return in_range(t->tw, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX) &&
	       in_range(t->tamb, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX) &&
	       in_range(t->p_ww, 0.0f, FOC_THERMAL_VAR_MAX) &&
	       in_range(t->p_aa, 0.0f, FOC_THERMAL_VAR_MAX) && in_range(t->p_wa, -c, c) &&
	       isfinite(t->p_loss);
}

/* Every parameter alone: rejected, and the model never changes. */
ZTEST(foc_nonfinite, test_thermal_init)
{
	struct foc_thermal t;

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f < 11U; f++) {
			struct foc_thermal_params p = thermal_params();
			float *fields[11] = {
				&p.r_ref, &p.t_ref, &p.alpha,    &p.c_th,   &p.r_th,     &p.p_w1,
				&p.p_w2,  &p.t0,    &p.t_sigma0, &p.w_rate, &p.amb_rate,
			};

			*fields[f] = bad[i];

			bool ok = foc_thermal_init(&t, &p);

			foc_thermal_predict(&t, 1.0f, 1.0f, 100.0f);
			(void)foc_thermal_update(&t, FIT1036_RW, 1e-4f);
			zassert_true(thermal_ok(&t), "field %u x %e", f, (double)bad[i]);
			if (!ok) {
				zassert_true(t.tw == 0.0f && t.tamb == 0.0f && t.updates == 0U);
			}
		}
	}
}

/* Each input alone and all at once, repeated: finite and in range. */
ZTEST(foc_nonfinite, test_thermal_predict)
{
	struct foc_thermal_params p = thermal_params();
	struct foc_thermal t;

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 3U; f++) {
			float in[3] = {1e-3f, 0.25f, 100.0f};

			for (unsigned int n = 0U; n < 3U; n++) {
				if (f == 3U || f == n) {
					in[n] = bad[i];
				}
			}
			zassert_true(foc_thermal_init(&t, &p));
			for (int k = 0; k < 4; k++) {
				foc_thermal_predict(&t, in[0], in[1], in[2]);
				(void)foc_thermal_update(&t, FIT1036_RW * 1.1f, 1e-4f);
				zassert_true(thermal_ok(&t), "field %u x %e: tw %e", f,
					     (double)bad[i], (double)t.tw);
			}
		}
	}

	/* A NaN current heats like the largest one: the safe side for a limit. */
	zassert_true(foc_thermal_init(&t, &p));
	foc_thermal_predict(&t, 1.0f, NAN, 0.0f);
	zassert_equal(t.tw, FOC_THERMAL_T_MAX);
}

ZTEST(foc_nonfinite, test_thermal_update)
{
	struct foc_thermal_params p = thermal_params();
	struct foc_thermal t;

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 2U; f++) {
			float in[2] = {FIT1036_RW * 1.1f, 1e-4f};

			for (unsigned int n = 0U; n < 2U; n++) {
				if (f == 2U || f == n) {
					in[n] = bad[i];
				}
			}
			zassert_true(foc_thermal_init(&t, &p));
			for (int k = 0; k < 4; k++) {
				foc_thermal_predict(&t, 1e-3f, 0.25f, 0.0f);
				(void)foc_thermal_update(&t, in[0], in[1]);
				zassert_true(thermal_ok(&t), "field %u x %e: tw %e", f,
					     (double)bad[i], (double)t.tw);
			}
		}
	}
}

static struct foc_temp_params temp_params(void)
{
	return (struct foc_temp_params){
		.bridge = bridge_params(),
		.resist = resist_params(),
		.thermal = thermal_params(),
		.t_pcb = 25.0f,
		.t_limit = 120.0f,
		.t_band = 10.0f,
	};
}

/* A record as the controller writes it: two periods of resist_in(). */
static struct foc_rec temp_rec(void)
{
	struct foc_resist_period in = resist_in();
	struct foc_rec r = {.vbus = in.b.vbus};

	for (unsigned int k = 0U; k <= FOC_REC_N; k++) {
		r.i[k] = in.b.i0;
	}
	for (unsigned int k = 0U; k < FOC_REC_N; k++) {
		r.duty[k] = in.b.duty;
		r.theta[k] = 0.0f;
		r.use[k] = in.use;
	}
	return r;
}

static bool temp_ok(const struct foc_temp *t, const struct foc_temp_params *p)
{
	return resist_ok(&t->resist, &p->resist) && thermal_ok(&t->thermal) &&
	       in_range(t->derate, 0.0f, 1.0f);
}

/* Each own parameter alone: rejected, the step does nothing, no derating. */
ZTEST(foc_nonfinite, test_temp_init)
{
	struct foc_temp t;
	struct foc_rec r = temp_rec();

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f < 3U; f++) {
			struct foc_temp_params p = temp_params();
			float *fields[3] = {&p.t_pcb, &p.t_limit, &p.t_band};

			*fields[f] = bad[i];

			bool ok = foc_temp_init(&t, &p);

			foc_temp_step(&t, &r, 0.0f, 0.25f, 1e-3f);
			if (ok) {
				zassert_true(temp_ok(&t, &p), "field %u x %e", f, (double)bad[i]);
			} else {
				zassert_equal(t.derate, 1.0f);
				zassert_equal(t.recs, 0U);
				zassert_equal(t.thermal.updates, 0U);
			}
		}
	}

	/* A part's bad parameter rejects the whole. */
	struct foc_temp_params p = temp_params();

	p.thermal.c_th = NAN;
	zassert_false(foc_temp_init(&t, &p));
	p = temp_params();
	p.resist.r0 = -1.0f;
	zassert_false(foc_temp_init(&t, &p));
}

/* Each input alone and all at once, repeated: finite, in range, derate in [0, 1]. */
ZTEST(foc_nonfinite, test_temp_step)
{
	struct foc_temp_params p = temp_params();
	struct foc_temp t;

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 16U; f++) {
			zassert_true(foc_temp_init(&t, &p));
			for (int k = 0; k < 24; k++) {
				struct foc_rec r = temp_rec();
				float in[3] = {0.0f, 0.25f, 1e-3f}; /* omega, i2, dt */
				float *fields[16] = {
					&r.i[0].alpha, &r.i[0].beta,  &r.i[1].alpha, &r.i[2].beta,
					&r.duty[0].a,  &r.duty[1].c,  &r.theta[0],   &r.theta[1],
					&r.vbus,       &in[0],        &in[1],        &in[2],
					&r.i[1].beta,  &r.i[2].alpha, &r.duty[0].b,  &r.duty[1].a,
				};

				for (unsigned int n = 0U; n < 16U; n++) {
					if (f == 16U || f == n) {
						*fields[n] = bad[i];
					}
				}
				/* Every other step without a record: the loss from i2. */
				foc_temp_step(&t, (k % 2 == 0) ? &r : NULL, in[0], in[1], in[2]);
				zassert_true(temp_ok(&t, &p), "field %u x %e k %d: tw %e", f,
					     (double)bad[i], k, (double)t.thermal.tw);
			}
		}
	}

	/* Good records: blocks are taken (40 periods), the thermal model updated. */
	struct foc_rec r = temp_rec();

	zassert_true(foc_temp_init(&t, &p));
	for (int k = 0; k < 20; k++) {
		foc_temp_step(&t, &r, 0.0f, 0.0f, 1e-3f);
	}
	zassert_equal(t.recs, 20U);
	zassert_equal(t.resist.updates, 10U);
	zassert_equal(t.thermal.updates, 10U);

	/* Over the limit: no current; a NaN loss heats to the top, so 0 too. */
	p.t_limit = 30.0f;
	zassert_true(foc_temp_init(&t, &p));
	foc_temp_step(&t, NULL, 0.0f, 0.0f, 1e-3f);
	zassert_true(t.derate > 0.0f && t.derate < 1.0f, "derate %e", (double)t.derate);
	foc_temp_step(&t, NULL, 0.0f, NAN, 1.0f);
	zassert_equal(t.derate, 0.0f);
}

/* Bad ambient: rejected, nothing changed; a good one scales the R prior. */
ZTEST(foc_nonfinite, test_temp_reset)
{
	struct foc_temp_params p = temp_params();
	struct foc_rec r = temp_rec();
	struct foc_temp t, t0;

	zassert_true(foc_temp_init(&t, &p));
	for (int k = 0; k < 50; k++) {
		foc_temp_step(&t, &r, 0.0f, 0.25f, 1e-3f);
	}
	for (size_t i = 0; i < N_BAD; i++) {
		t0 = t;

		bool ok = foc_temp_reset(&t, bad[i]);

		if (ok) {
			zassert_true(temp_ok(&t, &(struct foc_temp_params){.resist = t.resist.p}) &&
					     thermal_ok(&t.thermal),
				     "%e", (double)bad[i]);
			zassert_within(t.thermal.tw, bad[i], 1e-3f * (fabsf(bad[i]) + 1.0f));
		} else {
			zassert_mem_equal(&t, &t0, sizeof(t), "%e", (double)bad[i]);
		}
		foc_temp_step(&t, &r, 0.0f, 0.25f, 1e-3f);
		zassert_true(temp_ok(&t, &(struct foc_temp_params){.resist = t.resist.p}));
	}

	/* 10 K above t_ref: r0 = r_ref (1 + 10 alpha), sigma and rate in proportion. */
	zassert_true(foc_temp_init(&t, &p));
	zassert_true(foc_temp_reset(&t, p.thermal.t_ref + 10.0f));

	float r0 = p.thermal.r_ref * (1.0f + 10.0f * p.thermal.alpha);
	float k = r0 / p.resist.r0;

	zassert_within(t.resist.r, r0, 1e-6f);
	zassert_within(t.resist.p.r_sigma0, p.resist.r_sigma0 * k, 1e-7f);
	zassert_within(t.resist.p.r_rate, p.resist.r_rate * k, 1e-9f);
	zassert_within(t.resist.psi, p.resist.psi0, 1e-9f);
	zassert_equal(t.resist.updates, 0U);
	zassert_within(t.thermal.tamb, p.thermal.t_ref + 10.0f, 1e-5f);

	/* The factor is limited; an estimator that did not initialise stays off. */
	p.thermal.alpha = 0.01f;
	zassert_true(foc_temp_init(&t, &p));
	zassert_true(foc_temp_reset(&t, FOC_THERMAL_T_MAX));
	zassert_within(t.resist.r, p.thermal.r_ref * FOC_TEMP_R_FACTOR_MAX, 1e-5f);
	p.t_pcb = NAN;
	zassert_false(foc_temp_init(&t, &p));
	zassert_false(foc_temp_reset(&t, 25.0f));
}

ZTEST(foc_nonfinite, test_seq_derate)
{
	struct foc_seq s;

	foc_seq_init(&s, &seq_cfg);
	for (size_t i = 0; i < N_BAD; i++) {
		foc_seq_derate(&s, bad[i]);
		zassert_true(in_range(s.i_max, 0.0f, seq_cfg.i_max), "%e: %e", (double)bad[i],
			     (double)s.i_max);
	}
	foc_seq_derate(&s, NAN);
	zassert_equal(s.i_max, 0.0f);
	foc_seq_derate(&s, 2.0f);
	zassert_equal(s.i_max, seq_cfg.i_max);
	foc_seq_derate(&s, 0.5f);
	zassert_equal(s.i_max, 0.5f * seq_cfg.i_max);
}

ZTEST_SUITE(foc_nonfinite, NULL, NULL, NULL, NULL, NULL);
