/*
 * SPDX-License-Identifier: MIT
 *
 * Duty history and current/back-EMF observer against its own discrete model.
 * Shared by both cores (foc_test_core.h).
 */

#include <math.h>
#include <zephyr/ztest.h>
#include "foc_test_core.h"

#define PI_D 3.14159265358979323846

#define RS  3.6
#define LS  1.5e-3
#define TS  50e-6
#define PSI 0.011
#define BW  2000.0f

/* Duty steps of the history test; the fixed core holds Q16 duties in [0, 1). */
#define DK FT_TOL(1.0f, 0.125f)

/*
 * Current and EMF match. Fixed core: the EMF is rotated with the sin table
 * (error 4.8e-6) twice per step, a bias of up to 1.4e-4 V on 13 V.
 */
#define TOL_I 1e-5
#define TOL_E FT_TOL(1e-4, 3e-4)

#define AB_I(a, b) ((struct foc_ab){ft_i((float)(a)), ft_i((float)(b))})
#define AB_V(a, b) ((struct foc_ab){ft_v((float)(a)), ft_v((float)(b))})

static void init(struct foc_obs *o)
{
	ft_obs_init(o, RS, LS, TS, BW, 6.0f, 48.0f);
}

ZTEST(foc_observer, test_duty_hist_delay)
{
	for (unsigned int delay = 0; delay <= FOC_DUTY_DELAY_MAX + 1U; delay++) {
		unsigned int eff = MIN(delay, FOC_DUTY_DELAY_MAX);
		struct foc_duty_hist h;

		foc_duty_hist_init(&h, delay);
		/*
		 * Duty written in cycle k is d = k; at sample k the period
		 * before ran on k - 1 - delay.
		 */
		for (int k = 0; k < 8; k++) {
			struct ft_duty d = ft_duty_si(foc_duty_hist_applied(&h));
			float expect =
				(k - 1 - (int)eff >= 0) ? (float)(k - 1 - (int)eff) * DK : 0.5f;

			zassert_equal(d.a, expect, "delay %u k %d: %f", delay, k, (double)d.a);
			zassert_true(d.b == d.a && d.c == d.a);
			foc_duty_hist_push(
				&h, ft_duty_core((float)k * DK, (float)k * DK, (float)k * DK));
		}
	}
}

ZTEST(foc_observer, test_coefficients)
{
	struct foc_obs o;
	double a = exp(-RS * TS / LS), b = (1.0 - a) / RS;
	double z = exp(-2.0 * PI_D * (double)BW * TS);

	init(&o);
	zassert_within(ft_obs_a(&o), a, 1e-6);
	zassert_within(ft_obs_b(&o), b, 1e-6 * b);

	/* Error dynamics at omega = 0: both roots at z. */
	double tr = (1.0 - ft_obs_gi(&o)) * ft_obs_a(&o) + 1.0 - ft_obs_ge(&o) * ft_obs_b(&o);
	double det = (1.0 - ft_obs_gi(&o)) * ft_obs_a(&o);

	zassert_within(tr, 2.0 * z, 1e-5, "trace %f", tr);
	zassert_within(det, z * z, 1e-5, "det %f", det);

	/* R = 0: b is the limit ts / L. */
	ft_obs_init(&o, 0.0, LS, TS, BW, 6.0f, 48.0f);
	zassert_equal(ft_obs_a(&o), 1.0);
	zassert_within(ft_obs_b(&o), TS / LS, 1e-7 * TS / LS);
}

/*
 * Data from the observer's own model (rotating EMF at mid-period, current by
 * exact ZOH) in double precision: the estimates converge to float accuracy
 * from zero, in either direction of rotation and with a voltage applied.
 */
ZTEST(foc_observer, test_converges_on_model)
{
	const double ws[] = {550.0, -550.0, 1200.0, 0.0};

	for (size_t n = 0; n < ARRAY_SIZE(ws); n++) {
		const double w = ws[n], a = exp(-RS * TS / LS), b = (1.0 - a) / RS;
		double ia = 0.0, ib = 0.0, th = 0.4;
		double e_max = 0.0;
		struct foc_obs o;

		init(&o);
		for (int k = 0; k < 400; k++) {
			double va = 3.0 * cos(1e3 * k * TS), vb = -2.0;
			double tm = th + 0.5 * w * TS;
			double ea = -w * PSI * sin(tm), eb = w * PSI * cos(tm);
			struct foc_ab e;

			ia = a * ia + b * (va - ea);
			ib = a * ib + b * (vb - eb);
			th += w * TS;
			e = foc_obs_step(&o, AB_I(ia, ib), AB_V(va, vb), ft_w((float)w));
			if (k >= 300) {
				e_max = fmax(e_max,
					     hypot((double)ft_si_v(e.alpha) + w * PSI * sin(th),
						   (double)ft_si_v(e.beta) - w * PSI * cos(th)));
				zassert_within((double)ft_si_i(o.i.alpha), ia, TOL_I);
				zassert_within((double)ft_si_i(o.i.beta), ib, TOL_I);
			}
		}
		zassert_true(e_max < TOL_E, "w %f: |e error| %e", w, e_max);
	}
}

/* Step response of the error from a 1 V EMF offset: 2 % after about 6 / (2 pi bw). */
ZTEST(foc_observer, test_bandwidth)
{
	struct foc_obs o;
	const float e_true = 1.0f;
	/* Locked rotor with a constant 1 V "EMF": i settles at -1/R. */
	double i = 0.0, a = exp(-RS * TS / LS), b = (1.0 - a) / RS;
	int k98 = -1;

	init(&o);
	for (int k = 0; k < 200; k++) {
		i = a * i + b * (0.0 - (double)e_true);
		(void)foc_obs_step(&o, AB_I(i, 0.0), (struct foc_ab){0}, ft_w(0.0f));
		if (k98 < 0 && fabsf(ft_si_v(o.e.alpha) - e_true) < 0.02f * e_true) {
			k98 = k;
		}
	}
	/* Critically damped double pole: 2 % at about 5.8 time constants. */
	double t98 = (k98 + 1) * TS * 2.0 * PI_D * (double)BW;

	zassert_true(t98 > 4.5 && t98 < 7.5, "t98 %f (k %d)", t98, k98);
	zassert_within(ft_si_v(o.e.alpha), e_true, 1e-4f);
	zassert_within(ft_si_v(o.e.beta), 0.0f, FT_TOL(1e-6f, 1e-6f));
}

#if !FT_FIXED
/* A NaN measurement makes the observer coast on its model. */
ZTEST(foc_observer, test_nan_current_coasts)
{
	struct foc_obs o, ref;
	const struct foc_ab v = {2.0f, -1.0f};

	init(&o);
	o.e = (struct foc_ab){1.0f, 0.5f};
	o.i = (struct foc_ab){0.3f, 0.1f};
	ref = o;
	(void)foc_obs_step(&o, (struct foc_ab){NAN, NAN}, v, 500.0f);
	zassert_equal(o.err.alpha, 0.0f);
	zassert_equal(o.err.beta, 0.0f);

	/* Same as feeding the predicted current. */
	struct foc_ab i_pred = o.i;

	(void)foc_obs_step(&ref, i_pred, v, 500.0f);
	zassert_within(ref.e.alpha, o.e.alpha, 1e-6f);
	zassert_within(ref.e.beta, o.e.beta, 1e-6f);
}

#endif /* !FT_FIXED */

ZTEST(foc_observer, test_reset)
{
	struct foc_obs o;

	init(&o);
	(void)foc_obs_step(&o, AB_I(1.0, 1.0), AB_V(5.0, 0.0), ft_w(100.0f));
	foc_obs_reset(&o);
	zassert_true(o.i.alpha == 0 && o.i.beta == 0 && o.e.alpha == 0 && o.e.beta == 0 &&
		     o.err.alpha == 0 && o.err.beta == 0);
	zassert_true(ft_obs_ge(&o) > 0.0);
}

ZTEST_SUITE(foc_observer, NULL, NULL, NULL, NULL, NULL);
