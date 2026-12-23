/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed-point HF injection: saliency acceptance, alternating injection with
 * the duty delay, split of fundamental and HF response, angle error curve.
 */

#include <stdlib.h>
#include <zephyr/ztest.h>

#include "foc_test_core.h"

ZTEST(foc_fixed_hfi, test_init_saliency)
{
	struct foc_hfi h;

	foc_hfi_init(&h, ft_pu(0.2f), 0U, FOC_Q_GAIN_ZERO);
	/* ks = 0.2 rounded to 2^-28: k_eps off by 12.5 x 1.9e-9. */
	zassert_within(ft_gain_d(h.k_eps), 3.0, 1e-7);
	foc_hfi_init(&h, ft_pu(-0.2f), 0U, FOC_Q_GAIN_ZERO);
	zassert_within(ft_gain_d(h.k_eps), -2.0, 1e-7);

	const foc_q bad[] = {0,         ft_pu(0.005f), ft_pu(-0.005f), ft_pu(0.95f), ft_pu(-0.95f),
			     INT32_MIN, INT32_MAX};

	for (size_t k = 0; k < ARRAY_SIZE(bad); k++) {
		foc_hfi_init(&h, bad[k], 0U, FOC_Q_GAIN_ZERO);
		zassert_equal(h.k_eps.m, 0, "ks %d", bad[k]);
	}
	/* Delay clamped, negative threshold dropped. */
	foc_hfi_init(&h, ft_pu(0.2f), 7U, (struct foc_q_gain){.m = -5, .sh = 3});
	zassert_equal(h.delay, FOC_DUTY_DELAY_MAX);
	zassert_equal(h.di_min.m, 0);
}

ZTEST(foc_fixed_hfi, test_inject_alternates_with_delay)
{
	for (unsigned int delay = 0U; delay <= FOC_DUTY_DELAY_MAX; delay++) {
		const foc_q vh = ft_v(1.5f);
		struct foc_q_sincos sc = ft_sincos(0.5f);
		struct foc_hfi h;

		foc_hfi_init(&h, ft_pu(0.2f), delay, FOC_Q_GAIN_ZERO);
		for (int k = 0; k < 6; k++) {
			foc_q want =
				(k - (int)delay < 0) ? 0 : (((k - (int)delay) % 2 == 0) ? vh : -vh);
			struct foc_ab v = foc_hfi_inject(&h, ft_ang(0.5f), sc, vh);

			zassert_equal(v.alpha, foc_q_mul((k % 2 == 0) ? vh : -vh, sc.cos));
			zassert_equal(h.h[0].u, want, "delay %u k %d", delay, k);
		}
		zassert_equal(foc_hfi_axis(&h), ft_ang(0.5f));
	}
}

ZTEST(foc_fixed_hfi, test_split)
{
	struct foc_hfi h;
	const foc_q vh = ft_v(1.5f);
	const struct foc_ab fund = {ft_i(0.7f), ft_i(-0.3f)};
	const struct foc_ab di = {ft_i(0.05f), ft_i(0.02f)};
	struct foc_q_sincos sc = ft_sincos(0.0f);

	foc_hfi_init(&h, ft_pu(0.2f), 0U, FOC_Q_GAIN_ZERO);
	/* The current steps by +-di each period around fund. */
	for (int k = 0; k < 6; k++) {
		(void)foc_hfi_inject(&h, 0U, sc, vh);

		int s = (k % 2 == 0) ? 1 : -1;
		struct foc_ab i = {fund.alpha + s * di.alpha / 2, fund.beta + s * di.beta / 2};
		struct foc_hfi_split r = foc_hfi_split(&h, i);

		if (k == 0) {
			zassert_equal(r.hf_valid, 0U);
			continue;
		}
		zassert_equal(r.hf_valid, 1U);
		zassert_true(abs(r.fund.alpha - fund.alpha) <= 1 &&
			     abs(r.fund.beta - fund.beta) <= 1);
		zassert_true(abs(r.hf.alpha - di.alpha) <= 1 && abs(r.hf.beta - di.beta) <= 1,
			     "k %d: %d %d", k, r.hf.alpha, di.alpha);
	}
}

/*
 * Response of a salient motor (L_d, L_q, rotor axis th) to u along the
 * estimate; the error is ~ the angle error for small errors and follows
 * k_eps q / d exactly.
 */
ZTEST(foc_fixed_hfi, test_error_curve)
{
	const double ld = 1.2e-3, lq = 1.8e-3, ts = 50e-6, u = 1.5;
	const double ks = (lq - ld) / (lq + ld);
	struct foc_hfi h;

	foc_hfi_init(&h, ft_pu((float)ks), 0U, ft_gain(0.25 * ts / lq * FT_R_BASE));
	for (double dl = -1.2; dl <= 1.2; dl += 0.01) {
		const double th_hat = 0.4;
		struct foc_q_sincos sc = ft_sincos((float)th_hat);

		(void)foc_hfi_inject(&h, ft_ang((float)th_hat), sc, ft_v((float)u));
		/* In the estimated frame. */
		double sg = 0.5 * (1.0 / ld + 1.0 / lq), dg = 0.5 * (1.0 / ld - 1.0 / lq);
		double d = u * ts * (sg + dg * cos(2.0 * dl)), q = u * ts * dg * sin(2.0 * dl);
		double a = d * cos(th_hat) - q * sin(th_hat), b = d * sin(th_hat) + q * cos(th_hat);
		foc_q eps = foc_hfi_error(&h, (struct foc_ab){ft_i((float)a), ft_i((float)b)});
		double want = fmin(1.0, fmax(-1.0, (1.0 + ks) / (2.0 * ks) * q / d));

		/* CONFIG_PMSM_FOC_FIXED_FAST: 24-bit products in the transforms. */
		zassert_within(ft_d_of(eps), want,
			       IS_ENABLED(CONFIG_PMSM_FOC_FIXED_FAST) ? 1e-4 : 2e-5, "dl %f: %f %f",
			       dl, ft_d_of(eps), want);
		if (fabs(dl) < 0.1) {
			zassert_within(ft_d_of(eps), dl, 0.01 * fabs(dl) + 1e-5);
		}
	}
	/* Below the threshold (a quarter of ts / L_q per volt), or negative: no error. */
	zassert_equal(foc_hfi_error(&h, (struct foc_ab){ft_i(1e-4f), ft_i(1e-4f)}), 0);
	zassert_equal(foc_hfi_error(&h, (struct foc_ab){ft_i(-1.0f), 0}), 0);
}

ZTEST_SUITE(foc_fixed_hfi, NULL, NULL, NULL, NULL, NULL);
