/*
 * SPDX-License-Identifier: MIT
 *
 * Harmonics of the electrical angle: evaluation, the Fourier fit, and the
 * sequencer's detent feedforward table.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>

ZTEST(foc_harm, test_eval)
{
	const struct foc_harm h[FOC_HARM_MAX] = {
		{.n = 2U, .a = 0.1f, .b = -0.05f}, {.n = 0U, .a = 9.0f}, {.n = 4U, .b = 0.02f}};

	for (int k = -20; k <= 20; k++) {
		float th = 0.3f * (float)k;
		float want =
			0.1f * cosf(2.0f * th) - 0.05f * sinf(2.0f * th) + 0.02f * sinf(4.0f * th);

		zassert_within(foc_harm_eval(h, th), want, 2e-5f, "th %f", (double)th);
	}
}

/* Samples spread evenly over whole periods: the coefficients come back, a DC offset drops out. */
ZTEST(foc_harm, test_fit_recovers)
{
	const unsigned int n[FOC_HARM_MAX] = {2U, 4U, 0U};
	const struct foc_harm h[FOC_HARM_MAX] = {
		{.n = 2U, .a = 0.08f, .b = -0.03f}, {.n = 4U, .a = -0.01f, .b = 0.02f}, {0}};
	struct foc_harm_fit f;
	struct foc_harm r[FOC_HARM_MAX];

	foc_harm_fit_init(&f, n);
	/* 3 electrical turns at 1000 samples each, plus 0.2 A of friction (DC). */
	for (int k = 0; k < 3000; k++) {
		float th = foc_wrap_pi(FOC_2PI_F * (float)k / 1000.0f);

		foc_harm_fit_add(&f, th, 0.2f + foc_harm_eval(h, th));
	}
	foc_harm_fit_add(&f, NAN, 1.0f);
	foc_harm_fit_add(&f, 0.0f, INFINITY);
	foc_harm_fit_get(&f, r);
	zassert_equal(f.count, 3000U, "non-finite samples skipped");
	for (unsigned int k = 0; k < 2U; k++) {
		zassert_equal(r[k].n, h[k].n);
		zassert_within(r[k].a, h[k].a, 1e-4f, "k %u a %f", k, (double)r[k].a);
		zassert_within(r[k].b, h[k].b, 1e-4f, "k %u b %f", k, (double)r[k].b);
	}
	zassert_equal(r[2].n, 0U);
}

/* The sequencer's table: sanitised on the way in. */
ZTEST(foc_harm, test_seq_set_detent)
{
	const struct foc_seq_cfg cfg = {.ts = 1e-3f,
					.pole_pairs = 11U,
					.j = 2.4e-5f,
					.psi = 0.0096f,
					.bw_speed_hz = 25.0f,
					.i_max = 0.8f,
					.accel = 500.0f,
					.w_max = 100.0f,
					.hfi = 1U,
					.bw_pos_hz = 20.0f};
	struct foc_seq s;
	const struct foc_harm h[FOC_HARM_MAX] = {
		{.n = 2U, .a = 5.0f, .b = -0.1f}, {.n = 4U, .a = NAN}, {.n = 100U, .a = 0.1f}};

	foc_seq_init(&s, &cfg);
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		zassert_equal(s.detent[k].n, 0U, "none by default");
	}
	foc_seq_set_detent(&s, h);
	zassert_equal(s.detent[0].n, 2U);
	zassert_equal(s.detent[0].a, 0.8f, "clamped to i_max");
	zassert_equal(s.detent[0].b, -0.1f);
	zassert_equal(s.detent[1].n, 0U, "NaN dropped");
	zassert_equal(s.detent[2].n, 0U, "order above 64 dropped");
}

/* In RUN at standstill, i_q carries the feedforward at the present angle. */
ZTEST(foc_harm, test_seq_applies_detent)
{
	const struct foc_seq_cfg cfg = {.ts = 1e-3f,
					.pole_pairs = 11U,
					.j = 2.4e-5f,
					.psi = 0.0096f,
					.bw_speed_hz = 25.0f,
					.i_max = 0.8f,
					.accel = 500.0f,
					.w_max = 100.0f,
					.hfi = 1U,
					.bw_pos_hz = 20.0f,
					.detent = {{.n = 2U, .a = 0.05f, .b = 0.02f}}};
	struct foc_seq s;

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, 0.0f);
	s.state = FOC_STATE_RUN;
	s.cmd = (struct foc_cmd){.state = FOC_STATE_RUN};

	struct foc_status st = {.state = FOC_STATE_RUN, .theta = 0.7f};

	(void)foc_seq_step(&s, &st);
	(void)foc_seq_step(&s, &st);

	float want = 0.05f * cosf(1.4f) + 0.02f * sinf(1.4f);

	zassert_within(s.i_det, want, 1e-4f, "i_det %f", (double)s.i_det);
	/* Rotor on its reference, not moving: the PI adds nothing yet. */
	zassert_within(s.cmd.i_ref.q, want, 1e-4f, "iq %f", (double)s.cmd.i_ref.q);
}

ZTEST_SUITE(foc_harm, NULL, NULL, NULL, NULL, NULL);
