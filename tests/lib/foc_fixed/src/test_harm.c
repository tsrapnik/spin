/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed harmonics: evaluation, Fourier fit, the sequencer's detent table
 * and feedforward (tests/lib/foc/src/test_harm.c in per unit).
 */

#include <zephyr/ztest.h>
#include "seq_test.h"

static foc_ang ang(double rad)
{
	double t = fmod(rad / (2.0 * ST_PI), 1.0);

	return (foc_ang)(uint32_t)llround((t < 0.0 ? t + 1.0 : t) * FX_TURN);
}

ZTEST(foc_fixed_harm, test_eval)
{
	const struct foc_harm h[FOC_HARM_MAX] = {{.n = 2U, .a = FOC_Q(0.1), .b = FOC_Q(-0.05)},
						 {.n = 0U, .a = FOC_Q(7.0)},
						 {.n = 4U, .b = FOC_Q(0.02)}};

	for (int k = -20; k <= 20; k++) {
		double th = 0.3 * k;
		double want = 0.1 * cos(2.0 * th) - 0.05 * sin(2.0 * th) + 0.02 * sin(4.0 * th);

		zassert_within(fx_d(foc_harm_eval(h, ang(th))), want, 2e-6, "th %f", th);
	}
	/* Only the first count entries. */
	zassert_within(fx_d(foc_harm_eval_n(h, 1U, 0U)), 0.1, 1e-7);
}

/* Large terms add in 64 bits and saturate once at the end. */
ZTEST(foc_fixed_harm, test_eval_saturates)
{
	struct foc_harm h[FOC_HARM_MAX];

	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		h[k] = (struct foc_harm){.n = k + 1U, .a = FOC_Q_MAX, .b = INT32_MIN};
	}
	/* At 0 all cosines are 1: sum 8 * max. */
	zassert_equal(foc_harm_eval(h, 0U), FOC_Q_MAX);
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		h[k].a = INT32_MIN;
	}
	zassert_equal(foc_harm_eval(h, 0U), -FOC_Q_MAX);
	/* Orders wrap modulo a turn: n theta of the largest order at the top angle. */
	h[0] = (struct foc_harm){.n = FOC_HARM_ORDER_MAX, .a = FOC_Q(0.5)};
	zassert_within(fx_d(foc_harm_eval_n(h, 1U, UINT32_MAX)), 0.5, 1e-6);
}

ZTEST(foc_fixed_harm, test_fit_recovers)
{
	const unsigned int n[FOC_HARM_MAX] = {2U, 4U, 0U};
	const struct foc_harm h[FOC_HARM_MAX] = {{.n = 2U, .a = FOC_Q(0.08), .b = FOC_Q(-0.03)},
						 {.n = 4U, .a = FOC_Q(-0.01), .b = FOC_Q(0.02)},
						 {0}};
	struct foc_harm_fit f;
	struct foc_harm r[FOC_HARM_MAX];

	foc_harm_fit_init(&f, n);
	foc_harm_fit_get(&f, r);
	zassert_equal(r[0].a, 0, "nothing before the first sample");
	/* 3 turns at 1000 samples each, plus 0.1 per unit of friction (DC). */
	for (int k = 0; k < 3000; k++) {
		foc_ang th = (foc_ang)(((uint64_t)k << 32) / 1000U);

		foc_harm_fit_add(&f, th, foc_q_add(FOC_Q(0.1), foc_harm_eval(h, th)));
	}
	foc_harm_fit_get(&f, r);
	zassert_equal(f.count, 3000U);
	for (unsigned int k = 0; k < 2U; k++) {
		zassert_equal(r[k].n, h[k].n);
		zassert_within(fx_d(r[k].a), fx_d(h[k].a), 5e-5, "k %u a %f", k, fx_d(r[k].a));
		zassert_within(fx_d(r[k].b), fx_d(h[k].b), 5e-5, "k %u b %f", k, fx_d(r[k].b));
	}
	zassert_equal(r[2].n, 0U);

	/* Extreme samples: no overflow, the result saturates. */
	foc_harm_fit_init(&f, n);
	for (int k = 0; k < 100000; k++) {
		foc_harm_fit_add(&f, 0U, (k & 1) ? FOC_Q_MAX : FOC_Q_MAX - 1);
	}
	foc_harm_fit_get(&f, r);
	zassert_equal(r[0].a, FOC_Q_MAX, "2 x max saturates");
	zassert_equal(r[0].b, 0);
}

static struct foc_seq_cfg cfg_h(void)
{
	struct foc_seq_cfg c = {
		.bw_speed = st_bw(25.0),
		.i_max = st_i(0.8),
		.accel = st_acc(500.0),
		.w_max = st_w(100.0),
		.hfi = 1U,
		.bw_pos = st_bw(20.0),
	};

	st_base(&c, 2.4e-5, 0.0096);
	return c;
}

ZTEST(foc_fixed_harm, test_seq_set_detent)
{
	const struct foc_seq_cfg cfg = cfg_h();
	struct foc_seq s;
	const struct foc_harm h[FOC_HARM_MAX] = {{.n = 2U, .a = st_i(5.0), .b = st_i(-0.1)},
						 {.n = 4U, .a = INT32_MIN},
						 {.n = 100U, .a = st_i(0.1)}};

	foc_seq_init(&s, &cfg);
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		zassert_equal(s.detent[k].n, 0U, "none by default");
	}
	foc_seq_set_detent(&s, h);
	zassert_equal(s.detent[0].n, 2U);
	zassert_equal(s.detent[0].a, cfg.i_max, "clamped to i_max");
	zassert_equal(s.detent[0].b, st_i(-0.1));
	zassert_equal(s.detent[1].a, -cfg.i_max, "INT32_MIN clamped");
	zassert_equal(s.detent[2].n, 0U, "order above 64 dropped");
}

ZTEST(foc_fixed_harm, test_seq_applies_detent)
{
	struct foc_seq_cfg cfg = cfg_h();
	struct foc_seq s;

	cfg.detent[0] = (struct foc_harm){.n = 2U, .a = st_i(0.05), .b = st_i(0.02)};
	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, 0);
	s.state = FOC_STATE_RUN;
	s.cmd = (struct foc_cmd){.state = FOC_STATE_RUN};

	struct foc_status st = {.state = FOC_STATE_RUN, .theta = ang(0.7)};

	(void)foc_seq_step(&s, &st);
	(void)foc_seq_step(&s, &st);

	double want = 0.05 * cos(1.4) + 0.02 * sin(1.4);

	zassert_within(st_id(s.i_det), want, 1e-5, "i_det %f", st_id(s.i_det));
	/* Rotor on its reference, not moving: the PI adds nothing yet. */
	zassert_within(st_id(s.cmd.i_ref.q), want, 1e-5, "iq %f", st_id(s.cmd.i_ref.q));
}

ZTEST_SUITE(foc_fixed_harm, NULL, NULL, NULL, NULL, NULL);
