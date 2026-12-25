/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed sequencer on a scripted status: the cases of
 * tests/lib/foc/src/test_seq.c in per unit (seq_test.h converts the float
 * tests' SI settings), plus the turn counter's signed wrap.
 */

#include <zephyr/ztest.h>
#include "seq_test.h"

static struct foc_seq_cfg cfg_v1(void)
{
	struct foc_seq_cfg c = {
		.bw_speed = st_bw(50.0),
		.i_max = st_i(1.4),
		.i_start = st_i(1.0),
		.t_align = 100U,
		.accel_start = st_acc(300.0),
		.w_handover = st_w(30.0),
		.accel = st_acc(500.0),
		.w_max = st_w(100.0),
	};

	st_base(&c, 6e-6, 0.011);
	return c;
}

/* Status as the controller reports it once it follows the command. */
static struct foc_status follow(const struct foc_cmd *c)
{
	return (struct foc_status){.state = c->state, .omega = c->w_forced};
}

/* Step until the state changes, at most n steps; returns the steps taken. */
static int until_change(struct foc_seq *s, struct foc_status *st, int n)
{
	enum foc_state from = s->state;

	for (int k = 1; k <= n; k++) {
		*st = follow(foc_seq_step(s, st));
		if (s->state != from) {
			return k;
		}
	}
	return -1;
}

ZTEST(foc_fixed_seq, test_sequence_and_timing)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	for (int k = 0; k < 10; k++) {
		zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	}
	foc_seq_start(&s, st_w(60.0));
	zassert_equal(until_change(&s, &st, 1), 1);
	zassert_equal(s.state, FOC_STATE_ALIGN);
	zassert_equal(s.cmd.pll_hold, 1U);
	int n = until_change(&s, &st, 200);

	zassert_true(n >= 99 && n <= 101, "align %d", n);
	zassert_equal(s.state, FOC_STATE_IF);
	n = until_change(&s, &st, 200);
	zassert_true(n >= 99 && n <= 101, "I/f %d", n);
	zassert_equal(s.state, FOC_STATE_RUN);
	zassert_equal(s.cmd.state, FOC_STATE_RUN);
	zassert_equal(s.w_ref, cfg.w_handover);
}

/* Align: d ramps over the first half, the vector turns +90 degrees in the third quarter. */
ZTEST(foc_fixed_seq, test_align_profile)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	const int dirs[] = {1, -1};

	for (size_t i = 0; i < ARRAY_SIZE(dirs); i++) {
		struct foc_seq s;
		struct foc_status st = {0};
		double turn = 0.0;
		foc_q id_max = 0;

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, dirs[i] * st_w(50.0));
		(void)foc_seq_step(&s, &st);
		while (s.state == FOC_STATE_ALIGN) {
			const struct foc_cmd *c = foc_seq_step(&s, &st);

			if (s.state != FOC_STATE_ALIGN) {
				break;
			}
			zassert_true(c->i_ref.d >= id_max, "d current falls");
			id_max = c->i_ref.d;
			zassert_true(s.t > 50U || c->w_forced == 0);
			turn += fx_d(c->w_forced) * ST_WB * ST_TS;
			zassert_equal(c->i_ref.q, 0);
		}
		zassert_equal(id_max, cfg.i_start);
		zassert_within(turn, dirs[i] * 0.5 * ST_PI, 0.07, "turn %f", turn);
	}
}

/* I/f: forced speed ramps in the start direction, PLL released at half the handover. */
ZTEST(foc_fixed_seq, test_if_ramp_and_release)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, st_w(-50.0));
	while (s.state != FOC_STATE_IF) {
		st = follow(foc_seq_step(&s, &st));
	}
	foc_q w_prev = 0;

	while (s.state == FOC_STATE_IF) {
		const struct foc_cmd *c = foc_seq_step(&s, &st);

		if (s.state != FOC_STATE_IF) {
			break;
		}
		zassert_equal(c->i_ref.d, cfg.i_start);
		zassert_equal(c->w_forced, foc_q_max(w_prev - cfg.accel_start, -cfg.w_handover));
		w_prev = c->w_forced;
		zassert_equal(c->pll_hold, (s.w_forced > -cfg.w_handover / 2) ? 1U : 0U, "w %f",
			      st_wd(s.w_forced));
	}
}

/* Handover: speed PI preloaded with i_start sin(delta). */
ZTEST(foc_fixed_seq, test_handover_preload)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	const double deltas[] = {0.0, 0.3, -0.4, -ST_PI};

	for (size_t i = 0; i < ARRAY_SIZE(deltas); i++) {
		struct foc_seq s;
		struct foc_status st = {0};
		int32_t d = (int32_t)llround(deltas[i] / (2.0 * ST_PI) * FX_TURN);

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, st_w(50.0));
		while (s.state != FOC_STATE_RUN) {
			st = follow(foc_seq_step(&s, &st));
			st.delta = d;
		}
		zassert_within(st_id(s.speed.integ), sin(deltas[i]), 2e-6);
		zassert_within(st_id(s.cmd.i_ref.q), sin(deltas[i]), 2e-6);
		zassert_equal(s.cmd.i_ref.d, 0);
	}
}

/* RUN: reference ramps at accel; target clamped to [w_handover, w_max] in the start direction. */
ZTEST(foc_fixed_seq, test_run_ramp_and_clamp)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, st_w(60.0));
	while (s.state != FOC_STATE_RUN) {
		st = follow(foc_seq_step(&s, &st));
	}
	st.omega_f = cfg.w_handover;
	(void)foc_seq_step(&s, &st);
	zassert_within(st_wd(s.w_ref), 30.5, 1e-4);
	for (int k = 0; k < 100; k++) {
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.w_ref, st_w(60.0));
	/* Speed below the reference: positive q current. */
	zassert_true(s.cmd.i_ref.q > 0 && s.cmd.i_ref.q <= cfg.i_max);

	const struct {
		foc_q w, t;
	} cases[] = {{st_w(1000.0), cfg.w_max},   {st_w(-50.0), cfg.w_handover},
		     {st_w(5.0), cfg.w_handover}, {INT32_MIN, cfg.w_handover},
		     {INT32_MAX, cfg.w_max},      {st_w(45.0), st_w(45.0)}};

	for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
		foc_seq_set_speed(&s, cases[k].w);
		zassert_equal(s.target, cases[k].t, "k %zu", k);
	}
	/* Start in reverse: the target is negative. */
	foc_seq_stop(&s);
	(void)foc_seq_step(&s, &st);
	foc_seq_start(&s, st_w(-10.0));
	zassert_equal(s.target, -cfg.w_handover);
	zassert_equal(s.dir, -1);
}

/* Start is ignored unless stopped; stop works from every state. */
ZTEST(foc_fixed_seq, test_start_stop)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	const enum foc_state at[] = {FOC_STATE_ALIGN, FOC_STATE_IF, FOC_STATE_RUN};

	for (size_t i = 0; i < ARRAY_SIZE(at); i++) {
		struct foc_seq s;
		struct foc_status st = {0};

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, st_w(50.0));
		while (s.state != at[i]) {
			st = follow(foc_seq_step(&s, &st));
		}
		foc_seq_start(&s, st_w(-80.0));
		zassert_equal(s.dir, 1);
		zassert_equal(s.target, st_w(50.0));
		foc_seq_stop(&s);
		st = follow(foc_seq_step(&s, &st));
		zassert_equal(st.state, FOC_STATE_STOP);
		zassert_equal(s.state, FOC_STATE_STOP);
		foc_seq_start(&s, st_w(50.0));
		zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_ALIGN);
	}
}

/* A FAULT status latches with its bits; only stop leaves it. */
ZTEST(foc_fixed_seq, test_fault_latches)
{
	const struct foc_seq_cfg cfg = cfg_v1();
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, st_w(50.0));
	while (s.state != FOC_STATE_IF) {
		st = follow(foc_seq_step(&s, &st));
	}
	st = (struct foc_status){.state = FOC_STATE_FAULT, .faults = FOC_FAULT_UV};
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_FAULT);
	zassert_equal(s.faults, FOC_FAULT_UV);
	st.faults = FOC_FAULT_UV | FOC_FAULT_OC;
	(void)foc_seq_step(&s, &st);
	st = (struct foc_status){.state = FOC_STATE_STOP};
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_FAULT);
	zassert_equal(s.faults, FOC_FAULT_UV);
	foc_seq_start(&s, st_w(50.0));
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_FAULT);

	foc_seq_stop(&s);
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	st.state = FOC_STATE_FAULT;
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	foc_seq_start(&s, st_w(50.0));
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	zassert_equal(s.state, FOC_STATE_STOP);
	st.state = FOC_STATE_STOP;
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_ALIGN);
	zassert_equal(s.faults, 0U);
}

/* Zero-speed start: HF lock, polarity windows, the decision, RUN with the flip. */
ZTEST(foc_fixed_seq, test_polarity)
{
	struct foc_seq_cfg cfg = cfg_v1();
	const foc_q par2[] = {FOC_Q(0.12), FOC_Q(0.08), FOC_Q(0.1005)};

	cfg.hfi = 1U;
	cfg.t_lock = 50U;
	cfg.i_pol = st_i(0.5);
	cfg.t_pol_ramp = 3U;
	cfg.t_pol_meas = 5U;
	for (size_t i = 0; i < ARRAY_SIZE(par2); i++) {
		struct foc_seq s;
		struct foc_status st = {0};

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, 0);
		for (int k = 0; k < 200 && s.state != FOC_STATE_RUN && s.state != FOC_STATE_FAULT;
		     k++) {
			const struct foc_cmd *c = foc_seq_step(&s, &st);

			zassert_true(c->i_ref.d >= 0 && c->i_ref.d <= cfg.i_pol);
			st.state = c->state;
			st.hf_meas = c->hf_meas;
			st.hf_n = 5U;
			st.hf_par = (c->hf_meas == 2U) ? par2[i] : FOC_Q(0.1);
		}
		if (i < 2) {
			zassert_equal(s.state, FOC_STATE_RUN, "i %zu", i);
			zassert_equal(s.pol_flipped, (i == 1) ? 1U : 0U);
			zassert_equal(s.cmd.flip, (i == 1) ? 1U : 0U);
			zassert_within(fx_d(s.pol_ratio), fx_d(par2[i]) / 0.1, 1e-6);
		} else {
			zassert_equal(s.state, FOC_STATE_FAULT, "too little contrast");
			zassert_equal(s.faults, FOC_FAULT_HFI);
		}
	}
}

/* Position loop: zero-speed start settings plus 10 Hz position bandwidth, 0.5 rad lag. */
static struct foc_seq_cfg cfg_pos(void)
{
	struct foc_seq_cfg c = cfg_v1();

	c.hfi = 1U;
	c.t_lock = 50U;
	c.i_pol = st_i(0.5);
	c.t_pol_ramp = 3U;
	c.t_pol_meas = 5U;
	c.bw_pos = st_bw(10.0);
	c.lag = st_pos(0.5);
	return c;
}

static void enter_run(struct foc_seq *s, const struct foc_seq_cfg *c)
{
	foc_seq_init(s, c);
	foc_seq_start(s, 0);
	s->state = FOC_STATE_RUN;
	s->cmd = (struct foc_cmd){.state = FOC_STATE_RUN};
}

/* Status of a rotor at the electrical position p, speed w (per unit). */
static struct foc_status at_p(foc_pos p, foc_q w)
{
	return (struct foc_status){.state = FOC_STATE_RUN,
				   .turns = (uint32_t)((uint64_t)p >> 32),
				   .theta = (foc_ang)p,
				   .omega_f = w};
}

/* Rotor at mechanical position x (rad) from origin, speed w (mechanical rad/s). */
static struct foc_status at(foc_pos origin, double x, double w)
{
	return at_p((foc_pos)((uint64_t)origin + (uint64_t)st_pos(x)), st_w(w));
}

/* A rotor that follows the reference exactly. */
static struct foc_status follow_ref(const struct foc_seq *s)
{
	return at_p((foc_pos)((uint64_t)s->origin + (uint64_t)s->pos_ref), s->w_ref);
}

/* Origins: turn counter about to wrap through 0, and through INT32_MAX (signed wrap). */
static foc_pos origin_n(int n)
{
	const uint32_t turns[] = {0xfffffff0U, 0x7ffffff0U};

	return foc_pos_make(turns[n], 0x1e8f8a6dU);
}

static foc_pos origin0;

static void *setup(void)
{
	origin0 = origin_n(0);
	return NULL;
}

ZTEST(foc_fixed_seq, test_position_move_profile)
{
	const struct foc_seq_cfg c = cfg_pos();
	const double targets[] = {62.83, -62.83, 0.01, -1.0, 3.0};
	const double v_move = 30.0;
	const double acc = st_wd(c.accel) / ST_TS;

	for (size_t m = 0; m < 2U * ARRAY_SIZE(targets); m++) {
		size_t n = m % ARRAY_SIZE(targets);
		foc_pos o = origin_n((int)(m / ARRAY_SIZE(targets)));
		struct foc_seq s;
		struct foc_status st = at(o, 0.0, 0.0);
		double x = targets[n];
		int k_end = -1;

		enter_run(&s, &c);
		(void)foc_seq_step(&s, &st);
		zassert_equal(s.origin_set, 1U);
		zassert_true(foc_seq_set_position(&s, st_pos(x), st_w(v_move)));
		for (int k = 0; k < 4000; k++) {
			foc_q w0 = s.w_ref;
			double p0 = st_posd(s.pos_ref);

			st = follow_ref(&s);
			(void)foc_seq_step(&s, &st);

			double p = st_posd(s.pos_ref);

			zassert_true(foc_q_abs(s.w_ref) <= st_w(v_move), "m %zu: w %f", m,
				     st_wd(s.w_ref));
			zassert_true(foc_q_abs(s.w_ref - w0) <= c.accel || s.pos_ref == st_pos(x),
				     "m %zu k %d: dw %f", m, k, st_wd(s.w_ref - w0));
			zassert_true((p - p0) * x >= -1e-9 && fabs(p) <= fabs(x) + 1e-6,
				     "m %zu k %d: %f p0 %f w %f", m, k, p, p0, st_wd(s.w_ref));
			if (k_end < 0 && s.w_ref == 0 && s.pos_ref == st_pos(x)) {
				k_end = k + 1;
			}
		}
		zassert_equal(s.pos_ref, st_pos(x), "m %zu: lands exactly", m);
		zassert_equal(s.w_ref, 0, "m %zu", m);

		double d = fabs(x);
		double t = (d > v_move * v_move / acc) ? d / v_move + v_move / acc
						       : 2.0 * sqrt(d / acc);

		zassert_true(fabs(k_end * ST_TS - t) < 0.003 + 0.01 * t,
			     "m %zu: %d steps, expected %f s", m, k_end, t);
	}
}

ZTEST(foc_fixed_seq, test_position_retarget)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_position(&s, st_pos(100.0), st_w(50.0)));
	for (int k = 0; k < 300; k++) {
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.w_ref, st_w(50.0));
	zassert_true(foc_seq_set_position(&s, st_pos(-1.0), 0), "w 0: w_max");
	zassert_equal(s.w_move, c.w_max);
	for (int k = 0; k < 3000; k++) {
		foc_q w0 = s.w_ref;

		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
		zassert_true(foc_q_abs(s.w_ref - w0) <= c.accel || s.pos_ref == st_pos(-1.0),
			     "k %d", k);
	}
	zassert_equal(s.pos_ref, st_pos(-1.0));
	zassert_equal(s.w_ref, 0);
}

ZTEST(foc_fixed_seq, test_position_error_law)
{
	const struct foc_seq_cfg c = cfg_pos();
	const double k = 2.0 * ST_PI * 10.0;
	const double acc = st_wd(c.accel) / ST_TS;
	const double errs[] = {0.01, 0.1, 1.0, 30.0, 6283.0};

	for (size_t n = 0; n < ARRAY_SIZE(errs); n++) {
		for (int dir = -1; dir <= 1; dir += 2) {
			struct foc_seq s;
			struct foc_status st = at(origin0, 0.0, 0.0);
			double e = dir * errs[n];

			enter_run(&s, &c);
			(void)foc_seq_step(&s, &st);
			zassert_true(foc_seq_set_position(&s, 0, st_w(20.0)));
			st = at(origin0, -e, 0.0);
			(void)foc_seq_step(&s, &st);

			double ae = fabs(e);
			double want = fmin(fmin(k * ae, sqrt(2.0 * acc * ae)), 20.0);

			zassert_equal(s.pos_ref, 0);
			zassert_equal(s.pos, -st_pos(e));
			zassert_within(st_wd(s.w_cmd), dir * want, 1e-4 * want + 1e-4,
				       "e %f: w_cmd %f want %f", e, st_wd(s.w_cmd), want);
			zassert_true(s.cmd.i_ref.q * dir > 0, "iq %f", st_id(s.cmd.i_ref.q));
		}
	}
}

ZTEST(foc_fixed_seq, test_speed_mode_drag_and_hold)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	foc_seq_set_speed(&s, st_w(5.0));
	for (int k = 0; k < 1000; k++) {
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
	}
	zassert_within(st_posd(s.pos_ref), 4.975, 0.006, "%f", st_posd(s.pos_ref));

	foc_pos stall = s.pos_ref;

	for (int k = 0; k < 1000; k++) {
		st = at_p(s.origin + stall, 0);
		(void)foc_seq_step(&s, &st);
		zassert_true(s.pos_ref - s.pos <= c.lag, "k %d: %f", k, st_posd(s.pos_ref - s.pos));
	}
	zassert_equal(s.pos_ref - stall, c.lag);

	foc_seq_set_speed(&s, 0);
	for (int k = 0; k < 100; k++) {
		st = at_p(s.origin + stall, 0);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.w_ref, 0);

	foc_pos hold = s.pos_ref;

	st = at_p(s.origin + stall - st_pos(20.0), 0);
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.pos_ref, hold);
	zassert_equal(s.w_cmd, c.w_max, "full speed back: %f", st_wd(s.w_cmd));
}

ZTEST(foc_fixed_seq, test_position_speed_feedback)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);
	double x = 0.0;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	for (int k = 0; k < 50; k++) {
		x += 7.5 * ST_TS;
		st = at(origin0, x, -100.0);
		(void)foc_seq_step(&s, &st);
		zassert_within(st_wd(s.w_meas), 7.5, 1e-4, "k %d: %f", k, st_wd(s.w_meas));
	}
}

ZTEST(foc_fixed_seq, test_position_speed_filter)
{
	struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);
	double x = 0.0;

	c.bw_wfb = st_bw(70.0);

	const double a = 1.0 - exp(-2.0 * ST_PI * 70.0 * ST_TS);
	double y = 0.0;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_within(fx_d(s.a_wfb), a, 1e-7, "a %f vs %f", fx_d(s.a_wfb), a);
	for (int k = 0; k < 20; k++) {
		x += 7.5 * ST_TS;
		st = at(origin0, x, 0.0);
		(void)foc_seq_step(&s, &st);
		y += a * (7.5 - y);
		zassert_within(st_wd(s.w_meas), 7.5, 1e-4, "k %d", k);
		zassert_within(st_wd(s.w_fb), y, 1e-3, "k %d: %f vs %f", k, st_wd(s.w_fb), y);
	}
	foc_seq_set_speed_filter(&s, 0);
	zassert_equal(s.a_wfb, FOC_Q_ONE);
	x += 3.0 * ST_TS;
	st = at(origin0, x, 0.0);
	(void)foc_seq_step(&s, &st);
	zassert_within(st_wd(s.w_fb), 3.0, 1e-3, "%f", st_wd(s.w_fb));
	foc_seq_init(&s, &(struct foc_seq_cfg){.ts = c.ts});
	zassert_equal(s.a_wfb, FOC_Q_ONE);
}

/* Run-time gains: speed PI from J / K_t (integrator kept), position gain. */
ZTEST(foc_fixed_seq, test_set_gains)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	const double kt = 1.5 * ST_PP * 0.011;
	const double bw = 2.0 * ST_PI * 20.0;
	/* SI kp (A per mechanical rad/s), then per unit. */
	const double kp = 6e-6 * bw / kt * (ST_WB / ST_PP) / ST_IB;
	const double ki_ts = kp * bw * ST_TS / 4.0;

	enter_run(&s, &c);
	s.speed.integ = FOC_Q(0.123);
	foc_seq_set_gains(&s, st_bw(20.0), st_bw(15.0));
	zassert_within(fx_gain_d(s.speed.kp), kp, 1e-6 * kp, "kp %f vs %f", fx_gain_d(s.speed.kp),
		       kp);
	zassert_within(fx_gain_d(s.speed.ki_ts), ki_ts, 1e-6 * ki_ts);
	zassert_equal(s.speed.integ, FOC_Q(0.123));

	/* Q3.28 speed per angle unit. */
	const double kpos = fx_d(st_bw(15.0)) * 2.0 * ST_PI / FX_TURN * FX_ONE;

	zassert_within(fx_gain_d(s.k_pos), kpos, 1e-7 * kpos);

	/* Not positive: zero gains. */
	struct foc_q_gain g, h;

	foc_gains_speed(c.k_acc, c.ts, 0, &g, &h);
	zassert_true(g.m == 0 && h.m == 0);
	foc_gains_speed(FOC_Q_GAIN_ZERO, c.ts, FOC_Q_ONE, &g, &h);
	zassert_true(g.m == 0 && h.m == 0);
	foc_gains_speed(c.k_acc, c.ts, INT32_MIN, &g, &h);
	zassert_true(g.m == 0 && h.m == 0);
}

ZTEST(foc_fixed_seq, test_position_feedforward)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);
	const double kt = 1.5 * ST_PP * 0.011;
	const double acc = st_wd(c.accel) / ST_TS;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_position(&s, st_pos(-50.0), st_w(30.0)));
	st = follow_ref(&s);
	(void)foc_seq_step(&s, &st);

	double want = -6e-6 * acc / kt;

	zassert_within(st_id(s.i_ff), want, 1e-4 * fabs(want), "%f vs %f", st_id(s.i_ff), want);
	for (int k = 0; k < 200; k++) {
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.i_ff, 0, "cruising");
}

ZTEST(foc_fixed_seq, test_mode_switch_bumpless)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	foc_seq_set_speed(&s, st_w(-40.0));
	for (int k = 0; k < 3000; k++) {
		foc_q w0 = s.w_ref;
		foc_pos p0 = s.pos_ref;

		if (k == 500) {
			zassert_true(foc_seq_set_position(&s, 0, st_w(60.0)));
		}
		if (k == 1500) {
			foc_seq_set_speed(&s, st_w(10.0));
		}
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
		zassert_true(foc_q_abs(s.w_ref - w0) <= c.accel || s.pos_ref == 0, "k %d", k);
		zassert_true(llabs(s.pos_ref - p0) <= st_pos(100.0 * ST_TS) + 1, "k %d", k);
	}
	zassert_equal(s.mode, FOC_SEQ_SPEED);
	zassert_equal(s.w_ref, st_w(10.0));
}

ZTEST(foc_fixed_seq, test_current_mode)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);
	double x = 0.0;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_current(&s, st_i(0.4)));
	zassert_equal(s.mode, FOC_SEQ_CURRENT);
	for (int k = 0; k < 100; k++) {
		x += 20.0 * ST_TS;
		st = at(origin0, x, 20.0);
		zassert_equal(foc_seq_step(&s, &st)->i_ref.q, st_i(0.4), "k %d", k);
	}
	zassert_within(st_posd(s.pos_ref), x, 1e-6);
	zassert_within(st_posd(s.pos), x, 1e-6);
	zassert_within(st_wd(s.w_ref), 20.0, 1e-2);
	zassert_equal(s.speed.integ, st_i(0.4));

	(void)foc_seq_set_current(&s, st_i(-100.0));
	zassert_equal(s.iq_target, -c.i_max);
	(void)foc_seq_set_current(&s, INT32_MIN);
	zassert_equal(s.iq_target, -c.i_max);
	(void)foc_seq_set_current(&s, INT32_MAX);
	zassert_equal(s.iq_target, c.i_max);

	double w = 110.0;

	(void)foc_seq_set_current(&s, st_i(0.4));
	for (int k = 0; k < 3; k++) {
		x += w * ST_TS;
		st = at(origin0, x, w);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.cmd.i_ref.q, 0);
	(void)foc_seq_set_current(&s, st_i(-0.4));
	x += w * ST_TS;
	st = at(origin0, x, w);
	zassert_equal(foc_seq_step(&s, &st)->i_ref.q, st_i(-0.4));

	(void)foc_seq_set_current(&s, st_i(0.4));
	for (int k = 0; k < 3; k++) {
		x += 20.0 * ST_TS;
		st = at(origin0, x, 20.0);
		(void)foc_seq_step(&s, &st);
	}
	foc_seq_set_speed(&s, st_w(20.0));
	x += 20.0 * ST_TS;
	st = at(origin0, x, 20.0);

	double iq = st_id(foc_seq_step(&s, &st)->i_ref.q);

	zassert_within(iq, 0.4, 0.05, "iq %f", iq);
	zassert_equal(s.mode, FOC_SEQ_SPEED);
}

ZTEST(foc_fixed_seq, test_position_origin_waits_for_run)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);

	enter_run(&s, &c);
	st.state = FOC_STATE_POLARITY;
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.origin_set, 0U);
	zassert_equal(s.cmd.i_ref.q, 0);
	st = at(origin0, 0.3, 0.0);
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.origin_set, 1U);
	zassert_equal(s.pos, 0);
}

ZTEST(foc_fixed_seq, test_position_not_available)
{
	struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;

	c.bw_pos = 0;
	foc_seq_init(&s, &c);
	zassert_false(foc_seq_has_position(&s));
	zassert_false(foc_seq_set_position(&s, 1, FOC_Q_ONE));
	c = cfg_pos();
	c.hfi = 0U;
	foc_seq_init(&s, &c);
	zassert_false(foc_seq_set_position(&s, 1, FOC_Q_ONE));
	zassert_false(foc_seq_set_current(&s, FOC_Q_ONE));
	zassert_equal(s.mode, FOC_SEQ_SPEED);
	c = cfg_pos();
	foc_seq_init(&s, &c);
	zassert_true(foc_seq_set_position(&s, INT64_MAX, INT32_MAX));
	zassert_equal(s.pos_target, FOC_SEQ_POS_MAX);
	zassert_equal(s.w_move, c.w_max);
	zassert_true(foc_seq_set_position(&s, INT64_MIN, INT32_MIN));
	zassert_equal(s.pos_target, -FOC_SEQ_POS_MAX);
	zassert_equal(s.w_move, c.w_max);
}

/*
 * Observer: a rotor at constant speed with i_q = 0 given and a load the
 * model does not know: the speed converges, the disturbance takes the load.
 */
ZTEST(foc_fixed_seq, test_observer)
{
	struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0, 0.0);
	double x = 0.0;

	c.bw_obs = st_bw(30.0);
	enter_run(&s, &c);
	zassert_equal(s.obs_on, 1U);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_current(&s, st_i(0.3)));
	for (int k = 0; k < 1000; k++) {
		x += 12.0 * ST_TS;
		st = at(origin0, x, 12.0);
		(void)foc_seq_step(&s, &st);
	}
	zassert_within(st_wd(s.w_obs), 12.0, 1e-2, "w_obs %f", st_wd(s.w_obs));
	/* 0.3 A given, no acceleration: a load of -0.3 A. */
	zassert_within(st_id(s.d_obs), -0.3, 1e-3, "d_obs %f", st_id(s.d_obs));
	/* Off: follows the measured speed. */
	foc_seq_set_observer(&s, 0);
	zassert_equal(s.obs_on, 0U);
	x += 12.0 * ST_TS;
	st = at(origin0, x, 12.0);
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.w_obs, s.w_fb);
	/* Above a fifth of the step rate: off. */
	foc_seq_set_observer(&s, st_bw(300.0));
	zassert_equal(s.obs_on, 0U);
}

/* Derating: the limit follows the factor, clamped to [0, 1], exact at 1; RUN's i_q obeys it. */
ZTEST(foc_fixed_seq, test_derate)
{
	static const foc_q ks[] = {INT32_MIN, -1, 0, FOC_Q_ONE / 2, FOC_Q_ONE, INT32_MAX};
	const struct foc_seq_cfg cfg = cfg_v1();
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	for (size_t k = 0; k < ARRAY_SIZE(ks); k++) {
		foc_seq_derate(&s, ks[k]);
		zassert_true(s.i_max >= 0 && s.i_max <= cfg.i_max, "%d: %d", ks[k], s.i_max);
	}
	zassert_equal(s.i_max, cfg.i_max);
	foc_seq_derate(&s, 0);
	zassert_equal(s.i_max, 0);
	foc_seq_derate(&s, FOC_Q_ONE / 2);
	zassert_within(s.i_max, cfg.i_max / 2, 64);

	/* Started, then far below the target speed: i_q at the derated limit. */
	foc_seq_start(&s, st_w(60.0));
	for (int k = 0; k < 2000 && s.state != FOC_STATE_RUN; k++) {
		st = follow(foc_seq_step(&s, &st));
	}
	zassert_equal(s.state, FOC_STATE_RUN);
	foc_seq_set_speed(&s, st_w(100.0));
	for (int k = 0; k < 200; k++) {
		const struct foc_cmd *c = foc_seq_step(&s, &st);

		zassert_true(c->i_ref.q <= s.i_max && c->i_ref.q >= -s.i_max, "i_q %d", c->i_ref.q);
		st.state = c->state;
		st.omega_f = 0;
	}
}

ZTEST_SUITE(foc_fixed_seq, NULL, setup, NULL, NULL, NULL);
