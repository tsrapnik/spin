/*
 * SPDX-License-Identifier: MIT
 *
 * Sequencer on a scripted status: state sequence and timing, align ramp
 * and turn, I/f ramp and PLL release, handover preload, target clamping,
 * fault latching and stop.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>

static const struct foc_seq_cfg cfg = {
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

ZTEST(foc_seq, test_sequence_and_timing)
{
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	for (int k = 0; k < 10; k++) {
		zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	}
	foc_seq_start(&s, 60.0f);
	zassert_equal(until_change(&s, &st, 1), 1);
	zassert_equal(s.state, FOC_STATE_ALIGN);
	zassert_equal(s.cmd.pll_hold, 1U);
	/* 100 ms align (one step was the transition), 100 ms I/f to 30 rad/s. */
	int n = until_change(&s, &st, 200);

	zassert_true(n >= 99 && n <= 101, "align %d", n);
	zassert_equal(s.state, FOC_STATE_IF);
	n = until_change(&s, &st, 200);
	zassert_true(n >= 99 && n <= 101, "I/f %d", n);
	zassert_equal(s.state, FOC_STATE_RUN);
	zassert_equal(s.cmd.state, FOC_STATE_RUN);
	zassert_equal(s.w_ref, 30.0f);
}

/* Align: d ramps over the first half, the vector turns +90 degrees in the third quarter. */
ZTEST(foc_seq, test_align_profile)
{
	const float dirs[] = {1.0f, -1.0f};

	for (size_t i = 0; i < ARRAY_SIZE(dirs); i++) {
		struct foc_seq s;
		struct foc_status st = {0};
		float turn = 0.0f, id_max = 0.0f;

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, dirs[i] * 50.0f);
		(void)foc_seq_step(&s, &st);
		while (s.state == FOC_STATE_ALIGN) {
			const struct foc_cmd *c = foc_seq_step(&s, &st);

			if (s.state != FOC_STATE_ALIGN) {
				break;
			}
			zassert_true(c->i_ref.d >= id_max, "d current falls");
			id_max = c->i_ref.d;
			zassert_true(s.t > 0.05f || c->w_forced == 0.0f);
			turn += c->w_forced * cfg.ts;
			zassert_equal(c->i_ref.q, 0.0f);
		}
		zassert_equal(id_max, cfg.i_start);
		zassert_within(turn, dirs[i] * 0.5f * FOC_PI_F, 0.07f, "turn %f", (double)turn);
	}
}

/* I/f: forced speed ramps in the start direction, PLL released at half the handover. */
ZTEST(foc_seq, test_if_ramp_and_release)
{
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, -50.0f);
	while (s.state != FOC_STATE_IF) {
		st = follow(foc_seq_step(&s, &st));
	}
	float w_prev = 0.0f;

	while (s.state == FOC_STATE_IF) {
		const struct foc_cmd *c = foc_seq_step(&s, &st);

		if (s.state != FOC_STATE_IF) {
			break;
		}
		zassert_equal(c->i_ref.d, cfg.i_start);
		zassert_within(c->w_forced, w_prev - 300.0f * cfg.ts * 11.0f, 1e-2f);
		w_prev = c->w_forced;
		zassert_equal(c->pll_hold, (s.w_forced > -15.0f) ? 1U : 0U, "w %f",
			      (double)s.w_forced);
	}
}

/* Handover: speed PI preloaded with i_start sin(delta). */
ZTEST(foc_seq, test_handover_preload)
{
	const float deltas[] = {0.0f, 0.3f, -0.4f};

	for (size_t i = 0; i < ARRAY_SIZE(deltas); i++) {
		struct foc_seq s;
		struct foc_status st = {0};

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, 50.0f);
		while (s.state != FOC_STATE_RUN) {
			st = follow(foc_seq_step(&s, &st));
			st.delta = deltas[i];
		}
		zassert_within(s.speed.integ, sinf(deltas[i]), 1e-5f);
		zassert_within(s.cmd.i_ref.q, sinf(deltas[i]), 1e-5f);
		zassert_equal(s.cmd.i_ref.d, 0.0f);
	}
}

/* RUN: reference ramps at accel; target clamped to [w_handover, w_max] in the start direction. */
ZTEST(foc_seq, test_run_ramp_and_clamp)
{
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, 60.0f);
	while (s.state != FOC_STATE_RUN) {
		st = follow(foc_seq_step(&s, &st));
	}
	st.omega = 30.0f * 11.0f;
	(void)foc_seq_step(&s, &st);
	zassert_within(s.w_ref, 30.5f, 1e-4f);
	for (int k = 0; k < 100; k++) {
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.w_ref, 60.0f);
	/* Speed below the reference: positive q current. */
	zassert_true(s.cmd.i_ref.q > 0.0f && s.cmd.i_ref.q <= cfg.i_max);

	const struct {
		float w, t;
	} cases[] = {{1000.0f, 100.0f}, {-50.0f, 30.0f},    {5.0f, 30.0f},
		     {NAN, 30.0f},      {INFINITY, 100.0f}, {45.0f, 45.0f}};

	for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
		foc_seq_set_speed(&s, cases[k].w);
		zassert_equal(s.target, cases[k].t, "w %f", (double)cases[k].w);
	}
	/* Start in reverse: the target is negative. */
	foc_seq_stop(&s);
	(void)foc_seq_step(&s, &st);
	foc_seq_start(&s, -10.0f);
	zassert_equal(s.target, -30.0f);
	zassert_equal(s.dir, -1.0f);
}

/* Start is ignored unless stopped; stop works from every state. */
ZTEST(foc_seq, test_start_stop)
{
	const enum foc_state at[] = {FOC_STATE_ALIGN, FOC_STATE_IF, FOC_STATE_RUN};

	for (size_t i = 0; i < ARRAY_SIZE(at); i++) {
		struct foc_seq s;
		struct foc_status st = {0};

		foc_seq_init(&s, &cfg);
		foc_seq_start(&s, 50.0f);
		while (s.state != at[i]) {
			st = follow(foc_seq_step(&s, &st));
		}
		foc_seq_start(&s, -80.0f);
		zassert_equal(s.dir, 1.0f);
		zassert_equal(s.target, 50.0f);
		foc_seq_stop(&s);
		st = follow(foc_seq_step(&s, &st));
		zassert_equal(st.state, FOC_STATE_STOP);
		zassert_equal(s.state, FOC_STATE_STOP);
		/* A restart from STOP works at once. */
		foc_seq_start(&s, 50.0f);
		zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_ALIGN);
	}
}

/* A FAULT status latches with its bits; only stop leaves it. */
ZTEST(foc_seq, test_fault_latches)
{
	struct foc_seq s;
	struct foc_status st = {0};

	foc_seq_init(&s, &cfg);
	foc_seq_start(&s, 50.0f);
	while (s.state != FOC_STATE_IF) {
		st = follow(foc_seq_step(&s, &st));
	}
	st = (struct foc_status){.state = FOC_STATE_FAULT, .faults = FOC_FAULT_UV};
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_FAULT);
	zassert_equal(s.faults, FOC_FAULT_UV);
	/* Later bits do not overwrite the cause; the status clearing does not leave FAULT. */
	st.faults = FOC_FAULT_UV | FOC_FAULT_OC;
	(void)foc_seq_step(&s, &st);
	st = (struct foc_status){.state = FOC_STATE_STOP};
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_FAULT);
	zassert_equal(s.faults, FOC_FAULT_UV);
	foc_seq_start(&s, 50.0f);
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_FAULT);

	foc_seq_stop(&s);
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	/* A stale FAULT status while stopped does not latch again. */
	st.state = FOC_STATE_FAULT;
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	/* Start waits until the controller is off as well. */
	foc_seq_start(&s, 50.0f);
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_STOP);
	zassert_equal(s.state, FOC_STATE_STOP);
	st.state = FOC_STATE_STOP;
	zassert_equal(foc_seq_step(&s, &st)->state, FOC_STATE_ALIGN);
	zassert_equal(s.faults, 0U);
}

/* Position loop: zero-speed start settings plus 10 Hz position bandwidth, 0.5 rad lag. */
static struct foc_seq_cfg cfg_pos(void)
{
	struct foc_seq_cfg c = cfg;

	c.hfi = 1U;
	c.t_lock = 0.05f;
	c.i_pol = 0.5f;
	c.t_pol_ramp = 0.003f;
	c.t_pol_meas = 0.005f;
	c.bw_pos_hz = 10.0f;
	c.lag = 0.5f;
	return c;
}

/* Straight into RUN (the start states are tested above), origin at electrical turn t0. */
static void enter_run(struct foc_seq *s, const struct foc_seq_cfg *c)
{
	foc_seq_init(s, c);
	foc_seq_start(s, 0.0f);
	s->state = FOC_STATE_RUN;
	s->cmd = (struct foc_cmd){.state = FOC_STATE_RUN};
}

/* Status of a rotor at mechanical position x relative to an origin turn count t0. */
static struct foc_status at(struct foc_pos origin, float x, float w)
{
	struct foc_pos p = foc_pos_add(origin, x * 11.0f);

	return (struct foc_status){
		.state = FOC_STATE_RUN, .turns = p.turns, .theta = p.theta, .omega_f = 11.0f * w};
}

/* A rotor that follows the reference exactly. */
static struct foc_status follow_ref(const struct foc_seq *s)
{
	return at(s->origin, s->pos_ref, s->w_ref);
}

static const struct foc_pos origin0 = {.turns = 0xfffffff0U, .theta = 3.0f};

/*
 * Moves from rest: the reference lands on the target, keeps the speed and
 * acceleration limits, never passes the target, takes the trapezoid's time.
 */
ZTEST(foc_seq, test_position_move_profile)
{
	const struct foc_seq_cfg c = cfg_pos();
	const float targets[] = {62.83f, -62.83f, 0.01f, -1.0f, 3.0f};
	const float v_move = 30.0f;

	for (size_t n = 0; n < ARRAY_SIZE(targets); n++) {
		struct foc_seq s;
		struct foc_status st = at(origin0, 0.0f, 0.0f);
		float x = targets[n];
		int k_end = -1;

		enter_run(&s, &c);
		(void)foc_seq_step(&s, &st);
		zassert_equal(s.origin_set, 1U);
		zassert_true(foc_seq_set_position(&s, x, v_move));
		for (int k = 0; k < 4000; k++) {
			float w0 = s.w_ref;
			float p0 = s.pos_ref;

			st = follow_ref(&s);
			(void)foc_seq_step(&s, &st);
			zassert_true(fabsf(s.w_ref) <= v_move * 1.0001f, "n %zu: w %f", n,
				     (double)s.w_ref);
			/* The last step may slow down more to land exactly. */
			zassert_true(fabsf(s.w_ref - w0) <= c.accel * c.ts * 1.001f ||
					     fabsf(s.pos_ref - x) < 1e-4f,
				     "n %zu k %d: dw %f", n, k, (double)(s.w_ref - w0));
			/* Monotonic towards the target, never past it. */
			zassert_true((s.pos_ref - p0) * x >= -1e-5f &&
					     fabsf(s.pos_ref) <= fabsf(x) + 1e-4f,
				     "n %zu k %d: %f", n, k, (double)s.pos_ref);
			if (k_end < 0 && s.w_ref == 0.0f && fabsf(s.pos_ref - x) < 1e-4f) {
				k_end = k + 1;
			}
		}
		zassert_within(s.pos_ref, x, 1e-4f * (1.0f + fabsf(x)), "n %zu: %f", n,
			       (double)s.pos_ref);
		zassert_equal(s.w_ref, 0.0f, "n %zu: w %e d %e", n, (double)s.w_ref,
			      (double)(s.pos_ref - x));

		/* Trapezoid (or triangle) time, within two steps plus rounding. */
		float a = c.accel, d = fabsf(x);
		float t = (d > v_move * v_move / a) ? d / v_move + v_move / a : 2.0f * sqrtf(d / a);

		zassert_true(fabsf((float)k_end * c.ts - t) < 0.003f + 0.01f * t,
			     "n %zu: %d steps, expected %f s", n, k_end, (double)t);
	}
}

/* A new target mid-move, behind the reference: slows at the limit, reverses, lands. */
ZTEST(foc_seq, test_position_retarget)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_position(&s, 100.0f, 50.0f));
	for (int k = 0; k < 300; k++) {
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
	}
	zassert_within(s.w_ref, 50.0f, 1e-3f);
	zassert_true(foc_seq_set_position(&s, -1.0f, 0.0f), "w 0: w_max");
	zassert_equal(s.w_move, c.w_max);
	for (int k = 0; k < 3000; k++) {
		float w0 = s.w_ref;

		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
		zassert_true(fabsf(s.w_ref - w0) <= c.accel * c.ts * 1.001f ||
				     fabsf(s.pos_ref + 1.0f) < 1e-4f,
			     "k %d", k);
	}
	zassert_within(s.pos_ref, -1.0f, 1e-4f);
	zassert_equal(s.w_ref, 0.0f);
}

/*
 * Holding: the speed setpoint from a position error is K e near the
 * target, the braking curve further out, the move's speed limit far away;
 * any distance, also many turns, both ways.
 */
ZTEST(foc_seq, test_position_error_law)
{
	const struct foc_seq_cfg c = cfg_pos();
	const float k = FOC_2PI_F * c.bw_pos_hz;
	const float errs[] = {0.01f, 0.1f, 1.0f, 30.0f, 6283.0f};

	for (size_t n = 0; n < ARRAY_SIZE(errs); n++) {
		for (int dir = -1; dir <= 1; dir += 2) {
			struct foc_seq s;
			struct foc_status st = at(origin0, 0.0f, 0.0f);
			float e = (float)dir * errs[n];

			enter_run(&s, &c);
			(void)foc_seq_step(&s, &st);
			zassert_true(foc_seq_set_position(&s, 0.0f, 20.0f));
			/* The rotor pushed away by e: the reference stays at 0. */
			st = at(origin0, -e, 0.0f);
			(void)foc_seq_step(&s, &st);

			float ae = fabsf(e);
			float want = fminf(fminf(k * ae, sqrtf(2.0f * c.accel * ae)), 20.0f);

			zassert_within(s.pos_ref, 0.0f, 1e-6f);
			zassert_within(s.pos, -e, 1e-4f * ae, "pos %f", (double)s.pos);
			zassert_within(s.w_cmd, (float)dir * want, 1e-3f * want + 1e-4f,
				       "e %f: w_cmd %f want %f", (double)e, (double)s.w_cmd,
				       (double)want);
			/* The PI drives towards the reference. */
			zassert_true(s.cmd.i_ref.q * (float)dir > 0.0f, "iq %f",
				     (double)s.cmd.i_ref.q);
		}
	}
}

/*
 * Speed mode: the reference integrates the ramped speed. A stalled rotor
 * drags it (error at most lag) while the target is not 0; holding 0, the
 * error is not limited.
 */
ZTEST(foc_seq, test_speed_mode_drag_and_hold)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	foc_seq_set_speed(&s, 5.0f);
	for (int k = 0; k < 1000; k++) {
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
	}
	/* 10 ms ramp to 5 rad/s, then 0.99 s at 5: 4.975 rad. */
	zassert_within(s.pos_ref, 4.975f, 0.006f, "%f", (double)s.pos_ref);

	/* Stall: the rotor stays at 5 rad. */
	float stall = s.pos_ref;

	for (int k = 0; k < 1000; k++) {
		st = at(s.origin, stall, 0.0f);
		(void)foc_seq_step(&s, &st);
		zassert_true(s.pos_ref - s.pos <= c.lag + 1e-4f, "k %d: %f", k,
			     (double)(s.pos_ref - s.pos));
	}
	zassert_within(s.pos_ref - stall, c.lag, 1e-4f);

	/* Target 0: the reference ramps to rest and holds; pushing the rotor back is not dragged.
	 */
	foc_seq_set_speed(&s, 0.0f);
	for (int k = 0; k < 100; k++) {
		st = at(s.origin, stall, 0.0f);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.w_ref, 0.0f);

	float hold = s.pos_ref;

	st = at(s.origin, stall - 20.0f, 0.0f);
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.pos_ref, hold);
	zassert_within(s.w_cmd, c.w_max, 1e-3f, "full speed back: %f", (double)s.w_cmd);
}

/*
 * Speed feedback of the position loop: the angle difference over one step
 * (an exact mean of the PLL speed), not omega_f; across the turn-count wrap.
 */
ZTEST(foc_seq, test_position_speed_feedback)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);
	float x = 0.0f;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	for (int k = 0; k < 50; k++) {
		x += 7.5f * c.ts;
		/* omega_f says something else: it must not be used. */
		st = at(origin0, x, -100.0f);
		(void)foc_seq_step(&s, &st);
		zassert_within(s.w_meas, 7.5f, 1e-3f, "k %d: %f", k, (double)s.w_meas);
	}
}

/*
 * Speed-feedback low-pass: first order at bw_wfb_hz on the angle
 * difference (w_meas stays the raw mean); changing or turning it off at
 * run time keeps the state.
 */
ZTEST(foc_seq, test_position_speed_filter)
{
	struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);
	float x = 0.0f;

	c.bw_wfb_hz = 70.0f;

	const float a = 1.0f - expf(-FOC_2PI_F * c.bw_wfb_hz * c.ts);
	float y = 0.0f;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_within(s.a_wfb, a, 1e-6f);
	for (int k = 0; k < 20; k++) {
		x += 7.5f * c.ts;
		st = at(origin0, x, 0.0f);
		(void)foc_seq_step(&s, &st);
		y += a * (7.5f - y);
		zassert_within(s.w_meas, 7.5f, 1e-3f, "k %d", k);
		zassert_within(s.w_fb, y, 1e-3f, "k %d: %f vs %f", k, (double)s.w_fb, (double)y);
	}
	/* Off: the feedback is the raw difference again from the next step. */
	foc_seq_set_speed_filter(&s, 0.0f);
	zassert_equal(s.a_wfb, 1.0f);
	x += 3.0f * c.ts;
	st = at(origin0, x, 0.0f);
	(void)foc_seq_step(&s, &st);
	zassert_within(s.w_fb, 3.0f, 1e-3f, "%f", (double)s.w_fb);
	/* No filter by default. */
	foc_seq_init(&s, &(struct foc_seq_cfg){.ts = c.ts});
	zassert_equal(s.a_wfb, 1.0f);
}

/* Run-time gains: speed PI from J / K_t (integrator kept), position gain. */
ZTEST(foc_seq, test_set_gains)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	float kt = foc_torque_constant(c.psi, c.pole_pairs);
	struct foc_pi_gains g = foc_gains_speed(c.j, kt, 20.0f);

	enter_run(&s, &c);
	s.speed.integ = 0.123f;
	foc_seq_set_gains(&s, 20.0f, 15.0f);
	zassert_within(s.speed.kp, g.kp, 1e-6f * g.kp);
	zassert_within(s.speed.ki_ts, g.ki * c.ts, 1e-6f * g.ki * c.ts);
	zassert_equal(s.speed.integ, 0.123f);
	zassert_within(s.k_pos, FOC_2PI_F * 15.0f, 1e-4f);
}

/* Acceleration feedforward J a / K_t while the profile accelerates. */
ZTEST(foc_seq, test_position_feedforward)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);
	float kt = foc_torque_constant(c.psi, c.pole_pairs);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_position(&s, -50.0f, 30.0f));
	st = follow_ref(&s);
	(void)foc_seq_step(&s, &st);
	zassert_within(s.i_ff, -c.j * c.accel / kt, 1e-6f, "%f", (double)s.i_ff);
	for (int k = 0; k < 200; k++) {
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.i_ff, 0.0f, "cruising");
}

/* Speed -> position -> speed without a jump in the reference speed or position. */
ZTEST(foc_seq, test_mode_switch_bumpless)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	foc_seq_set_speed(&s, -40.0f);
	for (int k = 0; k < 3000; k++) {
		float w0 = s.w_ref, p0 = s.pos_ref;

		if (k == 500) {
			/* Ahead of the motion: reverse. */
			zassert_true(foc_seq_set_position(&s, 0.0f, 60.0f));
		}
		if (k == 1500) {
			foc_seq_set_speed(&s, 10.0f);
		}
		st = follow_ref(&s);
		(void)foc_seq_step(&s, &st);
		/* The landing step may slow by a little more than the limit. */
		zassert_true(fabsf(s.w_ref - w0) <= c.accel * c.ts * 1.001f + 1e-4f ||
				     (s.w_ref == 0.0f && fabsf(s.pos_ref) < 1e-3f) ||
				     fabsf(s.pos_ref) < 1e-4f,
			     "k %d: w %f -> %f, pos %f", k, (double)w0, (double)s.w_ref,
			     (double)s.pos_ref);
		zassert_true(fabsf(s.pos_ref - p0) <= c.w_max * c.ts * 1.001f, "k %d", k);
	}
	zassert_equal(s.mode, FOC_SEQ_SPEED);
	zassert_within(s.w_ref, 10.0f, 1e-4f);
}

/*
 * Current mode: i_q as set (clamped), the loops track the rotor, none in the
 * direction of motion beyond w_max, and back to speed mode without a jump.
 */
ZTEST(foc_seq, test_current_mode)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);
	float x = 0.0f;

	enter_run(&s, &c);
	(void)foc_seq_step(&s, &st);
	zassert_true(foc_seq_set_current(&s, 0.4f));
	zassert_equal(s.mode, FOC_SEQ_CURRENT);
	/* A rotor at 20 rad/s, far from the old reference: no position or speed loop. */
	for (int k = 0; k < 100; k++) {
		x += 20.0f * c.ts;
		st = at(origin0, x, 20.0f);
		zassert_equal(foc_seq_step(&s, &st)->i_ref.q, 0.4f, "k %d", k);
	}
	zassert_within(s.pos_ref, x, 1e-4f);
	zassert_within(s.pos, x, 1e-4f);
	zassert_within(s.w_ref, 20.0f, 1e-2f);
	zassert_equal(s.speed.integ, 0.4f);

	(void)foc_seq_set_current(&s, -100.0f);
	zassert_equal(s.iq_target, -c.i_max);
	(void)foc_seq_set_current(&s, NAN);
	zassert_equal(s.iq_target, 0.0f);

	/* Beyond w_max: drive in the direction of motion cut, braking kept. */
	float w = c.w_max * 1.1f;

	(void)foc_seq_set_current(&s, 0.4f);
	for (int k = 0; k < 3; k++) {
		x += w * c.ts;
		st = at(origin0, x, w);
		(void)foc_seq_step(&s, &st);
	}
	zassert_equal(s.cmd.i_ref.q, 0.0f);
	(void)foc_seq_set_current(&s, -0.4f);
	x += w * c.ts;
	st = at(origin0, x, w);
	zassert_equal(foc_seq_step(&s, &st)->i_ref.q, -0.4f);

	/* Back to speed mode at the rotor's speed: i_q continues from the integrator. */
	(void)foc_seq_set_current(&s, 0.4f);
	for (int k = 0; k < 3; k++) {
		x += 20.0f * c.ts;
		st = at(origin0, x, 20.0f);
		(void)foc_seq_step(&s, &st);
	}
	foc_seq_set_speed(&s, 20.0f);
	x += 20.0f * c.ts;
	st = at(origin0, x, 20.0f);
	float iq = foc_seq_step(&s, &st)->i_ref.q;

	zassert_within(iq, 0.4f, 0.05f, "iq %f w_ref %f w_meas %f w_cmd %f i_ff %f", (double)iq,
		       (double)s.w_ref, (double)s.w_meas, (double)s.w_cmd, (double)s.i_ff);
	zassert_equal(s.mode, FOC_SEQ_SPEED);
}

/* Origin only once the controller reports RUN (after a flip at RUN entry). */
ZTEST(foc_seq, test_position_origin_waits_for_run)
{
	const struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;
	struct foc_status st = at(origin0, 0.0f, 0.0f);

	enter_run(&s, &c);
	st.state = FOC_STATE_POLARITY;
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.origin_set, 0U);
	zassert_equal(s.cmd.i_ref.q, 0.0f);
	st = at(origin0, 0.3f, 0.0f);
	(void)foc_seq_step(&s, &st);
	zassert_equal(s.origin_set, 1U);
	zassert_equal(s.pos, 0.0f);
}

/* Without the position loop (v1 start, or bw_pos_hz 0) position mode is refused. */
ZTEST(foc_seq, test_position_not_available)
{
	struct foc_seq_cfg c = cfg_pos();
	struct foc_seq s;

	c.bw_pos_hz = 0.0f;
	foc_seq_init(&s, &c);
	zassert_false(foc_seq_has_position(&s));
	zassert_false(foc_seq_set_position(&s, 1.0f, 1.0f));
	c = cfg_pos();
	c.hfi = 0U;
	foc_seq_init(&s, &c);
	zassert_false(foc_seq_set_position(&s, 1.0f, 1.0f));
	zassert_false(foc_seq_set_current(&s, 1.0f));
	zassert_equal(s.mode, FOC_SEQ_SPEED);
	c = cfg_pos();
	foc_seq_init(&s, &c);
	zassert_false(foc_seq_set_position(&s, NAN, 1.0f));
	zassert_true(foc_seq_set_position(&s, INFINITY, 1e9f));
	zassert_equal(s.pos_target, FOC_SEQ_POS_MAX);
	zassert_equal(s.w_move, c.w_max);
}

ZTEST_SUITE(foc_seq, NULL, NULL, NULL, NULL, NULL);
