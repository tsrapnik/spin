/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed-point per-cycle controller: the rules of tests/lib/foc/src/test_cycle.c
 * (states, faults, forced angle, handover, turns, flip) in per unit, and
 * closed loops on a salient plant (fx_plant.h): EMF tracking in RUN and HF
 * lock at standstill.
 */

#include <stdlib.h>
#include <zephyr/ztest.h>

#include "fx_plant.h"

#define TS   50e-6
#define VBUS 24.0f

static struct foc_cycle_cfg cfg;
static const struct foc_abc i0 = {0};
static const struct foc_duty_q16 zero_duty = {32768U, 32768U, 32768U};

static void make_cfg(struct foc_cycle_cfg *c)
{
	*c = (struct foc_cycle_cfg){
		.ts = ft_t(TS),
		.rs = ft_r(3.6),
		.ls = ft_l(1.5e-3),
		.max_duty = ft_max_duty(0.95f),
		.t_adv = ft_t(1.5 * TS),
		.delay = 0U,
		.bw_current = ft_bw(500.0),
		.bw_obs = ft_bw(2000.0),
		.bw_pll = ft_bw(150.0),
		.bw_omega = ft_bw(300.0),
		.omega_avg_angle = FOC_ANG_TURNS(1.0 / 6.0),
		.omega_avg_n_max = 128U,
		.w_max = ft_w(3000.0f),
		.e_min = ft_v(0.1f),
		.i_trip = ft_i(3.0f),
		.vbus_min = ft_v(10.0f),
		.vbus_max = ft_v(30.0f),
	};
}

static void hfi_cfg(struct foc_cycle_cfg *c)
{
	c->hfi_vh = ft_v(1.5f);
	c->hfi_ks = ft_pu(0.2f);
	c->hfi_w_lo = ft_w(100.0f);
	c->hfi_w_hi = ft_w(200.0f);
	c->hfi_w_off = ft_w(300.0f);
	c->hfi_fade_cycles = 200U;
}

static void *setup(void)
{
	make_cfg(&cfg);
	return NULL;
}

static bool is_zero(struct foc_duty_q16 d)
{
	return d.a == 32768U && d.b == 32768U && d.c == 32768U;
}

static struct foc_duty_q16 step(struct foc_cycle *c, enum foc_state s, struct foc_abc i, float vbus,
				struct foc_status *st)
{
	struct foc_cmd cmd = {.state = s, .i_ref = {.d = ft_i(1.0f)}, .pll_hold = 1U};

	return foc_cycle_step(c, &cmd, i, ft_v(vbus), st);
}

static double wrap(double x)
{
	return x - 2.0 * 3.14159265358979323846 * round(x / (2.0 * 3.14159265358979323846));
}

/* Unwrapped PLL angle of a status, rad. */
static double unwrapped(const struct foc_status *st)
{
	return (double)foc_pos_make(st->turns, st->theta) * (2.0 * 3.14159265358979323846) /
	       4294967296.0;
}

ZTEST(foc_fixed_cycle, test_stop_is_zero_voltage)
{
	struct foc_cycle c;
	struct foc_status st;

	foc_cycle_init(&c, &cfg);
	zassert_equal(c.state, FOC_STATE_STOP);
	zassert_true(is_zero(step(&c, FOC_STATE_STOP, i0, VBUS, &st)));
	zassert_equal(st.state, FOC_STATE_STOP);
	zassert_equal(st.seq, 1U);
	zassert_true(is_zero(step(&c, FOC_STATE_FAULT, i0, VBUS, &st)));
	zassert_equal(st.faults, 0U);
	zassert_true(is_zero(step(&c, (enum foc_state)77, i0, VBUS, &st)));
	zassert_equal(st.state, FOC_STATE_STOP);
}

ZTEST(foc_fixed_cycle, test_align_drives_d)
{
	struct foc_cycle c;
	struct foc_status st;
	struct foc_duty_q16 d;

	foc_cycle_init(&c, &cfg);
	d = step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	zassert_equal(st.state, FOC_STATE_ALIGN);
	zassert_false(is_zero(d));

	struct foc_ab v = foc_duty_to_ab(d, ft_v(VBUS));

	zassert_true(v.alpha > 0);
	zassert_within(ft_si_v(v.beta), 0.0f, 1e-3f);
	zassert_true(st.v.d > 0 && st.v.q == 0);
}

ZTEST(foc_fixed_cycle, test_fault_checks)
{
	const enum foc_state states[] = {FOC_STATE_ALIGN, FOC_STATE_IF, FOC_STATE_RUN};
	const struct {
		struct foc_abc i;
		float vbus;
		unsigned int f;
	} cases[] = {
		{{ft_i(3.01f), 0, ft_i(-3.01f)}, VBUS, FOC_FAULT_OC},
		{{0, ft_i(-3.01f), 0}, VBUS, FOC_FAULT_OC},
		{{0, 0, INT32_MIN}, VBUS, FOC_FAULT_OC},
		{{INT32_MAX, 0, 0}, VBUS, FOC_FAULT_OC},
		{i0, 30.01f, FOC_FAULT_OV},
		{i0, 9.99f, FOC_FAULT_UV},
		{i0, -1.0f, FOC_FAULT_UV},
		{{INT32_MIN, INT32_MIN, INT32_MIN}, 200.0f, FOC_FAULT_OC | FOC_FAULT_OV},
	};

	for (size_t s = 0; s < ARRAY_SIZE(states); s++) {
		for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
			struct foc_cycle c;
			struct foc_status st;

			foc_cycle_init(&c, &cfg);
			(void)step(&c, states[s], i0, VBUS, &st);
			zassert_equal(st.state, states[s]);
			zassert_true(is_zero(step(&c, states[s], cases[k].i, cases[k].vbus, &st)));
			zassert_equal(st.state, FOC_STATE_FAULT, "state %d case %zu", states[s], k);
			zassert_equal(st.faults, cases[k].f, "case %zu: %x", k, st.faults);
		}
	}
	/* At the limits: no trip. */
	struct foc_cycle c;
	struct foc_status st;

	foc_cycle_init(&c, &cfg);
	(void)step(&c, FOC_STATE_ALIGN, (struct foc_abc){cfg.i_trip, -cfg.i_trip, 0}, 30.0f, &st);
	(void)step(&c, FOC_STATE_ALIGN, i0, 10.0f, &st);
	zassert_equal(st.state, FOC_STATE_ALIGN);
}

ZTEST(foc_fixed_cycle, test_fault_latches)
{
	struct foc_cycle c;
	struct foc_status st;

	foc_cycle_init(&c, &cfg);
	(void)step(&c, FOC_STATE_RUN, i0, VBUS, &st);
	(void)step(&c, FOC_STATE_RUN, i0, 40.0f, &st);
	zassert_equal(st.state, FOC_STATE_FAULT);
	(void)step(&c, FOC_STATE_RUN, i0, VBUS, &st);
	(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	(void)step(&c, FOC_STATE_FAULT, i0, VBUS, &st);
	zassert_equal(st.state, FOC_STATE_FAULT);
	zassert_equal(st.faults, FOC_FAULT_OV);
	zassert_true(is_zero(step(&c, FOC_STATE_STOP, i0, VBUS, &st)));
	zassert_equal(st.state, FOC_STATE_STOP);
	zassert_equal(st.faults, 0U);
	(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	zassert_equal(st.state, FOC_STATE_ALIGN);
}

ZTEST(foc_fixed_cycle, test_external_trip)
{
	struct foc_cycle c;
	struct foc_status st;

	foc_cycle_init(&c, &cfg);
	foc_cycle_trip(&c, FOC_FAULT_EXT);
	(void)step(&c, FOC_STATE_STOP, i0, VBUS, &st);
	(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	zassert_equal(st.state, FOC_STATE_ALIGN);
	foc_cycle_trip(&c, FOC_FAULT_EXT);
	(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	zassert_equal(st.state, FOC_STATE_FAULT);
	zassert_equal(st.faults, FOC_FAULT_EXT);
}

/* HF states without HF injection configured trip with CFG. */
ZTEST(foc_fixed_cycle, test_hf_state_needs_hfi)
{
	struct foc_cycle c;
	struct foc_status st;

	foc_cycle_init(&c, &cfg);
	(void)step(&c, FOC_STATE_HF_LOCK, i0, VBUS, &st);
	zassert_equal(st.state, FOC_STATE_FAULT);
	zassert_equal(st.faults, FOC_FAULT_CFG);
}

ZTEST(foc_fixed_cycle, test_reference_clamped)
{
	struct foc_cycle_cfg b = cfg;
	struct foc_cycle c;
	struct foc_status st;
	struct foc_cmd cmd = {.state = FOC_STATE_ALIGN, .i_ref = {.d = INT32_MAX, .q = INT32_MIN}};

	b.i_trip = ft_i(1.0f);
	foc_cycle_init(&c, &b);
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	/* First PI step: (Kp + Ki ts) err with err clamped to 1 A; q: -(...) at the limit left. */
	foc_q want =
		foc_q_add(foc_q_gmul(c.cur.d.kp, b.i_trip), foc_q_gmul(c.cur.d.ki_ts, b.i_trip));

	zassert_true(abs(st.v.d - want) <= 2, "%d %d", st.v.d, want);
	zassert_true(st.v.q < 0);
}

ZTEST(foc_fixed_cycle, test_forced_angle_and_hold)
{
	struct foc_cycle c;
	struct foc_status st;
	struct foc_cmd cmd = {.state = FOC_STATE_IF, .w_forced = ft_w(1000.0f), .pll_hold = 1U};

	foc_cycle_init(&c, &cfg);
	for (int k = 0; k < 20; k++) {
		(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	}
	zassert_within((double)ft_si_ang(c.theta_f), 20.0 * 1000.0 * TS, 1e-6);
	zassert_equal(st.theta, c.theta_f);
	zassert_equal(st.omega, ft_w(1000.0f));
	zassert_equal(st.delta, 0);

	cmd.pll_hold = 0U;
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	zassert_within((double)ft_si_ang(c.theta_f), 21.0 * 1000.0 * TS, 1e-6);

	cmd.w_forced = INT32_MAX;
	cmd.pll_hold = 1U;
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	zassert_equal(st.omega, cfg.w_max);

	(void)step(&c, FOC_STATE_STOP, i0, VBUS, &st);
	(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	zassert_equal(c.theta_f, 0U);
}

ZTEST(foc_fixed_cycle, test_handover_keeps_voltage)
{
	struct foc_cycle c;
	struct foc_status st;
	struct foc_cmd cmd = {.state = FOC_STATE_IF, .i_ref = {.d = ft_i(1.0f)}, .pll_hold = 1U};

	foc_cycle_init(&c, &cfg);
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	foc_pi_reset(&c.cur.d, ft_v(2.0f));
	foc_pi_reset(&c.cur.q, ft_v(0.5f));
	c.theta_f = ft_ang(0.3f);
	foc_pll_reset(&c.pll, ft_ang(-0.6f), 0);

	struct foc_ab before = foc_inv_park((struct foc_dq){.d = c.cur.d.integ, .q = c.cur.q.integ},
					    foc_q_sincos(c.theta_f));

	cmd.state = FOC_STATE_RUN;
	cmd.i_ref = (struct foc_dq){0};
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	zassert_equal(st.state, FOC_STATE_RUN);

	struct foc_ab after = foc_inv_park((struct foc_dq){.d = c.cur.d.integ, .q = c.cur.q.integ},
					   foc_q_sincos(ft_ang(-0.6f)));

	zassert_within(ft_si_v(after.alpha), ft_si_v(before.alpha), 1e-4f);
	zassert_within(ft_si_v(after.beta), ft_si_v(before.beta), 1e-4f);
	zassert_equal(st.delta, 0);
}

ZTEST(foc_fixed_cycle, test_bad_limits_trip)
{
	const struct {
		foc_q i_trip, vmin, vmax;
		unsigned int f;
	} cases[] = {
		{INT32_MIN, ft_v(10.0f), ft_v(30.0f), FOC_FAULT_OC},
		{ft_i(-1.0f), ft_v(10.0f), ft_v(30.0f), FOC_FAULT_OC},
		{0, ft_v(10.0f), ft_v(30.0f), FOC_FAULT_OC},
		{ft_i(3.0f), ft_v(-1.0f), ft_v(30.0f), FOC_FAULT_UV},
		{ft_i(3.0f), INT32_MIN, ft_v(30.0f), FOC_FAULT_UV},
		{ft_i(3.0f), ft_v(10.0f), 0, FOC_FAULT_OV},
		{ft_i(3.0f), ft_v(10.0f), INT32_MIN, FOC_FAULT_OV},
	};

	for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
		struct foc_cycle_cfg b = cfg;
		struct foc_cycle c;
		struct foc_status st;

		b.i_trip = cases[k].i_trip;
		b.vbus_min = cases[k].vmin;
		b.vbus_max = cases[k].vmax;
		foc_cycle_init(&c, &b);
		(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
		zassert_equal(st.state, FOC_STATE_FAULT, "case %zu", k);
		zassert_true((st.faults & cases[k].f) != 0U, "case %zu: %x", k, st.faults);
	}
}

/* Turns counted both ways, with and without HF injection; exact integration. */
ZTEST(foc_fixed_cycle, test_turns_follow_the_angle)
{
	struct foc_cycle_cfg cfgs[] = {cfg, cfg};

	hfi_cfg(&cfgs[1]);
	for (size_t n = 0; n < ARRAY_SIZE(cfgs); n++) {
		for (int dir = -1; dir <= 1; dir += 2) {
			struct foc_cycle c;
			struct foc_status st;
			struct foc_cmd cmd = {.state = FOC_STATE_IF,
					      .w_forced = ft_w((float)dir * 2000.0f),
					      .pll_hold = 1U};
			const int steps = 20000;

			foc_cycle_init(&c, &cfgs[n]);
			for (int k = 0; k < steps; k++) {
				(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
			}
			zassert_within(unwrapped(&st), dir * 2000.0 * steps * TS, 1e-4,
				       "cfg %zu dir %d turns %d", n, dir, (int32_t)st.turns);
		}
	}
}

ZTEST(foc_fixed_cycle, test_turns_reset_on_start)
{
	struct foc_cycle c;
	struct foc_status st;
	struct foc_cmd cmd = {.state = FOC_STATE_IF, .w_forced = ft_w(3000.0f), .pll_hold = 1U};

	foc_cycle_init(&c, &cfg);
	for (int k = 0; k < 1000; k++) {
		(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	}
	zassert_true(st.turns > 10U);
	(void)step(&c, FOC_STATE_STOP, i0, VBUS, &st);
	zassert_true(st.turns > 10U);
	(void)step(&c, FOC_STATE_ALIGN, i0, VBUS, &st);
	zassert_equal(st.turns, 0U);
	zassert_equal(st.theta, 0U);
}

ZTEST(foc_fixed_cycle, test_turns_flip_is_not_a_turn)
{
	struct foc_cycle_cfg hc = cfg;
	struct foc_cycle c;
	struct foc_status st;
	struct foc_cmd cmd = {.state = FOC_STATE_HF_LOCK};

	hfi_cfg(&hc);
	foc_cycle_init(&c, &hc);
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	foc_pll_reset(&c.pll, ft_ang(2.5f), 0);
	c.th_prev = c.pll.theta;
	for (int k = 0; k < 2; k++) {
		(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	}

	double before = unwrapped(&st);

	cmd.flip++;
	(void)foc_cycle_step(&c, &cmd, i0, ft_v(VBUS), &st);
	zassert_within(fabs(unwrapped(&st) - before), 3.14159265358979323846, 0.2);
}

ZTEST(foc_fixed_cycle, test_avg_window)
{
	static const unsigned int n[] = {0U, 1U, 200U, 256U, 1000U};
	static const unsigned int want[] = {128U, 1U, 200U, FOC_OMEGA_AVG_MAX, FOC_OMEGA_AVG_MAX};
	struct foc_speed sp;

	for (size_t k = 0; k < ARRAY_SIZE(n); k++) {
		struct foc_cycle_cfg x = cfg;

		x.omega_avg_n_max = n[k];
		foc_speed_init(&sp, &x);
		zassert_equal(sp.avg_n_max, (int32_t)(want[k] << 16), "n %u", n[k]);
	}
}

static void plant_init(struct fx_plant *p, double w, double th)
{
	*p = (struct fx_plant){.rs = 3.6,
			       .ld = 1.5e-3,
			       .lq = 1.5e-3,
			       .psi = 0.011,
			       .w = w,
			       .th = th,
			       .vbus = (double)VBUS,
			       .ts = TS};
}

/*
 * Sensorless RUN on a round motor turning at constant speed: from an I/f
 * start with the PLL held, the PLL locks to the rotor, the speed estimate
 * and the averaged speed match, the current follows the reference.
 */
ZTEST(foc_fixed_cycle, test_closed_loop_run)
{
	const double ws[] = {600.0, -600.0, 300.0};

	for (size_t n = 0; n < ARRAY_SIZE(ws); n++) {
		struct fx_plant p;
		struct foc_cycle c;
		struct foc_speed sp;
		struct foc_status st;
		struct foc_duty_q16 d = zero_duty;
		struct foc_cmd cmd = {.state = FOC_STATE_IF,
				      .i_ref = {.q = ft_i(0.5f)},
				      .w_forced = ft_w((float)ws[n]),
				      .pll_hold = 1U};

		plant_init(&p, ws[n], 0.2);
		foc_cycle_init(&c, &cfg);
		foc_speed_init(&sp, &cfg);
		for (int k = 0; k < 8000; k++) {
			if (k == 2000) {
				cmd.state = FOC_STATE_RUN;
			}
			/* The thread's speed average every 20 cycles (1 kHz), as the motor glue. */
			if (k % 20 == 0) {
				cmd.omega_f = foc_speed_step(&sp, &c);
			}
			fx_plant_step(&p, d);
			d = foc_cycle_step(&c, &cmd, fx_plant_i(&p), ft_v(VBUS), &st);
		}
		zassert_equal(st.state, FOC_STATE_RUN);
		/* The sample ends the period: compare with the plant angle now. */
		double err = wrap((double)ft_si_ang(st.theta) - p.th);

		zassert_within(err, 0.0, 0.03, "w %g: angle error %g", ws[n], err);
		zassert_within((double)ft_si_w(st.omega), ws[n], 0.01 * fabs(ws[n]));
		zassert_within((double)ft_si_w(st.omega_f), ws[n], 0.01 * fabs(ws[n]));
		zassert_within((double)ft_si_i(st.i.q), 0.5, 0.02, "iq %g",
			       (double)ft_si_i(st.i.q));
		zassert_within((double)ft_si_i(st.i.d), 0.0, 0.02);
		zassert_within((double)ft_si_v(st.e_mag), fabs(ws[n]) * p.psi,
			       0.02 * fabs(ws[n]) * p.psi);
		zassert_within(unwrapped(&st), p.th - 0.2, 0.05 + 0.2, "turns %d",
			       (int32_t)st.turns);
	}
}

/*
 * HF lock at standstill on a salient motor: the PLL finds the d axis (modulo
 * pi), the HF weight is 1, a polarity window measures the along-axis response.
 */
ZTEST(foc_fixed_cycle, test_closed_loop_hf_lock)
{
	const double th0[] = {1.0, -2.0, 3.0};

	for (size_t n = 0; n < ARRAY_SIZE(th0); n++) {
		struct foc_cycle_cfg hc = cfg;
		struct fx_plant p;
		struct foc_cycle c;
		struct foc_status st;
		struct foc_duty_q16 d = zero_duty;
		struct foc_cmd cmd = {.state = FOC_STATE_HF_LOCK};

		hfi_cfg(&hc);
		plant_init(&p, 0.0, th0[n]);
		p.ld = 1.2e-3;
		p.lq = 1.8e-3;
		foc_cycle_init(&c, &hc);
		for (int k = 0; k < 4000; k++) {
			if (k == 3000) {
				cmd.hf_meas = 1U;
			}
			fx_plant_step(&p, d);
			d = foc_cycle_step(&c, &cmd, fx_plant_i(&p), ft_v(VBUS), &st);
		}
		zassert_equal(st.state, FOC_STATE_HF_LOCK);
		double err = wrap(2.0 * ((double)ft_si_ang(st.theta) - p.th)) / 2.0;

		zassert_within(err, 0.0, 0.03, "th0 %g: axis error %g", th0[n], err);
		zassert_equal(st.hf_w, FOC_Q_ONE);
		zassert_equal(st.hf_level, FOC_Q_ONE);
		zassert_equal(st.hf_meas, 1U);
		zassert_true(st.hf_n > 400U, "n %u", st.hf_n);
		/* Along d: ts / L_d per volt, per unit (both signs of the axis). */
		double par = ft_d_of(st.hf_par) * FT_I_BASE / FT_V_BASE;

		zassert_within(par, TS / p.ld, 0.02 * TS / p.ld, "par %g want %g", par, TS / p.ld);
	}
}

ZTEST_SUITE(foc_fixed_cycle, NULL, setup, NULL, NULL, NULL);
