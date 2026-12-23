/*
 * SPDX-License-Identifier: MIT
 *
 * Excitation with the motor stopped (motor_excite_start()): current
 * tracking, rotor at rest, the d axis after an HFI hold, the STOP-only and
 * rotor-still gating, faults and the interplay with motor_start()/stop().
 */

#include <errno.h>
#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>
#include <pmsm/motors/fit1036.h>

#include "common.h"

#define PI_F 3.14159265f

/* Sine or square source with a call counter. */
struct src {
	float amp, dph, ph;
	bool square;
	bool nan;
	uint32_t calls;
	uint32_t ramp; /* Attack, cycles; 0: none. */
	/* Peak plant current after the first `skip` calls, recorded every cycle. */
	bool track;
	uint32_t skip;
	double peak;
};

static motor_value src_fn(void *user)
{
	struct src *s = user;

	s->calls++;
	if (s->track && s->calls > s->skip) {
		s->peak = fmax(s->peak, plant_current_now());
	}
	if (s->nan) {
		return M_NAN;
	}
	s->ph += s->dph;
	if (s->ph >= 1.0f) {
		s->ph -= 1.0f;
	}

	float a = (s->calls < s->ramp) ? s->amp * (float)s->calls / (float)s->ramp : s->amp;

	if (s->square) {
		return mv((s->ph < 0.5f) ? a : -a);
	}
	return mv(a * sinf(2.0f * PI_F * s->ph));
}

static struct src src_make(float amp, float hz, bool square)
{
	return (struct src){.amp = amp, .dph = hz * (float)cycle_s(motor), .square = square};
}

/*
 * Largest |i| of the simulated motor over ms, sampled every kernel tick: in
 * step with the cycle batches, so only for slow or square signals.
 */
static double peak_current(unsigned int ms)
{
	double peak = 0.0;
	int64_t end = k_uptime_get() + ms;

	while (k_uptime_get() < end) {
		struct sim_rotor p = plant_get();

		peak = fmax(peak, hypot(p.id, p.iq));
		k_sleep(K_TICKS(1));
	}
	return peak;
}

static void before(void *f)
{
	motor_test_before(f);
	/* Earlier suites ran the motor: let the rotor-still allowance pass. */
	k_msleep(CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS);
}

static void after(void *f)
{
	ARG_UNUSED(f);
	zassert_ok(motor_excite_stop(motor));
	k_msleep(2);
}

ZTEST(motor_excite, test_tracks_reference)
{
	/* 100 Hz: well inside the 1 kHz excitation loop. */
	struct src s = src_make(0.5f, 100.0f, false);
	uint32_t skip = (uint32_t)(20e-3 / cycle_s(motor));

	s.track = true;
	s.skip = skip;
	zassert_ok(motor_excite_start(motor, src_fn, &s));
	k_msleep(50);
	zassert_true(status().excite);
	zassert_equal(status().state, FOC_STATE_STOP);
	zassert_within(s.peak, 0.5, 0.05, "100 Hz peak %f A", s.peak);
	zassert_true(s.calls > 900U, "calls %u", s.calls);

	/*
	 * 1 and 2 kHz: the loop's closed-loop response stays near 1 up to
	 * twice its bandwidth (the plain first-order roll-off is offset by the
	 * peaking from the duty delay): 0.47 / 0.55 A in the sim. With the
	 * split cycle the excitation runs once per window (20 kHz), and its
	 * duty applies one window later than unsplit (the driver takes a pair
	 * at the next window's end): more peaking, 2 kHz gives 0.69 A. The
	 * deferred scheme runs it at the PWM rate (40 kHz): 0.35 A.
	 */
	for (int k = 1; k <= 2; k++) {
		zassert_ok(motor_excite_stop(motor));
		k_msleep(2);
		s = src_make(0.5f, 1000.0f * (float)k, false);
		s.track = true;
		s.skip = skip;
		zassert_ok(motor_excite_start(motor, src_fn, &s));
		k_msleep(40);
		double lo = (MOTOR_DIV > 1 && k == 2) ? 0.3 : 0.4;
		double hi = (MOTOR_DIV > 1 && k == 2) ? 0.75 : 0.6;

		zassert_true(s.peak >= lo && s.peak <= hi, "%d kHz peak %f A", k, s.peak);
	}

	/* Stop: outputs off at return, the current decays, the source is not called any more. */
	zassert_ok(motor_excite_stop(motor));
	/* Outputs off: the offset calibration of a start would be refused otherwise. */
	zassert_ok(power_stage_calibrate_offsets(ps));
	k_msleep(2);

	uint32_t calls = s.calls;
	struct sim_rotor p = plant_get();

	k_msleep(5);
	zassert_equal(s.calls, calls);
	zassert_false(status().excite);
	zassert_true(hypot(p.id, p.iq) < 1e-6, "i %g %g", p.id, p.iq);
}

/*
 * Rotor 1 rad el off the axis (84 % of the current makes torque), held
 * there by the measured detent torque and bearing friction; 5 ms attack.
 * Returns the largest deviation from the start, rad mechanical, over ms.
 */
static double wobble(float amp, float hz, unsigned int ms)
{
	struct src s = src_make(amp, hz, true);
	double dev = 0.0;

	s.ramp = (uint32_t)(5e-3 / cycle_s(motor));
	zassert_ok(motor_excite_start(motor, src_fn, &s));

	plant_detent_rest(1.0 + si(status().excite_axis));

	struct sim_rotor p0 = plant_get();
	int64_t end = k_uptime_get() + ms;

	while (k_uptime_get() < end) {
		dev = fmax(dev, fabs(plant_get().theta_m - p0.theta_m));
		k_sleep(K_TICKS(1));
	}
	zassert_equal(status().excite_faults, 0U);
	zassert_ok(motor_excite_stop(motor));
	k_msleep(2);
	return dev;
}

ZTEST(motor_excite, test_rotor_stays)
{
	/* A sound level: 0.3 A square at 1 kHz. */
	double dev = wobble(0.3f, 1000.0f, 300);

	zassert_true(dev < 2e-3, "0.3 A: moved %g rad", dev);

	/*
	 * The largest the source can ask for: clamped to max-current (1.4 A),
	 * at 400 Hz. The mean torque towards the axis grows as i^2 / f^2: the
	 * rotor leans against the detent by about 2 degrees, and stays there.
	 */
	plant_reset();
	dev = wobble(10.0f, 400.0f, 300);
	zassert_true(dev < 0.06, "1.4 A: moved %g rad", dev);
	TC_PRINT("max deviation at 1.4 A, 400 Hz: %.2g rad (mechanical)\n", dev);
}

/* A NaN from the source: the float build only. */
ZTEST(motor_excite, test_nan_source)
{
	if (!MOTOR_NONFINITE) {
		ztest_test_skip();
	}

	struct src s = src_make(0.5f, 100.0f, false);

	s.nan = true;
	zassert_ok(motor_excite_start(motor, src_fn, &s));

	double pk = peak_current(20);

	zassert_true(pk < 0.02, "peak %f A", pk);
	zassert_true(status().excite);
}

/* motor_excite_start_at(): the axis is the d estimate plus the offset, wrapped. */
ZTEST(motor_excite, test_axis_offset)
{
	struct src s = src_make(0.3f, 500.0f, false);

	zassert_ok(motor_excite_start(motor, src_fn, &s));

	double base = si(status().excite_axis);

	zassert_ok(motor_excite_stop(motor));

	static const float offs[] = {PI_F / 2.0f, -PI_F / 2.0f, PI_F, 3.0f * PI_F, -7.0f};

	for (size_t k = 0; k < ARRAY_SIZE(offs); k++) {
		zassert_ok(motor_excite_start_at(motor, src_fn, &s, mv(offs[k])));

		double diff = si(status().excite_axis) - base - si(mv(offs[k]));

		/* A whole number of turns apart (fixed: the axis rounded to mrad twice). */
		diff -= 2.0 * (double)PI_F * round(diff / (2.0 * (double)PI_F));
		zassert_within(diff, 0.0, 1e-4 + 2.0 * M_TOL, "offset %f: axis %f, base %f",
			       (double)offs[k], si(status().excite_axis), base);
		zassert_true(fabs(si(status().excite_axis)) <= (double)PI_F + 1e-6);
		zassert_ok(motor_excite_stop(motor));
	}

	if (MOTOR_NONFINITE) {
		zassert_equal(motor_excite_start_at(motor, src_fn, &s, M_NAN), -EINVAL);
		zassert_equal(motor_excite_start_at(motor, src_fn, &s, M_INF), -EINVAL);
	}
	zassert_false(status().excite);
}

ZTEST(motor_excite, test_gating)
{
	struct src s = src_make(0.3f, 500.0f, false);

	zassert_equal(motor_excite_start(motor, NULL, &s), -EINVAL);
	zassert_ok(motor_excite_start(motor, src_fn, &s));
	zassert_equal(motor_excite_start(motor, src_fn, &s), -EALREADY);
	zassert_equal(motor_start(motor, 0), -EBUSY);

	/* motor_stop() ends it too. */
	zassert_ok(motor_stop(motor));
	zassert_false(status().excite);

	/* Not in STOP. */
	zassert_ok(motor_start(motor, mv(MOTOR_HFI ? 0.0 : 50.0)));
	zassert_equal(motor_excite_start(motor, src_fn, &s), -EBUSY);
	k_msleep(MOTOR_HFI ? 200 : 600);
	zassert_equal(motor_excite_start(motor, src_fn, &s), -EBUSY);

	if (!MOTOR_HFI) {
		/* Stopped from 50 rad/s: coasting, refused until the allowance has passed. */
		zassert_ok(motor_stop(motor));
		zassert_true(wait_state(FOC_STATE_STOP, 2));
		k_msleep(2);
		zassert_equal(motor_excite_start(motor, src_fn, &s), -EAGAIN);
		k_msleep(CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS);
		plant_reset();
		zassert_ok(motor_excite_start(motor, src_fn, &s));
	}
}

ZTEST(motor_excite, test_break_ends)
{
	struct src s = src_make(0.3f, 500.0f, false);

	zassert_ok(motor_excite_start(motor, src_fn, &s));
	k_msleep(5);
	sim_brk(true);
	k_msleep(2);

	struct motor_status st = status();

	zassert_false(st.excite);
	zassert_equal(st.excite_faults, FOC_FAULT_EXT, "faults 0x%x", st.excite_faults);
	/* The motor itself is not in FAULT. */
	zassert_equal(st.state, FOC_STATE_STOP);

	/* Still active: enabling fails, the next start ends at once. */
	zassert_ok(motor_excite_start(motor, src_fn, &s));
	k_msleep(2);
	zassert_false(status().excite);

	sim_brk(false);
	zassert_ok(motor_excite_start(motor, src_fn, &s));
	k_msleep(2);
	st = status();
	zassert_true(st.excite);
	zassert_equal(st.excite_faults, 0U);
}

#if MOTOR_HFI
/* After a hold at 0 the axis is the rotor d axis: d current only, no torque. */
ZTEST(motor_excite, test_d_axis_after_hold)
{
	plant_rotor_at(1.0, 0.005);

	zassert_ok(motor_start(motor, 0));
	zassert_true(wait_state(FOC_STATE_RUN, 500));
	k_msleep(200);
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 2));
	k_msleep(2);

	/* Held at 0: still at once. 100 Hz, so the loop follows. */
	struct src s = src_make(0.5f, 100.0f, false);

	zassert_ok(motor_excite_start(motor, src_fn, &s));
	k_msleep(5);

	double d_pk = 0.0;
	double q_pk = 0.0;

	for (int k = 0; k < 300; k++) {
		struct sim_rotor p = plant_get();

		d_pk = fmax(d_pk, fabs(p.id));
		q_pk = fmax(q_pk, fabs(p.iq));
		k_sleep(K_TICKS(1));
	}
	zassert_within(d_pk, 0.5, 0.06, "d peak %f A", d_pk);
	zassert_true(q_pk < 0.1 * d_pk, "q peak %f A (d %f A)", q_pk, d_pk);
}

/* After a hold, offset pi/2 puts the current on the real q axis. */
ZTEST(motor_excite, test_q_axis_offset_after_hold)
{
	plant_rotor_at(1.0, 0.005);

	zassert_ok(motor_start(motor, 0));
	zassert_true(wait_state(FOC_STATE_RUN, 500));
	k_msleep(200);
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 2));
	k_msleep(2);

	/* 400 Hz with an attack: the rotor only shakes. */
	struct src s = src_make(0.3f, 400.0f, false);

	s.ramp = 200U;
	zassert_ok(motor_excite_start_at(motor, src_fn, &s, mv((double)PI_F / 2.0)));
	k_msleep(15);

	double d_pk = 0.0;
	double q_pk = 0.0;

	for (int k = 0; k < 100; k++) {
		struct sim_rotor p = plant_get();

		d_pk = fmax(d_pk, fabs(p.id));
		q_pk = fmax(q_pk, fabs(p.iq));
		k_sleep(K_TICKS(1));
	}
	zassert_within(q_pk, 0.3, 0.06, "q peak %f A", q_pk);
	zassert_true(d_pk < 0.15 * q_pk, "d peak %f A (q %f A)", d_pk, q_pk);
}
#endif

ZTEST_SUITE(motor_excite, NULL, NULL, before, after, NULL);
