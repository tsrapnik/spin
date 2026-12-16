/*
 * SPDX-License-Identifier: MIT
 *
 * Position control through the motor device (scenario pmsm.motor.hfi):
 * motor_set_position(), the status fields, snap back after the rotor is
 * pushed away, speed mode holding position at 0, torque mode, errors, and
 * the shell command. The align/I-f build checks the refusal (-ENOTSUP).
 */

#include <errno.h>
#include <math.h>
#include <string.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_dummy.h>
#include <zephyr/ztest.h>
#include <pmsm/motor.h>

#include "common.h"

#define PI_D 3.14159265358979323846
#define DEG  (PI_D / 180.0)

static const char *out;

static int run(const char *cmd)
{
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t len;

	for (int t = 0; t < 1000 && sh->ctx->state != SHELL_STATE_ACTIVE; t++) {
		k_msleep(1);
	}
	shell_backend_dummy_clear_output(sh);

	int ret = shell_execute_cmd(sh, cmd);

	out = shell_backend_dummy_get_output(sh, &len);
	return ret;
}

#if MOTOR_HFI

/* Torque on the rotor from outside (a hand), Nm; positive turns it backwards. */
static void push(double t)
{
	plant_load(t);
}

/* Start at 0, wait for RUN and for the position origin; returns the rotor angle there. */
static double start_hold(void)
{
	zassert_ok(motor_start(motor, 0));
	zassert_true(wait_state(FOC_STATE_RUN, 500));
	k_msleep(20);

	struct motor_status st = status();

	zassert_true(st.position_loop);
	zassert_false(st.position_mode);
	return plant_get().theta_m - si(st.position);
}

ZTEST(motor_position, test_move_and_back)
{
	double off = start_hold();

	zassert_ok(motor_set_position(motor, mv(2.0 * PI_D), mv(30.0)));

	struct motor_status st = status();

	zassert_true(st.position_mode);
	zassert_within(si(st.position_target), 2.0 * PI_D, 1e-6 + M_TOL);
	/* 1 turn at 30 rad/s with 5000 rpm/s: about 0.27 s. */
	k_msleep(500);
	st = status();
	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_within(si(st.position_ref), 2.0 * PI_D, 1e-4 + M_TOL);
	zassert_within(si(st.position), 2.0 * PI_D, 1.0 * DEG, "%f", si(st.position));
	zassert_within(plant_get().theta_m - off, 2.0 * PI_D, 1.0 * DEG, "rotor %f",
		       plant_get().theta_m - off);

	/* Back, at max-speed-rpm (speed 0). */
	zassert_ok(motor_set_position(motor, 0, 0));
	k_msleep(500);
	zassert_within(plant_get().theta_m - off, 0.0, 1.0 * DEG, "rotor %f",
		       plant_get().theta_m - off);
	zassert_equal(status().late, 0U);
}

/* Holding 0 in speed mode: pushed away by more than a turn, it returns once released. */
ZTEST(motor_position, test_snap_back)
{
	double off = start_hold();
	double kt = 1.5 * 11.0 * 9.6e-3; /* FIT1036 */

	/* Twice the 0.8 A limit for 0.15 s: the rotor is driven backwards over a turn. */
	push(2.0 * 0.8 * kt);
	k_msleep(150);
	push(0.0);

	double pushed = plant_get().theta_m - off;

	zassert_true(pushed < -2.0 * PI_D, "pushed only %f rad", pushed);
	k_msleep(1500);

	struct motor_status st = status();

	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_within(plant_get().theta_m - off, 0.0, 1.0 * DEG, "pushed %f, rests at %f", pushed,
		       plant_get().theta_m - off);
	zassert_within(si(st.position), 0.0, 1.0 * DEG);
}

/* Speed mode: set_speed leaves position mode; a ramp, then hold at the new place. */
ZTEST(motor_position, test_speed_mode)
{
	(void)start_hold();
	zassert_ok(motor_set_position(motor, mv(1.0), 0));
	zassert_true(status().position_mode);
	zassert_ok(motor_set_speed(motor, mv(2.0)));
	zassert_false(status().position_mode);
	k_msleep(500);

	struct motor_status st = status();

	/* 2 rad/s for about 0.5 s from where the move was. */
	zassert_true(si(st.position) > 0.5 && si(st.position) < 2.5, "%f", si(st.position));
	zassert_ok(motor_set_speed(motor, 0));
	k_msleep(100);

	motor_value hold = status().position_ref;

	k_msleep(300);
	st = status();
	zassert_equal(si(st.position_ref), si(hold));
	zassert_within(si(st.position), si(hold), 1.0 * DEG);
}

ZTEST(motor_position, test_errors)
{
	zassert_equal(motor_set_position(motor, mv(1.0), 0), -EAGAIN, "not started");
	(void)start_hold();
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_set_position(motor, M_NAN, 0), -EINVAL);
		zassert_equal(motor_set_position(motor, M_INF, 0), -EINVAL);
		zassert_equal(motor_set_position(motor, mv(1.0), M_NAN), -EINVAL);
	}
	zassert_ok(motor_set_position(motor, mv(1.0), mv(-5.0)), "negative speed: max speed");
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 5));
	zassert_equal(motor_set_position(motor, mv(1.0), 0), -EAGAIN);
}

ZTEST(motor_position, test_shell)
{
	(void)start_hold();
	zassert_ok(run("motor pos 90"));
	zassert_within(si(status().position_target), 90.0 * DEG, 1e-5 + M_TOL);
	k_msleep(300);
	zassert_ok(run("motor status"));
	/* The line is there; the value within the sense noise (not "90." as text: 89.9 happens). */
	zassert_not_null(strstr(out, "pos     "), "%s", out);
	zassert_within(si(status().position), 90.0 * DEG, 0.5 * DEG, "%s", out);
	zassert_not_null(strstr(out, "target 90.0), position mode"), "%s", out);
	zassert_ok(run("motor pos -720 60"));
	zassert_within(si(status().position_target), -720.0 * DEG, 1e-4 + M_TOL);
	zassert_ok(run("motor pos 0 motor"), "a name in third place");
	zassert_within(si(status().position_target), 0.0, 1e-6 + M_TOL);
	zassert_ok(run("motor pos 0 100 motor"));
	zassert_not_ok(run("motor pos ninety"));
	zassert_not_ok(run("motor pos 90 fast motor"));
	zassert_not_ok(run("motor pos 90 60 nomotor"));
	zassert_ok(run("motor speed 0"));
	zassert_ok(run("motor status"));
	zassert_not_null(strstr(out, "), speed mode"), "%s", out);
}

/* Filter and gains at run time: argument checks; moves still land with them changed. */
ZTEST(motor_position, test_filter_and_gains)
{
	zassert_ok(motor_set_speed_filter(motor, mv(50.0)), "stopped");
	zassert_equal(motor_set_speed_filter(motor, mv(-1.0)), -EINVAL);
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_set_speed_filter(motor, M_NAN), -EINVAL);
		zassert_equal(motor_set_speed_filter(motor, M_INF), -EINVAL);
	}
	zassert_equal(motor_set_gains(motor, 0, 0), -EINVAL);
	zassert_equal(motor_set_gains(motor, mv(20.0), mv(25.0)), -EINVAL, "position above speed");
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_set_gains(motor, M_INF, 0), -EINVAL);
	}

	(void)start_hold();
	zassert_ok(run("motor gains 18 15"));
	zassert_ok(run("motor filter 70"));
	zassert_ok(motor_set_position(motor, mv(1.0), 0));
	k_msleep(400);
	zassert_within(si(status().position), 1.0, 1.0 * DEG);
	zassert_ok(run("motor filter 0 motor"));
	zassert_ok(run("motor gains 25 0"));
	zassert_ok(motor_set_position(motor, 0, 0));
	k_msleep(400);
	zassert_within(si(status().position), 0.0, 1.0 * DEG);
	zassert_not_ok(run("motor filter -5"));
	zassert_not_ok(run("motor gains 25"));
	zassert_not_ok(run("motor gains fast 10"));
	zassert_not_ok(run("motor gains 25 10 nomotor"));
	/* Back to the overlay's values for the other tests. */
	zassert_ok(motor_set_speed_filter(motor, 0));
	zassert_ok(motor_set_gains(motor, mv(25.0), 0));
}

/* Torque mode: the rotor turns freely under torque and load, then back to holding. */
ZTEST(motor_position, test_torque_mode)
{
	(void)start_hold();
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_set_torque(motor, M_NAN), -EINVAL);
	}
	zassert_ok(motor_set_torque(motor, 0));
	/* A hand pushes 10 mNm forwards (no position loop to hold against). */
	push(-0.01);
	k_msleep(100);
	push(0.0);

	struct motor_status st = status();

	zassert_true(st.torque_mode && !st.position_mode);
	zassert_true(si(st.speed) > 5.0, "speed %f", si(st.speed));
	zassert_within(si(st.i.q), 0.0, 0.05);
	zassert_ok(run("motor status"));
	zassert_not_null(strstr(out, "), torque mode"), "%s", out);

	/* A torque against the motion stops and reverses it. */
	zassert_ok(motor_set_torque(motor, mv_torque(-0.01)));
	k_msleep(300);
	zassert_true(status().speed < 0, "speed %f", si(status().speed));

	/* Hold where it is: speed 0 from the present state. */
	zassert_ok(motor_set_speed(motor, 0));
	k_msleep(500);
	st = status();
	zassert_false(st.torque_mode);
	zassert_within(si(st.speed), 0.0, 2.0);
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 5));
	zassert_equal(motor_set_torque(motor, 0), -EAGAIN);
}

/* Mean of the observer's speed over n motor-thread steps (1 ms each), rad/s. */
static double observer_mean(int n)
{
	double sum = 0.0;

	for (int k = 0; k < n; k++) {
		k_msleep(1);
		sum += si(status().observer_speed);
	}
	return sum / n;
}

/* Speed observer: refusals; at hold its speed averages 0, in a move the move's speed. */
ZTEST(motor_position, test_observer)
{
	zassert_equal(motor_set_observer(motor, mv(-1.0)), -EINVAL);
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_set_observer(motor, M_NAN), -EINVAL);
		zassert_equal(motor_set_observer(motor, M_INF), -EINVAL);
	}
	(void)start_hold();
	zassert_ok(motor_set_observer(motor, mv(15.0)));
	k_msleep(200);

	double w = observer_mean(200);

	zassert_within(w, 0.0, 0.2, "hold %f", w);
	zassert_ok(motor_set_speed(motor, mv(5.0)));
	k_msleep(300);
	w = observer_mean(200);
	zassert_within(w, 5.0, 0.3, "moving %f", w);
	zassert_ok(motor_set_observer(motor, 0));

	/* The speed loop on it: a move lands as on the difference. */
	zassert_equal(motor_set_observer_loop(motor, mv(-1.0)), -EINVAL);
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_set_observer_loop(motor, M_NAN), -EINVAL);
	}
	zassert_ok(motor_set_observer_loop(motor, mv(60.0)));
	zassert_ok(motor_set_gains(motor, mv(35.0), mv(28.0)));
	zassert_ok(motor_set_position(motor, mv(1.0), 0));
	k_msleep(400);
	zassert_within(si(status().position), 1.0, 1.0 * DEG, "%f", si(status().position));
	zassert_ok(run("motor observer 15 60"), "%s", out);
	zassert_not_ok(run("motor observer 15"));
	zassert_not_ok(run("motor observer -1 0"));
	zassert_ok(run("motor observer 0 0"), "%s", out);
	zassert_ok(motor_set_gains(motor, mv(25.0), 0));
}

/* Per-turn detent alignment: refusals, then a sweep that ends back where it began. */
ZTEST(motor_position, test_align_detent)
{
	motor_value corr = mv(-1.0);

	zassert_equal(motor_align_detent(motor, mv(0.5), mv(1.0), NULL), -EAGAIN, "not started");
	double off = start_hold();

	zassert_equal(motor_align_detent(motor, 0, mv(1.0), NULL), -EINVAL);
	zassert_equal(motor_align_detent(motor, mv(7.0), mv(1.0), NULL), -EINVAL);
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_align_detent(motor, mv(0.5), M_NAN, NULL), -EINVAL);
	}
	zassert_equal(motor_align_detent(motor, mv(0.5), mv(4.0), NULL), -EINVAL);

	/* The sim plant has no per-turn detent: any k, but the plumbing end to end. */
	int k = motor_align_detent(motor, mv(30.0 * DEG), mv(1.0), &corr);

	zassert_true(k >= 0 && k < 11, "k %d", k);
	zassert_true(si(corr) >= -1.0 && si(corr) <= 1.0, "corr %f", si(corr));

	struct motor_status st = status();

	zassert_true(st.position_mode);
	zassert_within(si(st.position), 0.0, 1.0 * DEG, "%f", si(st.position));
	zassert_within(plant_get().theta_m - off, 0.0, 1.0 * DEG);

	zassert_ok(run("motor align 20 10"), "%s", out);
	zassert_not_null(strstr(out, "placed, k "), "%s", out);
	zassert_not_ok(run("motor align 400"));
	zassert_not_null(strstr(out, "align failed"), "%s", out);
}

#else /* align/I-f */

ZTEST(motor_position, test_not_supported)
{
	zassert_equal(motor_align_detent(motor, mv(0.5), mv(1.0), NULL), -ENOTSUP);
	zassert_equal(motor_set_observer(motor, mv(15.0)), -ENOTSUP);
	zassert_equal(motor_set_observer_loop(motor, mv(60.0)), -ENOTSUP);
	zassert_not_ok(run("motor observer 15 60"));
	zassert_not_null(strstr(out, "no position loop"), "%s", out);
	zassert_equal(motor_set_position(motor, mv(1.0), 0), -ENOTSUP);
	zassert_equal(motor_set_torque(motor, 0), -ENOTSUP);
	zassert_equal(motor_set_speed_filter(motor, mv(70.0)), -ENOTSUP);
	zassert_not_ok(run("motor filter 70"));
	zassert_not_null(strstr(out, "no position loop"), "%s", out);
	zassert_false(status().position_loop);
	zassert_not_ok(run("motor pos 90"));
	zassert_not_null(strstr(out, "no position loop"), "%s", out);
	zassert_ok(run("motor status"));
	zassert_is_null(strstr(out, "pos "), "%s", out);
}

#endif

ZTEST_SUITE(motor_position, NULL, NULL, motor_test_before, NULL, NULL);
