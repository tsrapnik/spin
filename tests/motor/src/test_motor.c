/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device on the timer-driven sim power stage: the ISR/thread split,
 * the cmd/status exchange and the API, in simulated kernel time.
 */

#include <errno.h>
#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/motor.h>

#include "common.h"

/* align/I-f motor only (see MOTOR_HFI). */
#if !MOTOR_HFI

ZTEST(motor, test_start_run_speed)
{
	zassert_ok(motor_start(motor, mv(50.0)));
	zassert_equal(motor_start(motor, mv(50.0)), -EALREADY);
	k_msleep(500);

	struct motor_status st = status();

	zassert_equal(st.state, FOC_STATE_RUN, "state %d", st.state);
	k_msleep(300);
	st = status();
	zassert_within(plant_get().wm, 50.0, 2.5, "plant %f rad/s", plant_get().wm);
	zassert_within(si(st.speed), plant_get().wm, 1.0, "estimate %f rad/s", si(st.speed));
	zassert_within(si(st.speed_target), 50.0, 1e-4 + M_TOL);
	zassert_within(si(st.speed_ref), 50.0, 1e-4 + M_TOL);
	zassert_within(si(st.vbus), 24.0, 1e-3 + M_TOL);
	zassert_true(st.emf > 0);
	zassert_equal(st.faults, 0U);
	zassert_equal(st.late, 0U);

	zassert_ok(motor_set_speed(motor, mv(80.0)));
	k_msleep(300);
	zassert_within(plant_get().wm, 80.0, 4.0, "plant %f rad/s", plant_get().wm);
}

ZTEST(motor, test_reverse)
{
	zassert_ok(motor_start(motor, mv(-50.0)));
	k_msleep(800);
	zassert_equal(status().state, FOC_STATE_RUN);
	zassert_within(plant_get().wm, -50.0, 2.5, "plant %f rad/s", plant_get().wm);

	/* The direction is fixed at start: the other sign holds the handover speed. */
	zassert_ok(motor_set_speed(motor, mv(50.0)));
	zassert_true(status().speed_target < 0);
}

ZTEST(motor, test_stop_restart)
{
	zassert_ok(motor_start(motor, mv(50.0)));
	k_msleep(600);
	zassert_ok(motor_stop(motor));
	/* The sequencer has not seen the stop yet. */
	zassert_equal(motor_start(motor, mv(50.0)), -EBUSY);
	zassert_true(wait_state(FOC_STATE_STOP, 2));
	k_msleep(2);

	struct sim_rotor p = plant_get();

	/* Outputs off: no current, the rotor coasts. */
	zassert_equal(si(status().speed), 0.0);
	zassert_true(fabs(p.id) + fabs(p.iq) < 1e-9, "i %g %g", p.id, p.iq);
	zassert_true(p.wm > 40.0, "coasting at %f", p.wm);

	/* Restart from standstill (no flying start in v1). */
	plant_reset();
	zassert_ok(motor_start(motor, mv(60.0)));
	k_msleep(800);
	zassert_equal(status().state, FOC_STATE_RUN);
	zassert_within(plant_get().wm, 60.0, 3.0, "plant %f rad/s", plant_get().wm);
}

ZTEST(motor, test_break_fault)
{
	zassert_ok(motor_start(motor, mv(50.0)));
	k_msleep(600);
	zassert_equal(status().state, FOC_STATE_RUN);

	sim_brk(true);
	sim_brk(false);
	zassert_true(wait_state(FOC_STATE_FAULT, 3));
	zassert_equal(status().faults, FOC_FAULT_EXT);
	zassert_equal(motor_start(motor, mv(50.0)), -EIO);

	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 2));
	zassert_equal(status().faults, 0U);
	k_msleep(2);

	plant_reset();
	zassert_ok(motor_start(motor, mv(50.0)));
	k_msleep(800);
	zassert_equal(status().state, FOC_STATE_RUN);
	zassert_within(plant_get().wm, 50.0, 2.5);
}

/*
 * Split cycle, slow path in the deferred interrupt: one that stops answering
 * in time switches the outputs off. Inline (default) it cannot be late.
 */
ZTEST(motor, test_late_fault)
{
	if (MOTOR_DIV == 1 || !IS_ENABLED(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)) {
		ztest_test_skip();
	}
	zassert_ok(motor_start(motor, mv(50.0)));
	k_msleep(600);
	zassert_equal(status().state, FOC_STATE_RUN);

	/* Late by 4 windows: the fast path gives up after FOC_LATE_MAX of them. */
	sim_deferred_delay(4U * MOTOR_DIV * FOC_LATE_MAX);
	zassert_true(wait_state(FOC_STATE_FAULT, 5));
	zassert_equal(status().faults, FOC_FAULT_LATE);

	struct sim_rotor p = plant_get();

	zassert_true(fabs(p.id) + fabs(p.iq) < 1e-9, "i %g %g", p.id, p.iq);

	sim_deferred_delay(0U);
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 2));
	zassert_equal(status().faults, 0U);
	k_msleep(2);
	plant_reset();
	zassert_ok(motor_start(motor, mv(50.0)));
	k_msleep(800);
	zassert_equal(status().state, FOC_STATE_RUN);
	zassert_within(plant_get().wm, 50.0, 2.5);
}

/* Break input held active at start: enable fails, the controller faults at once. */
ZTEST(motor, test_break_held)
{
	sim_brk(true);
	zassert_ok(motor_start(motor, mv(50.0)));
	zassert_true(wait_state(FOC_STATE_FAULT, 5));
	zassert_equal(status().faults, FOC_FAULT_EXT);
	sim_brk(false);
}

ZTEST(motor, test_offsets)
{
	/* Calibrated away at start. */
	sim_offset(0.2, -0.1, 0.05);
	zassert_ok(motor_start(motor, mv(50.0)));
	k_msleep(800);
	zassert_equal(status().state, FOC_STATE_RUN);
	zassert_within(plant_get().wm, 50.0, 2.5);
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 2));
	k_msleep(2);

	/* Beyond what the sensing can have: refused. */
	sim_offset(2.0, 0.0, 0.0);
	zassert_equal(motor_start(motor, mv(50.0)), -ERANGE);
	k_msleep(5);
	zassert_equal(status().state, FOC_STATE_STOP);
}

/* NaN and Inf: the float build only (the fixed build saturates). */
ZTEST(motor, test_bad_args)
{
	if (!MOTOR_NONFINITE) {
		ztest_test_skip();
	}
	zassert_equal(motor_start(motor, M_NAN), -EINVAL);
	zassert_equal(motor_start(motor, M_INF), -EINVAL);
	zassert_equal(motor_set_speed(motor, M_NAN), -EINVAL);
	zassert_equal(motor_set_speed(motor, -M_INF), -EINVAL);
	k_msleep(5);
	zassert_equal(status().state, FOC_STATE_STOP);
}

ZTEST_SUITE(motor, NULL, NULL, motor_test_before, NULL, NULL);

#endif /* !MOTOR_HFI */
