/*
 * SPDX-License-Identifier: MIT
 *
 * Winding resistance and temperature through the motor device
 * (CONFIG_PMSM_MOTOR_TEMP, v5 W4.2): the controller's records into the
 * motor thread's estimator, motor_get_status(), motor_temp_reset() and the
 * over-temperature derating (limit 70 C, 10 K band in app.overlay). The
 * plant gets the FIT1036's winding and bridge split and a fixed winding
 * temperature; the estimator starts soaked at 25 C.
 */

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motor.h>
#include <pmsm/motors/fit1036.h>

#include "common.h"

#define T0 25.0

/* Load for about 0.5 A of i_q: K_t = 1.5 pp psi. */
#define LOAD_NM (0.5 * 1.5 * FIT1036_POLE_PAIRS * (double)FIT1036_PSI)

static void before(void *f)
{
	motor_test_before(f);
	zassert_ok(motor_temp_reset(motor, mv(T0)));
}

/* Back to the lumped resistance the other suites assume. */
static void after(void *f)
{
	ARG_UNUSED(f);
	(void)motor_stop(motor);
	(void)wait_state(FOC_STATE_STOP, 5);
	plant_load(0.0);
	plant_winding((double)FIT1036_RS, 0.0, 0.0, T0, T0);
	(void)motor_temp_reset(motor, mv(T0));
}

static double c_of(motor_value v)
{
	return si(v);
}

/*
 * Run at speed for ms, the winding at tw, the load stepping between 0.25
 * and 0.5 A every 0.5 s: at one operating point R and the flux linkage do
 * not separate on the back-EMF observer (LOG.md, W3.2).
 */
static struct motor_status run_warm(double tw, unsigned int ms)
{
	plant_winding((double)FIT1036_RW, (double)FIT1036_R_BRIDGE, (double)FIT1036_ALPHA, T0, tw);
	plant_load(LOAD_NM);
	zassert_ok(motor_start(motor, mv(40.0)));
	for (unsigned int t = 0U; t < ms; t += 500U) {
		plant_load(((t / 500U) % 2U == 0U) ? LOAD_NM : 0.5 * LOAD_NM);
		k_msleep(MIN(500U, ms - t));
	}

	struct motor_status st = status();

	printf("winding %.1f C: estimate %.2f C (sigma %.2f), ambient %.2f C, R %.4f ohm "
	       "(plant %.4f), flux %.4f, derate %.3f, %u blocks, i_q %.3f A\n",
	       tw, c_of(st.winding_temp), c_of(st.winding_temp_sigma), c_of(st.ambient_temp),
	       si(st.winding_resistance), plant_rw_now(), si(st.flux_ratio), si(st.derate),
	       st.temp_updates, si(st.i.q));
	return st;
}

ZTEST(motor_temp, test_boot)
{
	struct motor_status st = status();

	zassert_true(st.temp);
	zassert_within(c_of(st.winding_temp), T0, 0.01);
	zassert_within(c_of(st.ambient_temp), T0, 0.01);
	zassert_within(si(st.derate), 1.0, 1e-3);
	zassert_within(si(st.winding_resistance), (double)FIT1036_RW, 1e-3);
	zassert_within(si(st.flux_ratio), 1.0, 2e-3);
}

/* 30 K warmer than the start guess: the resistance updates find it. */
ZTEST(motor_temp, test_warm)
{
	struct motor_status st = run_warm(T0 + 30.0, 4000U);

	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_true(st.temp_updates >= 40U, "%u blocks", st.temp_updates);
	zassert_within(c_of(st.winding_temp), T0 + 30.0, 3.0, "%.2f C", c_of(st.winding_temp));
	zassert_within(si(st.winding_resistance), plant_rw_now(), 0.02);
	zassert_within(si(st.flux_ratio), 1.0, 0.02);
	zassert_within(si(st.derate), 1.0, 1e-3);
}

/* At 65 C, 5 K under the limit: the factor near 0.5, i_q within the derated limit. */
ZTEST(motor_temp, test_derate)
{
	struct motor_status st = run_warm(65.0, 4000U);
	double want = (70.0 - c_of(st.winding_temp)) / 10.0;

	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_within(si(st.derate), want, 0.02, "%.3f, want %.3f", si(st.derate), want);
	zassert_true(si(st.derate) > 0.2 && si(st.derate) < 0.8, "%.3f", si(st.derate));
	zassert_true(fabs(si(st.i.q)) <= 1.4 * si(st.derate) + 0.05);

	/* Cooled at rest (reset as after a long stop): no derating. */
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 5));
	zassert_ok(motor_temp_reset(motor, mv(T0)));
	k_msleep(2);
	zassert_within(si(status().derate), 1.0, 1e-3);
}

ZTEST(motor_temp, test_reset)
{
	zassert_ok(motor_temp_reset(motor, mv(40.0)));
	zassert_within(c_of(status().winding_temp), 40.0, 0.01);
	zassert_within(c_of(status().ambient_temp), 40.0, 0.01);
	zassert_equal(motor_temp_reset(motor, mv(300.0)), -EINVAL);
	zassert_equal(motor_temp_reset(motor, mv(-100.0)), -EINVAL);
	if (MOTOR_NONFINITE) {
		zassert_equal(motor_temp_reset(motor, M_NAN), -EINVAL);
	}
	zassert_within(c_of(status().winding_temp), 40.0, 0.01);
}

ZTEST_SUITE(motor_temp, NULL, NULL, before, after, NULL);
