/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device with zero-speed = "hfi" (scenario pmsm.motor.hfi): start
 * through HF lock and polarity, hold at 0, reversal through zero and the
 * blend region, a fault during the HF lock, status, shell and trace.
 */

#include <errno.h>
#include <math.h>
#include <string.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_dummy.h>
#include <zephyr/ztest.h>
#include <pmsm/motor.h>
#include <pmsm/motors/fit1036.h>

#include "common.h"

#if MOTOR_HFI

#define PI_D 3.14159265358979323846

/* Rotor to electrical angle th, with some Coulomb friction (a real rotor has it). */
static void rotor_at(double th)
{
	plant_rotor_at(th, 0.005);
}

/* Start at 0 and wait for RUN; returns the states seen on the way, as bits. */
static unsigned int start_zero(void)
{
	unsigned int seen = 0U;

	zassert_ok(motor_start(motor, 0));
	for (int t = 0; t < 500; t++) {
		enum foc_state s = status().state;

		seen |= 1U << s;
		if (s == FOC_STATE_RUN || s == FOC_STATE_FAULT) {
			break;
		}
		k_msleep(1);
	}
	return seen;
}

static double wrap(double x)
{
	return x - 2.0 * PI_D * round(x / (2.0 * PI_D));
}

ZTEST(motor_hfi, test_start_hold)
{
	rotor_at(0.3);

	unsigned int seen = start_zero();
	struct motor_status st = status();

	zassert_equal(st.state, FOC_STATE_RUN, "state %d faults 0x%x", st.state, st.faults);
	zassert_true((seen & (1U << FOC_STATE_HF_LOCK)) && (seen & (1U << FOC_STATE_POLARITY)),
		     "states 0x%x", seen);
	zassert_false(seen & ((1U << FOC_STATE_ALIGN) | (1U << FOC_STATE_IF)));
	zassert_true(st.hfi);
	/* PLL starts at 0, rotor at +17 deg: no flip, about the bench ratio. */
	zassert_within(si(st.pol_ratio), 1.09, 0.03, "ratio %f", si(st.pol_ratio));
	zassert_false(st.pol_flipped);

	k_msleep(200);
	st = status();
	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_equal(si(st.hfi_level), 1.0);
	zassert_equal(si(st.hfi_weight), 1.0);
	/*
	 * Held: the HF noise jitters the speed by a few 0.1 rad/s with zero
	 * mean (rms 0.15 in the sim; split cycle 0.21, sqrt(3) the HF noise).
	 */
	double sq = 0.0;

	for (int t = 0; t < 20; t++) {
		double w = plant_get().wm;

		sq += w * w;
		k_msleep(10);
	}
	zassert_true(sqrt(sq / 20.0) < ((MOTOR_DIV > 1) ? 0.3 : 0.2), "wm rms %d mrad/s",
		     (int)(sqrt(sq / 20.0) * 1000.0));
	zassert_true(fabs(wrap(plant_get().theta_e - 0.3)) < 5.0 * PI_D / 180.0 * FIT1036_PP,
		     "rotor moved to %f", plant_get().theta_e);
}

/* Rotor 160 deg from where the PLL starts: locks on -d, the test flips. */
ZTEST(motor_hfi, test_start_flipped)
{
	rotor_at(2.8);
	start_zero();

	struct motor_status st = status();

	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_true(st.pol_flipped, "ratio %f", si(st.pol_ratio));
	zassert_within(si(st.pol_ratio), 1.0 / 1.09, 0.03);

	/* Correct polarity: a positive target turns the rotor forwards. */
	zassert_ok(motor_set_speed(motor, mv(10.0)));
	k_msleep(400);
	zassert_within(plant_get().wm, 10.0, 0.8, "wm %f", plant_get().wm);
}

/* +-5 rad/s (48 rpm, below hfi-blend-low) through zero, +-60 (above hfi-off), back to 0. */
ZTEST(motor_hfi, test_reversal_and_blend)
{
	const struct {
		float w;
		float level; /* Expected injection level after settling. */
	} steps[] = {{5.0f, 1.0f}, {-5.0f, 1.0f}, {60.0f, 0.0f}, {-60.0f, 0.0f}, {0.0f, 1.0f}};

	rotor_at(-1.0);
	start_zero();
	zassert_equal(status().state, FOC_STATE_RUN);
	for (size_t k = 0; k < ARRAY_SIZE(steps); k++) {
		zassert_ok(motor_set_speed(motor, mv(steps[k].w)));
		zassert_within(si(status().speed_target), (double)steps[k].w, 1e-4 + M_TOL);
		k_msleep(500);

		struct motor_status st = status();

		zassert_equal(st.state, FOC_STATE_RUN, "step %zu", k);
		zassert_within(plant_get().wm, (double)steps[k].w,
			       0.05 * fabs((double)steps[k].w) + 0.5, "step %zu: wm %f", k,
			       plant_get().wm);
		/*
		 * Reported speed against the rotor: over 0.2 s, not one snapshot. In
		 * the HF region the speed jitters with the HF noise: rms 0.42..0.49
		 * rad/s unsplit, 0.56..0.65 split (sqrt(3) the HF noise), mean
		 * within 0.08 in both.
		 */
		double e_sum = 0.0, e_sq = 0.0;

		for (int t = 0; t < 20; t++) {
			double e = si(status().speed) - plant_get().wm;

			e_sum += e;
			e_sq += e * e;
			k_msleep(10);
		}
		zassert_within(e_sum / 20.0, 0.0, 0.3, "step %zu: speed err mean %f", k,
			       e_sum / 20.0);
		zassert_true(sqrt(e_sq / 20.0) < 1.0, "step %zu: speed err rms %f", k,
			     sqrt(e_sq / 20.0));
		st = status();
		zassert_equal(si(st.hfi_level), (double)steps[k].level, "step %zu", k);
		zassert_equal(si(st.hfi_weight), (double)steps[k].level, "step %zu", k);
	}
	zassert_equal(status().late, 0U);
}

/* Hardware break during the HF lock: FAULT, stop clears it, a new start works. */
ZTEST(motor_hfi, test_fault_during_lock)
{
	zassert_ok(motor_start(motor, 0));
	zassert_true(wait_state(FOC_STATE_HF_LOCK, 20));
	sim_brk(true);
	zassert_true(wait_state(FOC_STATE_FAULT, 5));
	zassert_equal(status().faults, FOC_FAULT_EXT);
	sim_brk(false);
	zassert_equal(motor_start(motor, 0), -EIO);
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 5));
	k_msleep(2);
	start_zero();
	zassert_equal(status().state, FOC_STATE_RUN);
}

static const char *out;

static int run(const char *cmd)
{
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t len;

	shell_backend_dummy_clear_output(sh);
	int ret = shell_execute_cmd(sh, cmd);

	out = shell_backend_dummy_get_output(sh, &len);
	return ret;
}

static void zassert_out(const char *s)
{
	zassert_not_null(strstr(out, s), "'%s' not in:\n%s", s, out);
}

ZTEST(motor_hfi, test_shell)
{
	const struct shell *sh = shell_backend_dummy_get_ptr();

	for (int t = 0; t < 1000 && sh->ctx->state != SHELL_STATE_ACTIVE; t++) {
		k_msleep(1);
	}
	zassert_ok(run("motor status"));
	zassert_out("motor: stop");
	/* The polarity line keeps the last test's result (earlier tests may have run). */
	zassert_out("hfi     level 0.00, weight 0.00, polarity ");

	rotor_at(0.3);
	zassert_ok(run("motor start 0"));
	zassert_true(wait_state(FOC_STATE_HF_LOCK, 20));
	zassert_ok(run("motor status"));
	zassert_out("motor: hf-lock");
	zassert_true(wait_state(FOC_STATE_POLARITY, 100));
	zassert_ok(run("motor status"));
	zassert_out("motor: polarity");
	zassert_true(wait_state(FOC_STATE_RUN, 100));
	k_msleep(50);
	zassert_ok(run("motor status"));
	zassert_out("motor: run");
	zassert_out("hfi     level 1.00, weight 1.00, polarity 1.0");
	zassert_out("(kept)");
	/* Negative and zero targets are accepted. */
	zassert_ok(run("motor speed -50"));
	zassert_within(si(status().speed_target), -50.0 * 6.28318530718 / 60.0, 1e-3 + M_TOL);
	zassert_ok(run("motor speed 0"));
	zassert_within(si(status().speed_target), 0.0, 1e-6 + M_TOL);
}

ZTEST(motor_hfi, test_trace_at_standstill)
{
	const struct motor_trace_sample *s;
	size_t n;

	rotor_at(0.3);
	start_zero();
	k_msleep(100);
	zassert_ok(motor_trace_start(motor, 10U));
	k_msleep(50);
	zassert_ok(motor_trace_read(motor, &s, &n));
	double sum = 0.0, sq = 0.0, mx = 0.0;

	for (size_t k = 0; k < n; k++) {
		double e = si(s[k].hf_eps);

		zassert_equal(si(s[k].hf_w), 1.0, "sample %zu", k);
		sum += e;
		sq += e * e;
		mx = fmax(mx, fabs(e));
	}
	/*
	 * Locked: the HF error is noise around 0 (a few degrees per sample):
	 * rms 0.042 in the sim. Split cycle at 40 kHz: the same signal per
	 * window from 2 i1 - i0 - i2 instead of i1 - i0, sqrt(3) the noise
	 * (0.071).
	 */
	double k_n = (MOTOR_DIV > 1) ? 1.732 : 1.0;

	zassert_within(sum / (double)n, 0.0, 0.02, "eps mean %f", sum / (double)n);
	zassert_true(sqrt(sq / (double)n) < 0.06 * k_n, "eps rms %f", sqrt(sq / (double)n));
	zassert_true(mx < ((MOTOR_DIV > 1) ? 0.35 : 0.15), "eps max %f", mx);
}

ZTEST_SUITE(motor_hfi, NULL, NULL, motor_test_before, NULL, NULL);

#endif /* MOTOR_HFI */
