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
#include <pmsm/plant.h>
#include <pmsm/power_stage_sim.h>
#include <pmsm/motors/fit1036.h>

#include "common.h"

#if MOTOR_HFI

#define PI_D 3.14159265358979323846

/* Rotor to electrical angle th, with some Coulomb friction (a real rotor has it). */
static void rotor_at(double th)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(ps, &key);

	p->theta_e = th;
	p->t_fric = 0.005;
	power_stage_sim_unlock(ps, key);
}

/* Start at 0 and wait for RUN; returns the states seen on the way, as bits. */
static unsigned int start_zero(void)
{
	unsigned int seen = 0U;

	zassert_ok(motor_start(motor, 0.0f));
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
	zassert_within((double)st.pol_ratio, 1.09, 0.03, "ratio %f", (double)st.pol_ratio);
	zassert_false(st.pol_flipped);

	k_msleep(200);
	st = status();
	zassert_equal(st.state, FOC_STATE_RUN);
	zassert_equal((double)st.hfi_level, 1.0);
	zassert_equal((double)st.hfi_weight, 1.0);
	zassert_within(plant_get().wm, 0.0, 0.2, "wm %f", plant_get().wm);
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
	zassert_true(st.pol_flipped, "ratio %f", (double)st.pol_ratio);
	zassert_within((double)st.pol_ratio, 1.0 / 1.09, 0.03);

	/* Correct polarity: a positive target turns the rotor forwards. */
	zassert_ok(motor_set_speed(motor, 10.0f));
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
		zassert_ok(motor_set_speed(motor, steps[k].w));
		zassert_within((double)status().speed_target, (double)steps[k].w, 1e-4);
		k_msleep(500);

		struct motor_status st = status();

		zassert_equal(st.state, FOC_STATE_RUN, "step %zu", k);
		zassert_within(plant_get().wm, (double)steps[k].w,
			       0.05 * fabs((double)steps[k].w) + 0.5, "step %zu: wm %f", k,
			       plant_get().wm);
		zassert_within((double)st.speed, plant_get().wm, 1.0, "step %zu", k);
		zassert_equal((double)st.hfi_level, (double)steps[k].level, "step %zu", k);
		zassert_equal((double)st.hfi_weight, (double)steps[k].level, "step %zu", k);
	}
	zassert_equal(status().late, 0U);
}

/* Hardware break during the HF lock: FAULT, stop clears it, a new start works. */
ZTEST(motor_hfi, test_fault_during_lock)
{
	zassert_ok(motor_start(motor, 0.0f));
	zassert_true(wait_state(FOC_STATE_HF_LOCK, 20));
	power_stage_sim_brk(ps, true);
	zassert_true(wait_state(FOC_STATE_FAULT, 5));
	zassert_equal(status().faults, FOC_FAULT_EXT);
	power_stage_sim_brk(ps, false);
	zassert_equal(motor_start(motor, 0.0f), -EIO);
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
	zassert_within((double)status().speed_target, -50.0 * 6.28318530718 / 60.0, 1e-3);
	zassert_ok(run("motor speed 0"));
	zassert_within((double)status().speed_target, 0.0, 1e-6);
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
	for (size_t k = 0; k < n; k++) {
		zassert_equal((double)s[k].hf_w, 1.0, "sample %zu", k);
		/* Locked: the HF error is noise around 0 (a few degrees per sample). */
		zassert_true(fabsf(s[k].hf_eps) < 0.15f, "sample %zu: eps %f", k,
			     (double)s[k].hf_eps);
	}
}

ZTEST_SUITE(motor_hfi, NULL, NULL, motor_test_before, NULL, NULL);

#endif /* MOTOR_HFI */
