/*
 * SPDX-License-Identifier: MIT
 *
 * Per-cycle trace: arming, completion and contents while running.
 */

#include <zephyr/ztest.h>

#include "common.h"

/* align/I-f motor only (see MOTOR_HFI). */
#if !MOTOR_HFI

ZTEST(motor_trace, test_trace_running)
{
	const struct motor_trace_sample *s;
	size_t n;

	zassert_equal(motor_trace_start(motor, 0U), -EINVAL);
	zassert_ok(motor_start(motor, 50.0f));
	zassert_true(wait_state(FOC_STATE_RUN, 1000));
	k_msleep(300);

	/* 64 samples every 10 cycles at 20 kHz: 32 ms. */
	zassert_ok(motor_trace_start(motor, 10U));
	zassert_equal(motor_trace_read(motor, &s, &n), -EBUSY);
	k_msleep(50);
	zassert_ok(motor_trace_read(motor, &s, &n));
	zassert_equal(n, CONFIG_PMSM_MOTOR_TRACE_SAMPLES);

	double w_e = plant_get().wm * plant_get().pp;

	for (size_t k = 0; k < n; k++) {
		zassert_within((double)s[k].omega_f, w_e, 0.05 * w_e, "sample %zu: %f", k,
			       (double)s[k].omega_f);
		zassert_true(s[k].e_mag > 0.0f);
	}
}

ZTEST_SUITE(motor_trace, NULL, NULL, motor_test_before, NULL, NULL);

#endif /* !MOTOR_HFI */
