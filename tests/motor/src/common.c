/*
 * SPDX-License-Identifier: MIT
 *
 * Helpers shared by the motor test suites.
 */

#include <zephyr/ztest.h>

#include "common.h"

const struct device *const motor = DEVICE_DT_GET(DT_NODELABEL(motor0));
const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));

struct motor_status status(void)
{
	struct motor_status st;

	zassert_ok(motor_get_status(motor, &st));
	return st;
}

bool wait_state(enum foc_state state, unsigned int ms)
{
	for (unsigned int t = 0; t <= ms; t++) {
		if (status().state == state) {
			return true;
		}
		k_msleep(1);
	}
	return false;
}

void motor_test_before(void *f)
{
	ARG_UNUSED(f);
	zassert_true(device_is_ready(motor));
	zassert_ok(motor_stop(motor));
	zassert_true(wait_state(FOC_STATE_STOP, 5));
	k_msleep(2); /* Controller in STOP too. */
	sim_brk(false);
	sim_offset(0.0, 0.0, 0.0);
	sim_deferred_delay(0U);
	plant_reset();
}
