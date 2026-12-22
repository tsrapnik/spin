/*
 * SPDX-License-Identifier: MIT
 *
 * Helpers shared by the motor test suites.
 */

#ifndef TESTS_MOTOR_COMMON_H_
#define TESTS_MOTOR_COMMON_H_

#include <stdbool.h>
#include <zephyr/device.h>
#include <pmsm/motor.h>

#include "motor_si.h"
#include "sim_plant.h"

/*
 * The motor under test uses zero-speed = "hfi" (scenario pmsm.motor.hfi,
 * hfi.overlay): the align/I-f suites are left out, test_hfi.c runs.
 */
#define MOTOR_HFI DT_ENUM_IDX(DT_NODELABEL(motor0), zero_speed)

/* PWM periods per controller step (scenarios *.split: split.overlay). */
#define MOTOR_DIV DT_PROP(DT_NODELABEL(ps), control_divider)

extern const struct device *const motor;
extern const struct device *const ps;

/** \brief The motor's status; asserts that the read succeeds. */
struct motor_status status(void);

/** \brief Wait up to \p ms for \p state; returns whether it was reached. */
bool wait_state(enum foc_state state, unsigned int ms);

/** \brief ztest before-hook: motor stopped, no break, no offsets, rotor at rest. */
void motor_test_before(void *f);

#endif /* TESTS_MOTOR_COMMON_H_ */
