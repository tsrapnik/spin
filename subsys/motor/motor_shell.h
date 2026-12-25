/*
 * SPDX-License-Identifier: MIT
 *
 * Internal interface of the motor shell: the generic part (motor_shell.c:
 * device lookup, command table, states, faults, error messages, trace
 * recording) and the numeric part of the FOC core built
 * (motor_shell_float.c: parsing and printing numbers).
 */

#ifndef PMSM_MOTOR_SHELL_H_
#define PMSM_MOTOR_SHELL_H_

#include <stddef.h>
#include <zephyr/device.h>
#include <zephyr/shell/shell.h>
#include <pmsm/motor.h>

/* Generic part. */

/** \brief The motor named \p name, the first one if NULL; prints the error. */
const struct device *motor_shell_dev(const struct shell *sh, const char *name);

/** \brief Name of controller state \p s. */
const char *motor_shell_state_name(enum foc_state s);

/** \brief Print the fault bits \p faults with their names, one line. */
void motor_shell_print_faults(const struct shell *sh, unsigned int faults);

/** \brief Print why motor_start() failed with \p ret (nothing for 0). */
void motor_shell_start_error(const struct shell *sh, const struct device *dev, int ret);

/**
 * \brief Print why a position-loop setter failed with \p ret (nothing for 0).
 *
 * \param what The command, as in "set <what> failed".
 */
void motor_shell_loop_error(const struct shell *sh, const struct device *dev, int ret,
			    const char *what);

/* Numeric part: command handlers with number arguments or output. */

int motor_cmd_start(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_speed(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_pos(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_filter(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_observer(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_gains(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_align(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_status(const struct shell *sh, size_t argc, char **argv);
int motor_cmd_temp(const struct shell *sh, size_t argc, char **argv);

/** \brief Print trace samples \p s[0..n) as CSV with a header line. */
void motor_shell_trace_dump(const struct shell *sh, const struct motor_trace_sample *s, size_t n);

#endif /* PMSM_MOTOR_SHELL_H_ */
