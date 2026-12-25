/*
 * SPDX-License-Identifier: MIT
 *
 * Shell commands for pmsm,motor devices:
 *
 *   motor start <rpm> [device]
 *   motor stop [device]
 *   motor speed <rpm> [device]
 *   motor pos <deg> [rpm] [device]               (zero-speed = "hfi")
 *   motor status [device]
 *   motor filter <hz> [device]                   (zero-speed = "hfi")
 *   motor observer <hz> <loop-hz> [device]       (zero-speed = "hfi")
 *   motor gains <speed-hz> <position-hz> [device]
 *   motor align [deg] [rpm] [device]             (zero-speed = "hfi")
 *   motor trace <div>|dump [device]              (CONFIG_PMSM_MOTOR_TRACE)
 *
 * Speeds are mechanical rpm, positions mechanical degrees (0 where the
 * closed loop began), the sign is the direction. Without a device name the
 * commands act on the first pmsm,motor instance.
 *
 * This file is the generic part: devices, the command table, states,
 * faults and error messages. The handlers that parse or print numbers are
 * in the numeric part of the FOC core built (motor_shell_float.c).
 */

#define DT_DRV_COMPAT pmsm_motor

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>
#include <pmsm/motor.h>

#include "motor_shell.h"

#define MOTOR_DEV(n) DEVICE_DT_INST_GET(n),

static const struct device *const motors[] = {DT_INST_FOREACH_STATUS_OKAY(MOTOR_DEV)};

BUILD_ASSERT(ARRAY_SIZE(motors) > 0, "no pmsm,motor instance");

const struct device *motor_shell_dev(const struct shell *sh, const char *name)
{
	const struct device *dev = NULL;

	if (name == NULL) {
		dev = motors[0];
	} else {
		for (size_t k = 0; k < ARRAY_SIZE(motors); k++) {
			if (strcmp(motors[k]->name, name) == 0) {
				dev = motors[k];
				break;
			}
		}
		if (dev == NULL) {
			shell_error(sh, "%s: no such motor", name);
			return NULL;
		}
	}
	if (!device_is_ready(dev)) {
		shell_error(sh, "%s: not ready", dev->name);
		return NULL;
	}
	return dev;
}

const char *motor_shell_state_name(enum foc_state s)
{
	switch (s) {
	case FOC_STATE_STOP:
		return "stop";
	case FOC_STATE_ALIGN:
		return "align";
	case FOC_STATE_IF:
		return "i/f";
	case FOC_STATE_RUN:
		return "run";
	case FOC_STATE_HF_LOCK:
		return "hf-lock";
	case FOC_STATE_POLARITY:
		return "polarity";
	case FOC_STATE_FAULT:
		return "fault";
	default:
		return "?";
	}
}

void motor_shell_print_faults(const struct shell *sh, unsigned int faults)
{
	shell_print(sh, "  faults  0x%x%s%s%s%s%s%s%s", faults,
		    (faults & FOC_FAULT_OC) ? " over-current" : "",
		    (faults & FOC_FAULT_OV) ? " over-voltage" : "",
		    (faults & FOC_FAULT_UV) ? " under-voltage" : "",
		    (faults & FOC_FAULT_EXT) ? " break" : "",
		    (faults & FOC_FAULT_CFG) ? " config" : "",
		    (faults & FOC_FAULT_HFI) ? " polarity" : "",
		    (faults & FOC_FAULT_LATE) ? " late" : "");
}

void motor_shell_start_error(const struct shell *sh, const struct device *dev, int ret)
{
	switch (ret) {
	case 0:
		break;
	case -EALREADY:
		shell_error(sh, "%s: already running (use speed)", dev->name);
		break;
	case -EIO:
		shell_error(sh, "%s: in fault (stop clears it)", dev->name);
		break;
	case -EBUSY:
		shell_error(sh, "%s: still stopping, retry", dev->name);
		break;
	case -ERANGE:
		shell_error(sh, "%s: current-sense offset calibration failed", dev->name);
		break;
	default:
		shell_error(sh, "%s: start failed (%d)", dev->name, ret);
		break;
	}
}

void motor_shell_loop_error(const struct shell *sh, const struct device *dev, int ret,
			    const char *what)
{
	switch (ret) {
	case 0:
		break;
	case -ENOTSUP:
		shell_error(sh, "%s: no position loop (needs zero-speed = \"hfi\")", dev->name);
		break;
	case -EAGAIN:
		shell_error(sh, "%s: not running (start first; stop clears a fault)", dev->name);
		break;
	default:
		shell_error(sh, "%s: set %s failed (%d)", dev->name, what, ret);
		break;
	}
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = motor_shell_dev(sh, argc > 1 ? argv[1] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}
	return motor_stop(dev);
}

#if defined(CONFIG_PMSM_MOTOR_TRACE)
/* trace <div>: record and wait; trace dump: CSV of the last trace. */
static int cmd_trace(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = motor_shell_dev(sh, argc > 2 ? argv[2] : NULL);
	const struct motor_trace_sample *s;
	size_t n;
	int ret;

	if (dev == NULL) {
		return -ENODEV;
	}
	if (strcmp(argv[1], "dump") == 0) {
		ret = motor_trace_read(dev, &s, &n);
		if (ret != 0) {
			shell_error(sh, "%s: no complete trace (%d)", dev->name, ret);
			return ret;
		}
		motor_shell_trace_dump(sh, s, n);
		return 0;
	}

	char *end;
	long div = strtol(argv[1], &end, 10);

	if (*end != '\0' || div < 1 || div > 1000) {
		shell_error(sh, "%s: not a divider 1..1000 (or dump)", argv[1]);
		return -EINVAL;
	}
	ret = motor_trace_start(dev, (unsigned int)div);
	for (int t = 0; ret == 0 && t < 10000; t++) {
		k_msleep(1);
		ret = motor_trace_read(dev, &s, &n);
		if (ret == -EBUSY) {
			ret = 0;
			continue;
		}
		if (ret == 0) {
			shell_print(sh, "%s: %zu samples every %ld cycles at %p (%zu bytes each)",
				    dev->name, n, div, (const void *)s, sizeof(*s));
			return 0;
		}
	}
	shell_error(sh, "%s: trace failed (%d)", dev->name, ret == 0 ? -ETIMEDOUT : ret);
	return ret == 0 ? -ETIMEDOUT : ret;
}
#endif

/* Device names for completion; only motors. */
static void motor_name_get(size_t idx, struct shell_static_entry *entry)
{
	entry->syntax = idx < ARRAY_SIZE(motors) ? motors[idx]->name : NULL;
	entry->handler = NULL;
	entry->help = NULL;
	entry->subcmd = NULL;
}

SHELL_DYNAMIC_CMD_CREATE(dsub_motor_name, motor_name_get);

/* clang-format off */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_motor,
	SHELL_CMD_ARG(start, NULL,
		      "Start towards a speed: start <rpm> [device]", motor_cmd_start, 2, 1),
	SHELL_CMD_ARG(stop, &dsub_motor_name,
		      "Stop (coast) and clear a fault: stop [device]", cmd_stop, 1, 1),
	SHELL_CMD_ARG(speed, NULL,
		      "Change the target speed: speed <rpm> [device]", motor_cmd_speed, 2, 1),
	SHELL_CMD_ARG(pos, NULL,
		      "Move to a position: pos <deg> [rpm] [device]", motor_cmd_pos, 2, 2),
	SHELL_CMD_ARG(filter, NULL,
		      "Speed-feedback low-pass: filter <hz> (0 = off) [device]", motor_cmd_filter,
		      2, 1),
	SHELL_CMD_ARG(observer, NULL,
		      "Speed observer: observer <hz> <loop-hz> [device] (loop: the speed loop on "
		      "it; 0 = off)",
		      motor_cmd_observer, 3, 1),
	SHELL_CMD_ARG(gains, NULL,
		      "Loop bandwidths: gains <speed-hz> <position-hz> [device] (0 = 0.8 speed)",
		      motor_cmd_gains, 3, 1),
	SHELL_CMD_ARG(align, NULL,
		      "Place the per-turn detent feedforward: align [deg] [rpm] [device] (90, 3)",
		      motor_cmd_align, 1, 3),
	SHELL_CMD_ARG(status, &dsub_motor_name,
		      "Show state, speed, currents: status [device]", motor_cmd_status, 1, 1),
	IF_ENABLED(CONFIG_PMSM_MOTOR_TEMP, (
	SHELL_CMD_ARG(temp, NULL,
		      "Winding temperature: temp [device], or restart soaked at a room "
		      "temperature: temp reset <deg C> [device]",
		      motor_cmd_temp, 1, 3),))
	IF_ENABLED(CONFIG_PMSM_MOTOR_TRACE, (
	SHELL_CMD_ARG(trace, NULL,
		      "Record every n-th cycle, or print it: trace <n>|dump [device]",
		      cmd_trace, 2, 1),))
	SHELL_SUBCMD_SET_END);
/* clang-format on */

SHELL_CMD_REGISTER(motor, &sub_motor, "PMSM motor control (speeds in rpm)", NULL);
