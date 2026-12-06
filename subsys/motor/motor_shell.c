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
 */

#define DT_DRV_COMPAT pmsm_motor

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motor.h>

/* rpm <-> rad/s. */
#define RPM (6.28318530718f / 60.0f)

/* Speed limit for the argument; far above any motor, keeps the float conversion exact. */
#define RPM_ARG_MAX 1000000L

/* Position limit for the argument, degrees: within FOC_SEQ_POS_MAX (~16000 turns). */
#define DEG_ARG_MAX 5000000L

/* Degrees <-> rad. */
#define DEG (3.14159265359f / 180.0f)

#define MOTOR_DEV(n) DEVICE_DT_INST_GET(n),

static const struct device *const motors[] = {DT_INST_FOREACH_STATUS_OKAY(MOTOR_DEV)};

BUILD_ASSERT(ARRAY_SIZE(motors) > 0, "no pmsm,motor instance");

/* The motor named \p name, the first one if NULL; prints the error. */
static const struct device *get_motor(const struct shell *sh, const char *name)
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

/* Parse a signed rpm argument into rad/s; prints the error. */
static int parse_rpm(const struct shell *sh, const char *arg, float *speed)
{
	int err = 0;
	long rpm = shell_strtol(arg, 10, &err);

	if (err != 0 || rpm < -RPM_ARG_MAX || rpm > RPM_ARG_MAX) {
		shell_error(sh, "%s: not a speed in rpm", arg);
		return -EINVAL;
	}
	*speed = (float)rpm * RPM;
	return 0;
}

static int cmd_start(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = get_motor(sh, argc > 2 ? argv[2] : NULL);
	float speed;

	if (dev == NULL || parse_rpm(sh, argv[1], &speed) != 0) {
		return -EINVAL;
	}

	int ret = motor_start(dev, speed);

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
	return ret;
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = get_motor(sh, argc > 1 ? argv[1] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}
	return motor_stop(dev);
}

static int cmd_speed(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = get_motor(sh, argc > 2 ? argv[2] : NULL);
	float speed;

	if (dev == NULL || parse_rpm(sh, argv[1], &speed) != 0) {
		return -EINVAL;
	}

	int ret = motor_set_speed(dev, speed);

	if (ret != 0) {
		shell_error(sh, "%s: set speed failed (%d)", dev->name, ret);
	}
	return ret;
}

/* pos <deg> [rpm] [device]: a third argument that is not a number names the device. */
static int cmd_pos(const struct shell *sh, size_t argc, char **argv)
{
	int err = 0;
	long deg = shell_strtol(argv[1], 10, &err);
	float speed = 0.0f;
	const char *name = NULL;

	if (err != 0 || deg < -DEG_ARG_MAX || deg > DEG_ARG_MAX) {
		shell_error(sh, "%s: not a position in degrees", argv[1]);
		return -EINVAL;
	}
	if (argc == 3) {
		(void)shell_strtol(argv[2], 10, &err);
	}
	if (argc == 3 && err != 0) {
		name = argv[2];
	} else if (argc > 2) {
		if (parse_rpm(sh, argv[2], &speed) != 0) {
			return -EINVAL;
		}
		/* A speed limit: the sign has no meaning. */
		speed = fabsf(speed);
		name = (argc > 3) ? argv[3] : NULL;
	}

	const struct device *dev = get_motor(sh, name);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_position(dev, (float)deg * DEG, speed);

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
		shell_error(sh, "%s: set position failed (%d)", dev->name, ret);
		break;
	}
	return ret;
}

/* Parse a whole number of Hz in [0, max]. */
static int parse_hz(const struct shell *sh, const char *arg, long max, float *hz)
{
	int err = 0;
	long v = shell_strtol(arg, 10, &err);

	if (err != 0 || v < 0 || v > max) {
		shell_error(sh, "%s: not a frequency in Hz (0..%ld)", arg, max);
		return -EINVAL;
	}
	*hz = (float)v;
	return 0;
}

/* filter <hz> [device]: the position loop's speed-feedback low-pass, 0 = off. */
static int cmd_filter(const struct shell *sh, size_t argc, char **argv)
{
	float hz;

	if (parse_hz(sh, argv[1], 100000, &hz) != 0) {
		return -EINVAL;
	}

	const struct device *dev = get_motor(sh, argc > 2 ? argv[2] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_speed_filter(dev, hz);

	if (ret == -ENOTSUP) {
		shell_error(sh, "%s: no position loop (needs zero-speed = \"hfi\")", dev->name);
	} else if (ret != 0) {
		shell_error(sh, "%s: set filter failed (%d)", dev->name, ret);
	}
	return ret;
}

/* observer <hz> <loop-hz> [device]: speed observer (torque mode) and the speed loop on it. */
static int cmd_observer(const struct shell *sh, size_t argc, char **argv)
{
	float hz, loop;

	if (parse_hz(sh, argv[1], 1000, &hz) != 0 || parse_hz(sh, argv[2], 1000, &loop) != 0) {
		return -EINVAL;
	}

	const struct device *dev = get_motor(sh, argc > 3 ? argv[3] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_observer(dev, hz);

	if (ret == 0) {
		ret = motor_set_observer_loop(dev, loop);
	}
	if (ret == -ENOTSUP) {
		shell_error(sh, "%s: no position loop (needs zero-speed = \"hfi\")", dev->name);
	} else if (ret != 0) {
		shell_error(sh, "%s: set observer failed (%d)", dev->name, ret);
	}
	return ret;
}

/* gains <speed-hz> <position-hz> [device]: loop bandwidths, position 0 = 0.8 * speed. */
static int cmd_gains(const struct shell *sh, size_t argc, char **argv)
{
	float speed, pos;

	if (parse_hz(sh, argv[1], 1000, &speed) != 0 || parse_hz(sh, argv[2], 1000, &pos) != 0) {
		return -EINVAL;
	}

	const struct device *dev = get_motor(sh, argc > 3 ? argv[3] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_gains(dev, speed, pos);

	if (ret != 0) {
		shell_error(sh, "%s: set gains failed (%d): speed > 0, position <= speed",
			    dev->name, ret);
	}
	return ret;
}

/* align [deg] [rpm] [device]: place the per-turn detent feedforward. */
static int cmd_align(const struct shell *sh, size_t argc, char **argv)
{
	long v[2] = {90, 3};
	const char *name = NULL;
	size_t nv = 0U;

	for (size_t i = 1; i < argc; i++) {
		int err = 0;
		long x = shell_strtol(argv[i], 10, &err);

		if (err == 0 && nv < 2U) {
			v[nv++] = x;
		} else if (i == argc - 1U) {
			name = argv[i];
		} else {
			shell_error(sh, "%s: not a number", argv[i]);
			return -EINVAL;
		}
	}

	const struct device *dev = get_motor(sh, name);

	if (dev == NULL) {
		return -EINVAL;
	}

	float corr = 0.0f;
	int ret = motor_align_detent(dev, (float)v[0] * DEG, (float)v[1] * RPM, &corr);

	if (ret >= 0) {
		shell_print(sh, "%s: per-turn detent placed, k %d, correlation %d %%", dev->name,
			    ret, (int)(100.0f * corr));
		return 0;
	}
	shell_error(sh,
		    "%s: align failed (%d): running with a position loop, detent-feedforward-mech "
		    "set, 0 < deg <= 360, 0 < rpm <= 30",
		    dev->name, ret);
	return ret;
}

static const char *state_name(enum foc_state s)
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

/*
 * \p x with \p decimals (0..4) decimals into \p buf, without float printf
 * support; "nan"/"inf" when out of range (i and vbus are raw measurements).
 */
static const char *fmt(char *buf, size_t size, float x, unsigned int decimals)
{
	static const int32_t scale[] = {1, 10, 100, 1000, 10000};
	float y = x * (float)scale[decimals];

	if (isnan(x)) {
		return "nan";
	}
	if (!(fabsf(y) < 2e9f)) {
		return x > 0.0f ? "inf" : "-inf";
	}

	int32_t v = (int32_t)roundf(y);
	uint32_t mag = v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
	const char *sign = v < 0 ? "-" : "";

	if (decimals == 0U) {
		snprintk(buf, size, "%s%u", sign, mag);
	} else {
		snprintk(buf, size, "%s%u.%0*u", sign, mag / (uint32_t)scale[decimals],
			 (int)decimals, mag % (uint32_t)scale[decimals]);
	}
	return buf;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = get_motor(sh, argc > 1 ? argv[1] : NULL);
	struct motor_status st;
	char b[4][32];

	if (dev == NULL) {
		return -EINVAL;
	}
	(void)motor_get_status(dev, &st);

	shell_print(sh, "%s: %s", dev->name, state_name(st.state));
	if (st.state == FOC_STATE_FAULT) {
		shell_print(sh, "  faults  0x%x%s%s%s%s%s%s", st.faults,
			    (st.faults & FOC_FAULT_OC) ? " over-current" : "",
			    (st.faults & FOC_FAULT_OV) ? " over-voltage" : "",
			    (st.faults & FOC_FAULT_UV) ? " under-voltage" : "",
			    (st.faults & FOC_FAULT_EXT) ? " break" : "",
			    (st.faults & FOC_FAULT_CFG) ? " config" : "",
			    (st.faults & FOC_FAULT_HFI) ? " polarity" : "");
	}
	shell_print(sh, "  speed   %s rpm (ref %s, target %s), pll %s",
		    fmt(b[0], sizeof(b[0]), st.speed / RPM, 1),
		    fmt(b[1], sizeof(b[1]), st.speed_ref / RPM, 1),
		    fmt(b[2], sizeof(b[2]), st.speed_target / RPM, 1),
		    fmt(b[3], sizeof(b[3]), st.speed_pll / RPM, 1));
	if (st.position_loop) {
		shell_print(sh, "  pos     %s deg (ref %s, target %s), %s mode",
			    fmt(b[0], sizeof(b[0]), st.position / DEG, 1),
			    fmt(b[1], sizeof(b[1]), st.position_ref / DEG, 1),
			    fmt(b[2], sizeof(b[2]), st.position_target / DEG, 1),
			    st.position_mode ? "position" : (st.torque_mode ? "torque" : "speed"));
	}
	shell_print(sh, "  i_dq    %s %s A", fmt(b[0], sizeof(b[0]), st.i.d, 3),
		    fmt(b[1], sizeof(b[1]), st.i.q, 3));
	shell_print(sh, "  v_dq    %s %s V", fmt(b[0], sizeof(b[0]), st.v.d, 2),
		    fmt(b[1], sizeof(b[1]), st.v.q, 2));
	shell_print(sh, "  vbus    %s V, emf %s V", fmt(b[0], sizeof(b[0]), st.vbus, 2),
		    fmt(b[1], sizeof(b[1]), st.emf, 2));
	if (st.hfi) {
		shell_print(sh, "  hfi     level %s, weight %s, polarity %s%s",
			    fmt(b[0], sizeof(b[0]), st.hfi_level, 2),
			    fmt(b[1], sizeof(b[1]), st.hfi_weight, 2),
			    fmt(b[2], sizeof(b[2]), st.pol_ratio, 3),
			    (st.pol_ratio <= 0.0f) ? " (not tested)"
			    : st.pol_flipped       ? " (flipped)"
						   : " (kept)");
	}
	if (st.excite || st.excite_faults != 0U) {
		shell_print(sh, "  excite  %s, axis %s deg el%s%s%s%s", st.excite ? "on" : "off",
			    fmt(b[0], sizeof(b[0]), st.excite_axis / DEG, 1),
			    (st.excite_faults & FOC_FAULT_OC) ? ", ended: over-current" : "",
			    (st.excite_faults & FOC_FAULT_OV) ? ", ended: over-voltage" : "",
			    (st.excite_faults & FOC_FAULT_UV) ? ", ended: under-voltage" : "",
			    (st.excite_faults & FOC_FAULT_EXT) ? ", ended: break" : "");
	}
	shell_print(sh, "  late    %u", st.late);
	return 0;
}

#if defined(CONFIG_PMSM_MOTOR_TRACE)
/* trace <div>: record and wait; trace dump: CSV of the last trace. */
static int cmd_trace(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = get_motor(sh, argc > 2 ? argv[2] : NULL);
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
		shell_print(sh, "omega,omega_f,e_mag,id,iq,hf_eps,hf_w");
		for (size_t k = 0; k < n; k++) {
			char b[7][32];

			shell_print(sh, "%s,%s,%s,%s,%s,%s,%s",
				    fmt(b[0], sizeof(b[0]), s[k].omega, 2),
				    fmt(b[1], sizeof(b[1]), s[k].omega_f, 2),
				    fmt(b[2], sizeof(b[2]), s[k].e_mag, 3),
				    fmt(b[3], sizeof(b[3]), s[k].id, 4),
				    fmt(b[4], sizeof(b[4]), s[k].iq, 4),
				    fmt(b[5], sizeof(b[5]), s[k].hf_eps, 3),
				    fmt(b[6], sizeof(b[6]), s[k].hf_w, 2));
		}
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
		      "Start towards a speed: start <rpm> [device]", cmd_start, 2, 1),
	SHELL_CMD_ARG(stop, &dsub_motor_name,
		      "Stop (coast) and clear a fault: stop [device]", cmd_stop, 1, 1),
	SHELL_CMD_ARG(speed, NULL,
		      "Change the target speed: speed <rpm> [device]", cmd_speed, 2, 1),
	SHELL_CMD_ARG(pos, NULL,
		      "Move to a position: pos <deg> [rpm] [device]", cmd_pos, 2, 2),
	SHELL_CMD_ARG(filter, NULL,
		      "Speed-feedback low-pass: filter <hz> (0 = off) [device]", cmd_filter, 2, 1),
	SHELL_CMD_ARG(observer, NULL,
		      "Speed observer: observer <hz> <loop-hz> [device] (loop: the speed loop on "
		      "it; 0 = off)",
		      cmd_observer, 3, 1),
	SHELL_CMD_ARG(gains, NULL,
		      "Loop bandwidths: gains <speed-hz> <position-hz> [device] (0 = 0.8 speed)",
		      cmd_gains, 3, 1),
	SHELL_CMD_ARG(align, NULL,
		      "Place the per-turn detent feedforward: align [deg] [rpm] [device] (90, 3)",
		      cmd_align, 1, 3),
	SHELL_CMD_ARG(status, &dsub_motor_name,
		      "Show state, speed, currents: status [device]", cmd_status, 1, 1),
	IF_ENABLED(CONFIG_PMSM_MOTOR_TRACE, (
	SHELL_CMD_ARG(trace, NULL,
		      "Record every n-th cycle, or print it: trace <n>|dump [device]",
		      cmd_trace, 2, 1),))
	SHELL_SUBCMD_SET_END);
/* clang-format on */

SHELL_CMD_REGISTER(motor, &sub_motor, "PMSM motor control (speeds in rpm)", NULL);
