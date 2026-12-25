/*
 * SPDX-License-Identifier: MIT
 *
 * Motor shell, numeric part of the float build (CONFIG_PMSM_FOC_FLOAT):
 * the handlers that parse or print numbers (rpm and degrees <-> SI floats).
 * The command table and the generic part are in motor_shell.c.
 */

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motor.h>

#include "motor_shell.h"

/* rpm <-> rad/s. */
#define RPM (6.28318530718f / 60.0f)

/* Speed limit for the argument; far above any motor, keeps the float conversion exact. */
#define RPM_ARG_MAX 1000000L

/* Position limit for the argument, degrees: within FOC_SEQ_POS_MAX (~16000 turns). */
#define DEG_ARG_MAX 5000000L

/* Degrees <-> rad. */
#define DEG (3.14159265359f / 180.0f)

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

int motor_cmd_start(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = motor_shell_dev(sh, argc > 2 ? argv[2] : NULL);
	float speed;

	if (dev == NULL || parse_rpm(sh, argv[1], &speed) != 0) {
		return -EINVAL;
	}

	int ret = motor_start(dev, speed);

	motor_shell_start_error(sh, dev, ret);
	return ret;
}

int motor_cmd_speed(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = motor_shell_dev(sh, argc > 2 ? argv[2] : NULL);
	float speed;

	if (dev == NULL || parse_rpm(sh, argv[1], &speed) != 0) {
		return -EINVAL;
	}

	int ret = motor_set_speed(dev, speed);

	motor_shell_loop_error(sh, dev, ret, "speed");
	return ret;
}

/* pos <deg> [rpm] [device]: a third argument that is not a number names the device. */
int motor_cmd_pos(const struct shell *sh, size_t argc, char **argv)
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

	const struct device *dev = motor_shell_dev(sh, name);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_position(dev, (float)deg * DEG, speed);

	motor_shell_loop_error(sh, dev, ret, "position");
	return ret;
}

/* filter <hz> [device]: the position loop's speed-feedback low-pass, 0 = off. */
int motor_cmd_filter(const struct shell *sh, size_t argc, char **argv)
{
	float hz;

	if (parse_hz(sh, argv[1], 100000, &hz) != 0) {
		return -EINVAL;
	}

	const struct device *dev = motor_shell_dev(sh, argc > 2 ? argv[2] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_speed_filter(dev, hz);

	motor_shell_loop_error(sh, dev, ret, "filter");
	return ret;
}

/* observer <hz> <loop-hz> [device]: speed observer (torque mode) and the speed loop on it. */
int motor_cmd_observer(const struct shell *sh, size_t argc, char **argv)
{
	float hz, loop;

	if (parse_hz(sh, argv[1], 1000, &hz) != 0 || parse_hz(sh, argv[2], 1000, &loop) != 0) {
		return -EINVAL;
	}

	const struct device *dev = motor_shell_dev(sh, argc > 3 ? argv[3] : NULL);

	if (dev == NULL) {
		return -EINVAL;
	}

	int ret = motor_set_observer(dev, hz);

	if (ret == 0) {
		ret = motor_set_observer_loop(dev, loop);
	}
	motor_shell_loop_error(sh, dev, ret, "observer");
	return ret;
}

/* gains <speed-hz> <position-hz> [device]: loop bandwidths, position 0 = 0.8 * speed. */
int motor_cmd_gains(const struct shell *sh, size_t argc, char **argv)
{
	float speed, pos;

	if (parse_hz(sh, argv[1], 1000, &speed) != 0 || parse_hz(sh, argv[2], 1000, &pos) != 0) {
		return -EINVAL;
	}

	const struct device *dev = motor_shell_dev(sh, argc > 3 ? argv[3] : NULL);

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
int motor_cmd_align(const struct shell *sh, size_t argc, char **argv)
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

	const struct device *dev = motor_shell_dev(sh, name);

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

int motor_cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = motor_shell_dev(sh, argc > 1 ? argv[1] : NULL);
	struct motor_status st;
	char b[4][32];

	if (dev == NULL) {
		return -EINVAL;
	}
	(void)motor_get_status(dev, &st);

	shell_print(sh, "%s: %s", dev->name, motor_shell_state_name(st.state));
	if (st.state == FOC_STATE_FAULT) {
		motor_shell_print_faults(sh, st.faults);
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
	if (st.temp) {
		shell_print(sh, "  temp    winding %s C, R %s ohm, derate %s",
			    fmt(b[0], sizeof(b[0]), st.winding_temp, 1),
			    fmt(b[1], sizeof(b[1]), st.winding_resistance, 3),
			    fmt(b[2], sizeof(b[2]), st.derate, 2));
	}
	shell_print(sh, "  late    %u", st.late);
	return 0;
}

/*
 * temp [device] | temp reset <deg C> [device]: \p *reset is set and \p *c
 * holds the temperature for the second form; returns the device or NULL.
 */
static const struct device *temp_args(const struct shell *sh, size_t argc, char **argv, bool *reset,
				      long *c)
{
	*reset = argc > 1 && strcmp(argv[1], "reset") == 0;
	if (!*reset) {
		return motor_shell_dev(sh, argc > 1 ? argv[1] : NULL);
	}
	if (argc < 3) {
		shell_error(sh, "temp reset <deg C> [device]");
		return NULL;
	}

	int err = 0;

	*c = shell_strtol(argv[2], 10, &err);
	if (err != 0 || *c < -60 || *c > 250) {
		shell_error(sh, "%s: not a temperature in deg C (-60..250)", argv[2]);
		return NULL;
	}
	return motor_shell_dev(sh, argc > 3 ? argv[3] : NULL);
}

int motor_cmd_temp(const struct shell *sh, size_t argc, char **argv)
{
	struct motor_status st;
	bool reset;
	long c = 0;
	char b[4][32];
	const struct device *dev = temp_args(sh, argc, argv, &reset, &c);

	if (dev == NULL) {
		return -EINVAL;
	}
	if (reset) {
		int ret = motor_temp_reset(dev, (float)c);

		if (ret != 0) {
			shell_error(sh, "temp reset failed (%d)", ret);
		}
		return ret;
	}
	(void)motor_get_status(dev, &st);
	if (!st.temp) {
		shell_error(sh, "%s: no temperature estimate (settings rejected)", dev->name);
		return -ENOTSUP;
	}
	shell_print(sh, "%s: winding %s C (sigma %s K), ambient %s C", dev->name,
		    fmt(b[0], sizeof(b[0]), st.winding_temp, 1),
		    fmt(b[1], sizeof(b[1]), st.winding_temp_sigma, 1),
		    fmt(b[2], sizeof(b[2]), st.ambient_temp, 1));
	shell_print(sh, "  R %s ohm, flux %s of nominal, derate %s, %u blocks",
		    fmt(b[0], sizeof(b[0]), st.winding_resistance, 4),
		    fmt(b[1], sizeof(b[1]), st.flux_ratio, 3),
		    fmt(b[2], sizeof(b[2]), st.derate, 2), st.temp_updates);
	return 0;
}

void motor_shell_trace_dump(const struct shell *sh, const struct motor_trace_sample *s, size_t n)
{
	shell_print(sh, "omega,omega_f,e_mag,id,iq,hf_eps,hf_w");
	for (size_t k = 0; k < n; k++) {
		char b[7][32];

		shell_print(sh, "%s,%s,%s,%s,%s,%s,%s", fmt(b[0], sizeof(b[0]), s[k].omega, 2),
			    fmt(b[1], sizeof(b[1]), s[k].omega_f, 2),
			    fmt(b[2], sizeof(b[2]), s[k].e_mag, 3),
			    fmt(b[3], sizeof(b[3]), s[k].id, 4),
			    fmt(b[4], sizeof(b[4]), s[k].iq, 4),
			    fmt(b[5], sizeof(b[5]), s[k].hf_eps, 3),
			    fmt(b[6], sizeof(b[6]), s[k].hf_w, 2));
	}
}
