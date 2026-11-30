/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed-angle current hold: the foc_current loop with a commanded angle and
 * speed 0, in the power-stage callback. Used to align the rotor for the
 * encoder offset (Z1.1) and as the base for the HF-response measurement
 * (Z1.2).
 */

#include <math.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motors/fit1036.h>
#include <pmsm/power_stage.h>

#include "bench.h"

/* Same current-loop bandwidth as the motor binding's default. */
#define BW_CURRENT_HZ 500.0f
/* Hold limit and trip level, A (motor_basic runs with 0.8 A max, 2 A trip). */
#define I_HOLD_MAX    1.0f
#define I_TRIP        2.0f
/* Low-pass of the status averages per PWM period: about 10 ms at 20 kHz. */
#define AVG_K         0.005f

static const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));

/* Thread -> ISR. A torn update of theta/id across one period is harmless. */
static volatile float cmd_theta;
static volatile float cmd_id;
static atomic_t cmd_on;

/* ISR state. */
static struct foc_current cur;
static bool pwm_on;

/* ISR -> thread. */
static atomic_t trip;
static volatile struct drive_stat avg;

static void fault(const struct device *dev, uint32_t why)
{
	(void)atomic_cas(&trip, 0, (atomic_val_t)why);
	power_stage_disable(dev);
	pwm_on = false;
}

FOC_INLINE float lp(float y, float x)
{
	return y + AVG_K * (x - y);
}

/* Per PWM cycle, in interrupt context: no kernel calls. */
static void on_sample(const struct device *dev, const struct power_stage_sample *s, void *user)
{
	ARG_UNUSED(user);

	avg.vbus = lp(avg.vbus, s->vbus);
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		fault(dev, DRIVE_TRIP_BREAK);
	}
	if (atomic_get(&cmd_on) == 0 || atomic_get(&trip) != 0) {
		/* Every cycle: also resets the duty after a hardware break. */
		power_stage_disable(dev);
		pwm_on = false;
		foc_current_reset(&cur);
		avg.id = 0.0f;
		avg.iq = 0.0f;
		avg.vd = 0.0f;
		avg.vq = 0.0f;
		return;
	}

	float lim = I_TRIP;

	if (!(fabsf(s->ia) <= lim && fabsf(s->ib) <= lim && fabsf(s->ic) <= lim)) {
		fault(dev, DRIVE_TRIP_CURRENT);
		return;
	}

	struct foc_abc i = {.a = s->ia, .b = s->ib, .c = s->ic};
	struct foc_dq ref = {.d = cmd_id, .q = 0.0f};
	struct foc_abc duty = foc_current_step(&cur, i, s->vbus, cmd_theta, 0.0f, ref);

	avg.id = lp(avg.id, cur.i.d);
	avg.iq = lp(avg.iq, cur.i.q);
	avg.vd = lp(avg.vd, cur.v.d);
	avg.vq = lp(avg.vq, cur.v.q);

	power_stage_set_duty(dev, duty.a, duty.b, duty.c);
	if (!pwm_on) {
		pwm_on = power_stage_enable(dev) == 0;
		if (!pwm_on) {
			fault(dev, DRIVE_TRIP_ENABLE);
		}
	}
}

int drive_hold(float theta, float id)
{
	if (!isfinite(theta) || !isfinite(id)) {
		return -EINVAL;
	}
	if (atomic_get(&cmd_on) == 0) {
		int ret = power_stage_calibrate_offsets(ps);

		if (ret != 0) {
			return -EIO;
		}
	}
	cmd_theta = foc_wrap_pi(theta);
	cmd_id = foc_clampf(id, -I_HOLD_MAX, I_HOLD_MAX);
	atomic_set(&cmd_on, 1);
	return 0;
}

void drive_off(void)
{
	atomic_set(&cmd_on, 0);
	/* Let the callback switch off before a new hold may calibrate. */
	k_msleep(2);
	atomic_set(&trip, 0);
}

void drive_get(struct drive_stat *st)
{
	st->trip = (uint32_t)atomic_get(&trip);
	st->on = atomic_get(&cmd_on) != 0 && st->trip == 0U;
	st->id = avg.id;
	st->iq = avg.iq;
	st->vd = avg.vd;
	st->vq = avg.vq;
	st->vbus = avg.vbus;
}

int drive_init(void)
{
	if (!device_is_ready(ps)) {
		return -ENODEV;
	}

	const struct power_stage_info *info = power_stage_get_info(ps);

	foc_current_init(&cur, foc_gains_current(FIT1036_RS, FIT1036_LS, BW_CURRENT_HZ), info->ts,
			 info->max_duty, FOC_ADVANCE_PERIODS * info->ts);
	power_stage_disable(ps);
	return power_stage_register_cb(ps, on_sample, NULL);
}

static const char *const trip_name[] = {"none", "break", "current", "enable"};

/* drive hold <deg el> <mA> */
static int cmd_hold(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	float deg = strtof(argv[1], NULL);
	float ma = strtof(argv[2], NULL);
	int ret = drive_hold(deg * (FOC_PI_F / 180.0f), ma * 1e-3f);

	if (ret != 0) {
		shell_error(sh, "hold failed (%d)", ret);
	}
	return ret;
}

static int cmd_off(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	drive_off();
	return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	struct drive_stat st;

	drive_get(&st);
	shell_print(sh, "%s, trip %s, vbus %.2f V", st.on ? "on" : "off",
		    trip_name[MIN(st.trip, ARRAY_SIZE(trip_name) - 1U)], (double)st.vbus);
	shell_print(sh, "i_d %.3f A, i_q %.3f A, v_d %.3f V, v_q %.3f V", (double)st.id,
		    (double)st.iq, (double)st.vd, (double)st.vq);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	drive_cmds,
	SHELL_CMD_ARG(hold, NULL, "Hold a current on a fixed angle: <deg el> <mA>", cmd_hold, 3, 0),
	SHELL_CMD(off, NULL, "Bridge off, clear a fault", cmd_off),
	SHELL_CMD(status, NULL, "Current-loop averages (10 ms)", cmd_status), SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(drive, &drive_cmds, "Fixed-angle current hold", NULL);
