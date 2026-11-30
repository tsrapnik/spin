/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed-angle current loop with optional square-wave HF injection, in the
 * power-stage callback: d/q current PIs at a commanded angle and speed 0
 * (the align for the encoder offset, Z1.1), plus +-V_h along a commanded
 * axis, alternating every PWM period, and the accumulated HF response
 * (Z1.2).
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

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
/* drive_ramp(): largest angle step, rad el, every RAMP_MS. */
#define RAMP_MAX      (3.0f * FOC_PI_F / 180.0f)
#define RAMP_MS       2
/* Largest injection amplitude, V. */
#define VH_MAX        8.0f

static const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));

/* Thread -> ISR. A torn update across one period is harmless here. */
static volatile float cmd_theta; /* Current-loop angle, rad el. */
static volatile float cmd_id;
static volatile float cmd_iq;
static volatile float cmd_theta_h; /* Injection axis, rad el. */
static volatile float cmd_vh;      /* Injection amplitude, V; 0 = off. */
static atomic_t cmd_on;

/* ISR state. */
static struct foc_pi pi_d;
static struct foc_pi pi_q;
static float max_duty;
static unsigned int delay; /* duty_delay of the power stage. */
static bool pwm_on;
static bool have_prev;
static struct foc_ab i_prev;
/* Per cycle, bit 0 = the last one: injection sign written (1 = positive), injection on. */
static uint32_t sign_hist;
static uint32_t inj_hist;

/* ISR -> thread. */
static atomic_t trip;
static volatile struct drive_stat avg;

/* HF sums, armed by the thread (acc_left > 0), filled by the ISR. */
static atomic_t acc_left;
static struct drive_hf acc;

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

static void off_state(void)
{
	foc_pi_reset(&pi_d, 0.0f);
	foc_pi_reset(&pi_q, 0.0f);
	have_prev = false;
	sign_hist = 0U;
	inj_hist = 0U;
	avg.id = 0.0f;
	avg.iq = 0.0f;
	avg.vd = 0.0f;
	avg.vq = 0.0f;
}

/* Add one period's HF response to the sums, if armed. */
static void accumulate(struct foc_ab i, struct foc_ab i_f)
{
	if (!have_prev || ((inj_hist >> delay) & 1U) == 0U || atomic_get(&acc_left) <= 0) {
		return;
	}

	float sgn = ((sign_hist >> delay) & 1U) != 0U ? 1.0f : -1.0f;
	float da = sgn * (i.alpha - i_prev.alpha);
	float db = sgn * (i.beta - i_prev.beta);
	struct foc_dq f = foc_park(i_f, foc_sincos(cmd_theta));

	acc.n++;
	acc.sa += da;
	acc.sb += db;
	acc.saa += da * da;
	acc.sbb += db * db;
	acc.sab += da * db;
	acc.id += f.d;
	acc.iq += f.q;
	atomic_dec(&acc_left);
}

/*
 * Per PWM cycle, in interrupt context: no kernel calls.
 *
 * With injection (cmd_vh > 0) the PIs see the mean of the last two samples
 * (the fundamental), and the HF response of the period that ended at this
 * sample is the sample difference times the sign of the voltage applied
 * in that period: the sign written delay + 1 cycles ago (bit \p delay of
 * the history before this cycle's write).
 */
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
		off_state();
		return;
	}

	float lim = I_TRIP;

	if (!(fabsf(s->ia) <= lim && fabsf(s->ib) <= lim && fabsf(s->ic) <= lim)) {
		fault(dev, DRIVE_TRIP_CURRENT);
		return;
	}

	struct foc_ab i = foc_clarke((struct foc_abc){.a = s->ia, .b = s->ib, .c = s->ic});
	float vh = cmd_vh;
	struct foc_ab i_f = i;

	if (have_prev && vh > 0.0f) {
		i_f.alpha = 0.5f * (i.alpha + i_prev.alpha);
		i_f.beta = 0.5f * (i.beta + i_prev.beta);
	}
	accumulate(i, i_f);
	i_prev = i;
	have_prev = true;

	/* Current loop on the fundamental, voltage limit reduced by the injection. */
	struct foc_sincos sc = foc_sincos(cmd_theta);
	struct foc_dq i_dq = foc_park(i_f, sc);
	float vmax = fmaxf(foc_svpwm_vmax(s->vbus, max_duty) - vh, 0.0f);
	float vd = foc_pi_step(&pi_d, cmd_id - i_dq.d, -vmax, vmax);
	float qlim = foc_q_limit(vd, vmax);
	float vq = foc_pi_step(&pi_q, cmd_iq - i_dq.q, -qlim, qlim);
	struct foc_ab v = foc_inv_park((struct foc_dq){.d = vd, .q = vq}, sc);

	/* This cycle's injection sign: opposite of the last one written. */
	bool pos = (sign_hist & 1U) == 0U;

	if (vh > 0.0f) {
		struct foc_sincos sh = foc_sincos(cmd_theta_h);
		float u = pos ? vh : -vh;

		v.alpha += u * sh.cos;
		v.beta += u * sh.sin;
	}
	sign_hist = (sign_hist << 1) | (pos ? 1U : 0U);
	inj_hist = (inj_hist << 1) | (vh > 0.0f ? 1U : 0U);

	avg.id = lp(avg.id, i_dq.d);
	avg.iq = lp(avg.iq, i_dq.q);
	avg.vd = lp(avg.vd, vd);
	avg.vq = lp(avg.vq, vq);

	struct foc_abc duty = foc_svpwm(v, s->vbus, max_duty);

	power_stage_set_duty(dev, duty.a, duty.b, duty.c);
	if (!pwm_on) {
		pwm_on = power_stage_enable(dev) == 0;
		if (!pwm_on) {
			fault(dev, DRIVE_TRIP_ENABLE);
		}
	}
}

int drive_set(const struct drive_cmd *c)
{
	if (!isfinite(c->theta) || !isfinite(c->id) || !isfinite(c->iq) || !isfinite(c->theta_h) ||
	    !isfinite(c->vh)) {
		return -EINVAL;
	}
	if (atomic_get(&cmd_on) == 0) {
		int ret = power_stage_calibrate_offsets(ps);

		if (ret != 0) {
			return -EIO;
		}
	}
	cmd_theta = foc_wrap_pi(c->theta);
	cmd_id = foc_clampf(c->id, -I_HOLD_MAX, I_HOLD_MAX);
	cmd_iq = foc_clampf(c->iq, -I_HOLD_MAX, I_HOLD_MAX);
	cmd_theta_h = foc_wrap_pi(c->theta_h);
	cmd_vh = foc_clampf(c->vh, 0.0f, VH_MAX);
	atomic_set(&cmd_on, 1);
	return 0;
}

int drive_hold(float theta, float id)
{
	struct drive_cmd c = {.theta = theta, .id = id};

	return drive_set(&c);
}

int drive_ramp(float *theta, float to, float id)
{
	unsigned int steps = (unsigned int)ceilf(fabsf(to - *theta) / RAMP_MAX);
	float from = *theta;
	int ret = 0;

	for (unsigned int k = 1; k <= steps && ret == 0; k++) {
		ret = drive_hold(from + (to - from) * (float)k / (float)steps, id);
		k_msleep(RAMP_MS);
	}
	*theta = to;
	return ret;
}

int drive_hf_measure(unsigned int periods, struct drive_hf *hf)
{
	struct drive_stat st;
	/* Twice the nominal time plus a margin. */
	int64_t deadline =
		k_uptime_get() + 20 + (int64_t)(2.0f * (float)periods * drive_ts() * 1e3f);

	memset(&acc, 0, sizeof(acc));
	atomic_set(&acc_left, (atomic_val_t)periods);
	while (atomic_get(&acc_left) > 0) {
		drive_get(&st);
		if (!st.on || k_uptime_get() > deadline) {
			atomic_set(&acc_left, 0);
			return st.on ? -ETIMEDOUT : -EIO;
		}
		k_msleep(1);
	}
	*hf = acc;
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

float drive_ts(void)
{
	return power_stage_get_info(ps)->ts;
}

int drive_init(void)
{
	if (!device_is_ready(ps)) {
		return -ENODEV;
	}

	const struct power_stage_info *info = power_stage_get_info(ps);
	struct foc_pi_gains g = foc_gains_current(FIT1036_RS, FIT1036_LS, BW_CURRENT_HZ);

	foc_pi_init(&pi_d, g, info->ts);
	foc_pi_init(&pi_q, g, info->ts);
	max_duty = info->max_duty;
	delay = info->duty_delay;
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
