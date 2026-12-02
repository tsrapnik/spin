/*
 * SPDX-License-Identifier: MIT
 *
 * Zero-speed drive on the bench (v2, Z5): the library's foc_cycle (in the
 * power-stage callback, taking it over from drive.c while active) and
 * foc_seq (1 kHz thread here) with HF injection, settings as the pmsm,motor
 * defaults for the FIT1036 (samples/motor_basic limits). The encoder is
 * only read for comparison, never fed in.
 *
 * "zs pol <n>" is the Z5.1 test: n start positions spread over one
 * mechanical turn (held with current, then released into the nearest
 * detent), at each an HFI start from standstill; PLL angle and polarity
 * against the encoder, rotor motion before RUN.
 *
 * v3 (P4.1), position loop as samples/motor_basic (20 Hz over a 25 Hz
 * speed loop, measured inertia, 30 deg lag): "zs pos", "zs hold" (push by hand, it returns),
 * "zs rep" (repeatability), "zs step" (overshoot, settling), "zs slow"
 * (lag behind the ideal ramp at low speed). Positions against the raw
 * encoder counts, unwrapped while sampling every <= 10 ms.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <pmsm/foc.h>
#include <pmsm/motors/fit1036.h>
#include <pmsm/power_stage.h>

#include "bench.h"

#define RPM     (FOC_2PI_F / 60.0f)
#define RPM_E   (RPM * (float)FIT1036_PP)
#define RAD2DEG (180.0f / FOC_PI_F)

static const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));

/* Touch probe periods ("cm every") only below this averaged speed, rpm. */
#define CM_PROBE_RPM 20.0f
/* Averaged PLL speed of the last cycle (ISR). */
static float omega_last;

/* As the pmsm,motor defaults with samples/motor_basic's limits (24 V, 0.8 A, 2 A trip). */
static struct foc_cycle_cfg cycle_cfg = {
	.rs = FIT1036_RS,
	.ls = FIT1036_LS,
	.bw_current_hz = 500.0f,
	.bw_obs_hz = 2000.0f,
	.bw_pll_hz = 150.0f,
	.bw_omega_hz = 0.0f,
	.omega_avg_angle = FOC_PI_F / 3.0f,
	.w_max = 2.0f * 1000.0f * RPM_E,
	.e_min = 0.1f,
	.i_trip = 2.0f,
	.vbus_min = 20.0f,
	.vbus_max = 30.0f,
	.hfi_vh = 1.5f,
	.hfi_ks = (FIT1036_LQ - FIT1036_LD) / (FIT1036_LQ + FIT1036_LD),
	.hfi_w_lo = 90.0f * RPM_E,
	.hfi_w_hi = 180.0f * RPM_E,
	.hfi_w_off = 260.0f * RPM_E,
	.hfi_t_fade = 0.02f,
	.hfi_psi = FIT1036_PSI,
};

static struct foc_seq_cfg seq_cfg = {
	.ts = 1e-3f,
	.pole_pairs = FIT1036_PP,
	.j = FIT1036_J,
	.psi = FIT1036_PSI,
	.bw_speed_hz = 25.0f,
	.i_max = 0.8f,
	.i_start = 0.5f,
	.t_align = 0.1f,
	.accel_start = 3000.0f * RPM,
	.w_handover = 290.0f * RPM,
	.accel = 5000.0f * RPM,
	.w_max = 1000.0f * RPM,
	.hfi = 1U,
	.t_lock = 0.05f,
	.i_pol = 0.5f,
	.t_pol_ramp = 0.003f,
	.t_pol_meas = 0.005f,
	.bw_pos_hz = 20.0f,
	.lag = 30.0f * (FOC_PI_F / 180.0f),
};

/* Single-writer double buffers, as in subsys/motor/motor.c. */
static struct foc_cmd cmd_b[2];
static atomic_t cmd_n;
static struct foc_status st_b[2];
static atomic_t st_n;

static struct foc_cycle cyc; /* ISR only (while active). */
static bool pwm_on;
static atomic_t active;

static K_MUTEX_DEFINE(lock); /* seq and the API. */
/* Detent identification (zs detent): the thread fits i_q against the PLL angle while set. */
static atomic_t fit_on;
static struct foc_harm_fit fit; /* thread only while fit_on */
/* Torque test (zs inertia): the thread sends i_q = tq_ma instead of the sequencer's. */
static atomic_t tq_on;
static atomic_t tq_ma;
static struct foc_seq seq;
static struct foc_status st; /* Latest status seen by the thread. */

static void status_read(struct foc_status *out)
{
	atomic_val_t n1, n2;

	do {
		n1 = atomic_get(&st_n);
		*out = st_b[n1 & 1];
		n2 = atomic_get(&st_n);
	} while ((unsigned long)n2 - (unsigned long)n1 >= 2U);
}

static void cmd_publish(const struct foc_cmd *c)
{
	cmd_b[(atomic_get(&cmd_n) + 1) & 1] = *c;
	atomic_inc(&cmd_n);
}

static bool is_on(enum foc_state s)
{
	return s != FOC_STATE_STOP && s != FOC_STATE_FAULT;
}

bool zs_active(void)
{
	return atomic_get(&active) != 0;
}

void zs_isr(const struct device *dev, const struct power_stage_sample *s)
{
	struct foc_status *out = &st_b[(atomic_get(&st_n) + 1) & 1];
	const struct foc_cmd *c = &cmd_b[atomic_get(&cmd_n) & 1];

	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_cycle_trip(&cyc, FOC_FAULT_EXT);
	}

	/* Touch probe ("cm every"), at standstill only: it costs the period's voltage. */
	if (cm_probe_due() && fabsf(omega_last) < CM_PROBE_RPM * RPM_E) {
		foc_cycle_probe(&cyc);
	}

	struct foc_abc duty =
		foc_cycle_step(&cyc, c, (struct foc_abc){s->ia, s->ib, s->ic}, s->vbus, out);

	omega_last = out->omega_f;

	atomic_inc(&st_n);
	if (!is_on(out->state)) {
		power_stage_disable(dev);
		pwm_on = false;
		return;
	}
	power_stage_set_duty(dev, duty.a, duty.b, duty.c);
	if (!pwm_on) {
		pwm_on = power_stage_enable(dev) == 0;
		if (!pwm_on) {
			foc_cycle_trip(&cyc, FOC_FAULT_EXT);
		}
	}
}

static void zs_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	struct k_timer t;

	k_timer_init(&t, NULL, NULL);
	k_timer_start(&t, K_USEC(1000), K_USEC(1000));
	for (;;) {
		k_timer_status_sync(&t);
		if (!zs_active()) {
			continue;
		}
		k_mutex_lock(&lock, K_FOREVER);
		status_read(&st);
		struct foc_cmd c = *foc_seq_step(&seq, &st);

		if (atomic_get(&fit_on) != 0 && c.state == FOC_STATE_RUN) {
			foc_harm_fit_add(&fit, st.theta, c.i_ref.q);
		}

		if (atomic_get(&tq_on) != 0 && c.state == FOC_STATE_RUN) {
			c.i_ref.d = 0.0f;
			c.i_ref.q = (float)atomic_get(&tq_ma) * 1e-3f;
		}
		cmd_publish(&c);
		k_mutex_unlock(&lock);
	}
}

K_THREAD_DEFINE(zs_tid, 2048, zs_thread, NULL, NULL, NULL, 5, K_FP_REGS, 0);

int zs_set_vh(float vh)
{
	/* At most vbus-min / 4, as the binding asserts. */
	if (!(vh > 0.0f && vh <= cycle_cfg.vbus_min / 4.0f)) {
		return -EINVAL;
	}
	cycle_cfg.hfi_vh = vh;
	return 0;
}

void zs_set_polarity(float i_pol, float t_ramp, float t_window)
{
	seq_cfg.i_pol = i_pol;
	seq_cfg.t_pol_ramp = t_ramp;
	seq_cfg.t_pol_meas = t_window;
}

int zs_start(float rpm)
{
	if (zs_active()) {
		return -EALREADY;
	}
	drive_off();

	int ret = power_stage_calibrate_offsets(ps);

	if (ret != 0) {
		return ret;
	}

	const struct power_stage_info *info = power_stage_get_info(ps);
	struct foc_cycle_cfg cc = cycle_cfg;

	cc.ts = info->ts;
	cc.max_duty = info->max_duty;
	cc.t_adv = FOC_ADVANCE_PERIODS * info->ts;
	cc.delay = info->duty_delay;

	k_mutex_lock(&lock, K_FOREVER);
	foc_cycle_init(&cyc, &cc);
	foc_seq_init(&seq, &seq_cfg);
	cmd_publish(&seq.cmd);
	st = (struct foc_status){.state = FOC_STATE_STOP};
	st_b[0] = st;
	st_b[1] = st;
	pwm_on = false;
	foc_seq_start(&seq, rpm * RPM);
	atomic_set(&active, 1);
	k_mutex_unlock(&lock);
	return 0;
}

int zs_set_speed(float rpm)
{
	k_mutex_lock(&lock, K_FOREVER);
	foc_seq_set_speed(&seq, rpm * RPM);
	k_mutex_unlock(&lock);
	return 0;
}

int zs_set_position(float deg, float rpm)
{
	k_mutex_lock(&lock, K_FOREVER);

	bool ok = foc_seq_set_position(&seq, deg / RAD2DEG, rpm * RPM);

	k_mutex_unlock(&lock);
	return ok ? 0 : -EINVAL;
}

void zs_stop(void)
{
	if (!zs_active()) {
		return;
	}
	k_mutex_lock(&lock, K_FOREVER);
	foc_seq_stop(&seq);
	k_mutex_unlock(&lock);
	for (int t = 0; t < 20 && is_on(zs_get(NULL)); t++) {
		k_msleep(1);
	}
	atomic_set(&active, 0);
	k_msleep(2); /* drive.c's callback takes over and keeps the bridge off. */
}

enum foc_state zs_get(struct zs_status *out)
{
	k_mutex_lock(&lock, K_FOREVER);

	enum foc_state s = seq.state;

	if (out != NULL) {
		*out = (struct zs_status){
			.state = s,
			.faults = seq.faults,
			.theta = st.theta,
			.omega_f = st.omega_f,
			.i = st.i,
			.vbus = st.vbus,
			.hf_level = st.hf_level,
			.hf_w = st.hf_w,
			.pol_ratio = seq.pol_ratio,
			.pol_flipped = seq.pol_flipped != 0U,
			.pos = (seq.origin_set != 0U) ? seq.pos : 0.0f,
			.pos_ref = (seq.origin_set != 0U) ? seq.pos_ref : 0.0f,
			.pos_mode = seq.mode == FOC_SEQ_POSITION,
		};
	}
	k_mutex_unlock(&lock);
	return zs_active() ? s : FOC_STATE_STOP;
}

/* Wait for RUN (true) or FAULT/timeout (false); encoder angle when POLARITY begins. */
static bool wait_run(unsigned int ms, float *th_pol)
{
	bool pol = false;

	for (unsigned int t = 0; t < ms; t++) {
		enum foc_state s = zs_get(NULL);

		if (s == FOC_STATE_POLARITY && !pol) {
			pol = true;
			(void)bench_rotor_theta(th_pol);
		}
		if (s == FOC_STATE_RUN) {
			return true;
		}
		if (s == FOC_STATE_FAULT) {
			return false;
		}
		k_msleep(1);
	}
	return false;
}

static float wrap_deg(float x)
{
	return foc_wrap_pi(x) * RAD2DEG;
}

int zs_pol(const struct shell *sh, unsigned int n, float i_hold, struct zs_pol_result *res)
{
	float th_cmd = 0.0f;
	/* Over one mechanical turn: pp * 360 / n deg el per step (n = 36: 110 deg). */
	float step = FOC_2PI_F * (float)FIT1036_PP / (float)n;
	int ret = 0;

	*res = (struct zs_pol_result){.ratio_min = 10.0f};
	if (sh != NULL) {
		shell_print(sh, "zs,k,enc0_deg,settle_mech,lock_mech,pol_mech,moved_mech,err_deg,"
				"ratio,flipped,state");
	}
	for (unsigned int k = 0; k < n && ret == 0; k++) {
		float tha, th0, thp = 0.0f, th1, th2;
		struct zs_status zs;

		/* Position: ramp the held current vector, release, settle into a detent. */
		ret = drive_ramp(&th_cmd, (float)k * step, i_hold);
		k_msleep(200);
		drive_off();
		/* Two readings after the release: has the rotor settled before the start? */
		k_msleep(200);
		ret = (ret == 0) ? bench_rotor_theta(&tha) : ret;
		k_msleep(300);
		ret = (ret == 0) ? bench_rotor_theta(&th0) : ret;
		ret = (ret == 0) ? zs_start(0.0f) : ret;
		if (ret != 0) {
			break;
		}

		bool run = wait_run(1000, &thp);

		(void)bench_rotor_theta(&th1);
		k_msleep(50);
		(void)zs_get(&zs);
		(void)bench_rotor_theta(&th2);
		zs_stop();

		float mech = RAD2DEG / (float)FIT1036_PP;
		float settle = foc_wrap_pi(th0 - tha) * mech;
		float m_lock = foc_wrap_pi(thp - th0) * mech;
		float m_pol = foc_wrap_pi(th1 - thp) * mech;
		float moved = fabsf(foc_wrap_pi(th1 - th0)) * mech;
		float err = wrap_deg(zs.theta - th2);
		bool good = run && fabsf(err) < 90.0f;

		res->n++;
		res->ok += good ? 1U : 0U;
		res->flipped += zs.pol_flipped ? 1U : 0U;
		if (good) {
			res->err_max = fmaxf(res->err_max, fabsf(err));
			res->err_sum += err;
		}
		res->moved_max = fmaxf(res->moved_max, moved);
		res->ratio_min = fminf(res->ratio_min, fabsf(zs.pol_ratio - 1.0f));
		if (sh != NULL) {
			shell_print(sh, "zs,%u,%.1f,%.3f,%.3f,%.3f,%.3f,%.2f,%.4f,%d,%d", k,
				    (double)(foc_wrap_pi(th0) * RAD2DEG), (double)settle,
				    (double)m_lock, (double)m_pol, (double)moved, (double)err,
				    (double)zs.pol_ratio, zs.pol_flipped ? 1 : 0, (int)zs.state);
		}
	}
	drive_off();
	return ret;
}

static int cmd_start(const struct shell *sh, size_t argc, char **argv)
{
	float rpm = (argc > 1) ? strtof(argv[1], NULL) : 0.0f;
	int ret = zs_start(rpm);

	if (ret != 0) {
		shell_error(sh, "start failed (%d)", ret);
	}
	return ret;
}

static int cmd_speed(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	return zs_set_speed(strtof(argv[1], NULL));
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	zs_stop();
	return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	struct zs_status zs;
	float enc = 0.0f;
	enum foc_state s = zs_get(&zs);
	int er = bench_rotor_theta(&enc);

	shell_print(sh, "state %d (faults 0x%x), speed %.1f rpm, i_dq %.3f %.3f A, vbus %.2f V",
		    (int)s, zs.faults, (double)(zs.omega_f / RPM_E), (double)zs.i.d, (double)zs.i.q,
		    (double)zs.vbus);
	shell_print(sh, "hfi level %.2f, weight %.2f, polarity %.4f%s", (double)zs.hf_level,
		    (double)zs.hf_w, (double)zs.pol_ratio, zs.pol_flipped ? " (flipped)" : "");
	shell_print(sh, "position %.2f deg mech (ref %.2f), %s mode", (double)(zs.pos * RAD2DEG),
		    (double)(zs.pos_ref * RAD2DEG), zs.pos_mode ? "position" : "speed");
	if (er == 0) {
		shell_print(sh, "angle pll %.1f, encoder %.1f, error %.2f deg el",
			    (double)(zs.theta * RAD2DEG), (double)(enc * RAD2DEG),
			    (double)wrap_deg(zs.theta - enc));
	}
	return 0;
}

/* zs vh [mV]: show or set the injection amplitude for the next start. */
static int cmd_vh(const struct shell *sh, size_t argc, char **argv)
{
	if (argc > 1) {
		int ret = zs_set_vh(strtof(argv[1], NULL) * 1e-3f);

		if (ret != 0) {
			shell_error(sh, "V_h: > 0 and <= %.0f mV",
				    (double)(cycle_cfg.vbus_min * 250.0f));
			return ret;
		}
	}
	shell_print(sh, "V_h %.0f mV (next start)", (double)(cycle_cfg.hfi_vh * 1e3f));
	return 0;
}

/* zs pol <n> [hold mA] */
static int cmd_pol(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int n = (unsigned int)strtoul(argv[1], NULL, 10);
	float ma = (argc > 2) ? strtof(argv[2], NULL) : 800.0f;
	float ip = (argc > 3) ? strtof(argv[3], NULL) : 500.0f;
	float win = (argc > 4) ? strtof(argv[4], NULL) : 5.0f;
	float rmp = (argc > 5) ? strtof(argv[5], NULL) : 3.0f;
	struct zs_pol_result r;

	if (n < 1U || n > 360U) {
		shell_error(sh, "n: 1..360");
		return -EINVAL;
	}

	zs_set_polarity(ip * 1e-3f, rmp * 1e-3f, win * 1e-3f);
	shell_print(sh, "polarity bias %.0f mA, windows %.0f ms, ramps %.0f ms", (double)ip,
		    (double)win, (double)rmp);

	int ret = zs_pol(sh, n, ma * 1e-3f, &r);

	shell_print(
		sh,
		"zs pol: %u/%u correct, %u flipped, |ratio - 1| >= %.4f, err max %.2f mean %.2f "
		"deg el, motion before RUN <= %.3f deg mech (%d)",
		r.ok, r.n, r.flipped, (double)r.ratio_min, (double)r.err_max,
		(double)(r.ok > 0U ? r.err_sum / (float)r.ok : 0.0f), (double)r.moved_max, ret);
	return ret;
}

/*
 * zs prof <rpm> [<rpm> ...]: HFI start, then each target for 2 s (first 0 for
 * 1 s), sampled every 10 ms against the encoder (one read, ~0.14 ms; set a fast
 * encoder filter first, its lag shows as a speed-proportional error). Stops at
 * the end or on a fault.
 */
static int cmd_prof(const struct shell *sh, size_t argc, char **argv)
{
	int ret = zs_start(0.0f);

	if (ret != 0 || !wait_run(1000, &(float){0.0f})) {
		shell_error(sh, "start failed (%d)", ret);
		zs_stop();
		return ret != 0 ? ret : -EIO;
	}
	shell_print(sh, "zp,t_ms,target_rpm,speed_rpm,pll_deg,enc_deg,err_deg,iq_A,hf_w,level");

	int64_t t0 = k_uptime_get();

	for (size_t k = 0; k < argc && ret == 0; k++) {
		float rpm = (k == 0U) ? 0.0f : strtof(argv[k], NULL);
		int64_t t_end = k_uptime_get() + ((k == 0U) ? 1000 : 2000);

		zs_set_speed(rpm);
		while (k_uptime_get() < t_end) {
			struct zs_status zs;
			float enc = 0.0f;
			enum foc_state s = zs_get(&zs);

			(void)bench_rotor_theta_fast(&enc);
			if (s != FOC_STATE_RUN) {
				shell_error(sh, "state %d, faults 0x%x", (int)s, zs.faults);
				ret = -EIO;
				break;
			}
			shell_print(sh, "zp,%d,%.0f,%.1f,%.1f,%.1f,%.2f,%.3f,%.2f,%.2f",
				    (int)(k_uptime_get() - t0), (double)rpm,
				    (double)(zs.omega_f / RPM_E), (double)(zs.theta * RAD2DEG),
				    (double)(enc * RAD2DEG), (double)wrap_deg(zs.theta - enc),
				    (double)zs.i.q, (double)zs.hf_w, (double)zs.hf_level);
			k_msleep(10);
		}
	}
	zs_stop();
	return ret;
}

/* Encoder angle unwrapped while sampled at least every few ms, rad mech. */
struct mech_track {
	float last;
	float acc;
};

static int track_init(struct mech_track *t)
{
	int ret = bench_rotor_mech(&t->last);

	t->acc = 0.0f;
	return ret;
}

static int track(struct mech_track *t)
{
	float m;
	int ret = bench_rotor_mech(&m);

	if (ret == 0) {
		t->acc += foc_wrap_pi(m - t->last);
		t->last = m;
	}
	return ret;
}

static bool running(void)
{
	return zs_get(NULL) == FOC_STATE_RUN;
}

/* Track the encoder until the profile has landed (or ms), then for settle ms. */
static int track_until_landed(struct mech_track *t, unsigned int ms, unsigned int settle)
{
	unsigned int quiet = 0U;

	for (unsigned int k = 0; k < ms; k += 5U) {
		int ret = track(t);

		if (ret != 0) {
			return ret;
		}
		if (!running()) {
			return -EIO;
		}
		k_mutex_lock(&lock, K_FOREVER);

		bool landed = seq.w_ref == 0.0f;

		k_mutex_unlock(&lock);
		quiet = landed ? quiet + 5U : 0U;
		if (quiet >= settle) {
			return 0;
		}
		k_msleep(5);
	}
	return -ETIMEDOUT;
}

int zs_rep(const struct shell *sh, unsigned int cycles, float turns, float rpm, float *err_max,
	   float *trend)
{
	struct mech_track t;
	float first = 0.0f;
	unsigned int n = 0U;
	int ret;

	*err_max = 0.0f;
	*trend = 0.0f;
	if (!running()) {
		return -EIO;
	}
	(void)zs_set_position(0.0f, rpm);
	k_msleep(300);
	ret = track_init(&t);
	if (sh != NULL) {
		shell_print(sh, "zr,cycle,target_turns,enc_deg,est_deg,iq_A");
	}
	for (unsigned int c = 0; c < cycles && ret == 0; c++) {
		const float targets[] = {turns, 0.0f, -turns, 0.0f};

		for (size_t k = 0; k < ARRAY_SIZE(targets) && ret == 0; k++) {
			ret = zs_set_position(targets[k] * 360.0f, rpm);
			ret = (ret == 0) ? track_until_landed(&t, 60000U, 300U) : ret;

			struct zs_status zs;

			(void)zs_get(&zs);
			if (sh != NULL) {
				shell_print(sh, "zr,%u,%.1f,%.3f,%.3f,%.3f", c, (double)targets[k],
					    (double)(t.acc * RAD2DEG), (double)(zs.pos * RAD2DEG),
					    (double)zs.i.q);
			}
			if (ret == 0 && targets[k] == 0.0f) {
				float e = t.acc * RAD2DEG;

				first = (n == 0U) ? e : first;
				*trend = e - first;
				*err_max = fmaxf(*err_max, fabsf(e));
				n++;
			}
		}
	}
	return ret;
}

/* zs pos <deg> [rpm]: position mode (start with "zs start" first). */
static int cmd_pos(const struct shell *sh, size_t argc, char **argv)
{
	float rpm = (argc > 2) ? strtof(argv[2], NULL) : 0.0f;
	int ret = running() ? zs_set_position(strtof(argv[1], NULL), rpm) : -EIO;

	if (ret != 0) {
		shell_error(sh, "not running ('zs start' first) (%d)", ret);
	}
	return ret;
}

/*
 * zs hold <s>: hold where it is for s seconds while you turn the rotor by
 * hand and let go; logs every 20 ms, then the rest position against the
 * start.
 */
static int cmd_hold(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	float secs = strtof(argv[1], NULL);
	struct mech_track t;
	struct zs_status zs;
	float far = 0.0f;
	int ret;

	if (!running()) {
		shell_error(sh, "not running ('zs start' first)");
		return -EIO;
	}
	(void)zs_get(&zs);
	ret = zs_set_position(zs.pos_ref * RAD2DEG, 0.0f);
	ret = (ret == 0) ? track_init(&t) : ret;
	shell_print(sh, "zh,t_ms,enc_deg,est_deg,iq_A,hf_w");

	int64_t t0 = k_uptime_get();

	while (ret == 0 && k_uptime_get() - t0 < (int64_t)(secs * 1000.0f)) {
		for (int k = 0; k < 4 && ret == 0; k++) {
			ret = track(&t);
			k_msleep(5);
		}
		if (!running()) {
			ret = -EIO;
			break;
		}
		(void)zs_get(&zs);
		far = fmaxf(far, fabsf(t.acc));
		shell_print(sh, "zh,%d,%.2f,%.2f,%.3f,%.2f", (int)(k_uptime_get() - t0),
			    (double)(t.acc * RAD2DEG), (double)((zs.pos - zs.pos_ref) * RAD2DEG),
			    (double)zs.i.q, (double)zs.hf_w);
	}
	shell_print(
		sh,
		"zs hold: pushed up to %.1f deg (%.2f turns), rests %+.2f deg mech from the start "
		"(encoder), estimate %+.2f deg (%d)",
		(double)(far * RAD2DEG), (double)(far / FOC_2PI_F), (double)(t.acc * RAD2DEG),
		(double)((zs.pos - zs.pos_ref) * RAD2DEG), ret);
	return ret;
}

/* zs rep <cycles> [turns] [rpm]: repeatability (P4.1). */
static int cmd_rep(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int cycles = (unsigned int)strtoul(argv[1], NULL, 10);
	float turns = (argc > 2) ? strtof(argv[2], NULL) : 10.0f;
	float rpm = (argc > 3) ? strtof(argv[3], NULL) : 300.0f;
	float err, trend;
	int ret = zs_rep(sh, cycles, turns, rpm, &err, &trend);

	shell_print(sh,
		    "zs rep: %u cycles of +-%.1f turns at %.0f rpm: returns within %.2f deg mech, "
		    "trend %+.2f deg (%d)",
		    cycles, (double)turns, (double)rpm, (double)err, (double)trend, ret);
	return ret;
}

/*
 * zs step <deg>: relative move at full speed from rest, the encoder every
 * 2 ms for 0.5 s: overshoot past the target and the time from the command
 * to the last exit from +-1 deg.
 */
static int cmd_step(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	float deg = strtof(argv[1], NULL);
	struct mech_track t;
	struct zs_status zs;
	float over = 0.0f;
	int settle_ms = 0;
	int ret;

	if (!running()) {
		shell_error(sh, "not running ('zs start' first)");
		return -EIO;
	}
	(void)zs_get(&zs);
	ret = track_init(&t);
	ret = (ret == 0) ? zs_set_position(zs.pos_ref * RAD2DEG + deg, 0.0f) : ret;

	int64_t t0 = k_uptime_get();

	while (ret == 0 && k_uptime_get() - t0 < 500) {
		ret = track(&t);

		float e = t.acc * RAD2DEG - deg; /* > 0: past the target (for deg > 0) */

		over = fmaxf(over, (deg >= 0.0f) ? e : -e);
		if (fabsf(e) > 1.0f) {
			settle_ms = (int)(k_uptime_get() - t0);
		}
		k_msleep(2);
	}
	shell_print(sh,
		    "zs step %+.1f deg: overshoot %.2f deg (%.1f %%), within 1 deg after %d ms, "
		    "end %+.2f deg off (%d)",
		    (double)deg, (double)over, (double)(100.0f * over / fmaxf(fabsf(deg), 1e-3f)),
		    settle_ms, (double)(t.acc * RAD2DEG - deg), ret);
	return ret;
}

/* Calibrated electrical encoder angle unwrapped, as rad mech (offset and correction of enc_cal.h).
 */
struct el_track {
	float last;
	float acc;
};

static int el_track_init(struct el_track *t)
{
	t->acc = 0.0f;
	return bench_rotor_theta_fast(&t->last);
}

static int el_track(struct el_track *t)
{
	float e;
	int ret = bench_rotor_theta_fast(&e);

	if (ret == 0) {
		t->acc += foc_wrap_pi(e - t->last) / (float)FIT1036_PP;
		t->last = e;
	}
	return ret;
}

struct spread {
	float lo, hi;
};

static void spread_add(struct spread *s, float x)
{
	s->lo = fminf(s->lo, x);
	s->hi = fmaxf(s->hi, x);
}

/*
 * zs slow <rpm> <s>: speed mode. Peak-to-peak spreads, deg mech, of
 * - lag: the ideal ramp minus the rotor (calibrated encoder),
 * - control: the position reference minus the estimate (the loop's own error),
 * - estimate: the estimate minus the rotor (HF/EMF angle error, encoder residual).
 * lag = control + estimate (the reference is the ideal ramp in speed mode).
 */
static int cmd_slow(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	float rpm = strtof(argv[1], NULL);
	float secs = strtof(argv[2], NULL);
	struct el_track t;
	struct zs_status zs;
	struct spread lag = {1e9f, -1e9f}, ctl = lag, est = lag;
	int ret;

	if (!running()) {
		shell_error(sh, "not running ('zs start' first)");
		return -EIO;
	}
	(void)zs_set_speed(rpm);
	k_msleep(500);
	ret = el_track_init(&t);
	(void)zs_get(&zs);

	float est0 = zs.pos;
	int64_t t0 = k_uptime_get();

	while (ret == 0 && k_uptime_get() - t0 < (int64_t)(secs * 1000.0f)) {
		k_msleep(10);
		ret = el_track(&t);
		(void)zs_get(&zs);

		float ideal = rpm * RPM * (float)(k_uptime_get() - t0) * 1e-3f;
		float e_est = zs.pos - est0;

		spread_add(&lag, (ideal - t.acc) * RAD2DEG);
		spread_add(&ctl, (zs.pos_ref - zs.pos) * RAD2DEG);
		spread_add(&est, (e_est - t.acc) * RAD2DEG);
		if (!running()) {
			ret = -EIO;
		}
	}
	(void)zs_set_speed(0.0f);
	shell_print(sh,
		    "zs slow %.1f rpm for %.1f s: lag spread %.2f deg mech (control %.2f, estimate "
		    "%.2f) "
		    "(%d)",
		    (double)rpm, (double)secs, (double)(lag.hi - lag.lo), (double)(ctl.hi - ctl.lo),
		    (double)(est.hi - est.lo), ret);
	return ret;
}

#define TQ_N 600U

/*
 * zs inertia <mA> <deg>: from rest, a constant i_q (sign = direction) until
 * the rotor has turned deg (mechanical) or 300 ms, encoder every ~0.5 ms;
 * then the drive stops (coasts). Fits omega^2 against the angle: the slope
 * is 2 (K_t i_q - T_friction) / J. Over whole detent periods (16.4 deg) the
 * detent torque does no net work, so the fit runs over the largest whole
 * number of them. Run at two currents (and both signs): J = 2 K_t di / dslope.
 */
static int cmd_inertia(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	static float th[TQ_N];
	static uint32_t tc[TQ_N];
	long ma = strtol(argv[1], NULL, 10);
	float deg = strtof(argv[2], NULL);
	struct mech_track t;
	struct zs_status zs;
	unsigned int n = 0U;
	float iq_sum = 0.0f;
	int iq_n = 0;
	int ret;

	if (!running() || ma == 0 || labs(ma) > 800 || !(deg > 0.0f && deg <= 720.0f)) {
		shell_error(sh, "running ('zs start'), 0 < |mA| <= 800, 0 < deg <= 720");
		return -EINVAL;
	}
	ret = track_init(&t);
	atomic_set(&tq_ma, (atomic_val_t)ma);
	atomic_set(&tq_on, 1);

	uint32_t c0 = k_cycle_get_32();

	while (ret == 0 && n < TQ_N) {
		ret = track(&t);
		th[n] = t.acc;
		tc[n] = k_cycle_get_32() - c0;
		n++;
		if ((n % 8U) == 0U) {
			(void)zs_get(&zs);
			iq_sum += zs.i.q;
			iq_n++;
		}
		if (fabsf(t.acc) * RAD2DEG >= deg ||
		    tc[n - 1U] > sys_clock_hw_cycles_per_sec() / 3U) {
			break;
		}
		k_usleep(300);
	}
	atomic_set(&tq_on, 0);
	zs_stop();

	/* Whole detent periods (2 per electrical period) from the start. */
	float period = FOC_2PI_F / (2.0f * (float)FIT1036_PP);
	float span = floorf(fabsf(t.acc) / period) * period;
	/* Least squares of w^2 = a + k theta, w from differences over ~2 ms. */
	double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
	unsigned int m = 0U;
	float hz = (float)sys_clock_hw_cycles_per_sec();

	for (unsigned int k = 2U; k + 2U < n; k++) {
		float x = fabsf(th[k]);

		if (x > span) {
			break;
		}

		float dt = (float)(tc[k + 2U] - tc[k - 2U]) / hz;
		float w = (th[k + 2U] - th[k - 2U]) / dt;

		sx += (double)x;
		sy += (double)(w * w);
		sxx += (double)(x * x);
		sxy += (double)(x * w * w);
		m++;
	}

	double den = (double)m * sxx - sx * sx;
	double k = (m > 2U && den > 0.0) ? ((double)m * sxy - sx * sy) / den : 0.0;
	float iq = (iq_n > 0) ? iq_sum / (float)iq_n : 0.0f;

	shell_print(
		sh,
		"zs inertia %ld mA: %u samples, turned %.1f deg in %.1f ms, fit over %.1f deg (%u "
		"points): slope %.1f rad/s^2 (w^2 per rad), i_q %.4f A; J ~ %.3e kg m^2 without "
		"friction (%d)",
		ma, n, (double)(t.acc * RAD2DEG), (double)((float)tc[n - 1U] / hz * 1e3f),
		(double)(span * RAD2DEG), m, k, (double)iq,
		(k != 0.0) ? 2.0 * 1.5 * (double)FIT1036_PP * (double)FIT1036_PSI *
				     fabs((double)iq) / fabs(k)
			   : 0.0,
		ret);
	return ret;
}

static void print_harm(const struct shell *sh, const char *what, const struct foc_harm *h)
{
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		if (h[k].n != 0U) {
			float amp = sqrtf(h[k].a * h[k].a + h[k].b * h[k].b);

			shell_print(sh, "%s n %u: a %+.4f b %+.4f A (%.4f A, %.2f mNm)", what,
				    h[k].n, (double)h[k].a, (double)h[k].b, (double)amp,
				    (double)(1e3f * 1.5f * (float)FIT1036_PP * FIT1036_PSI * amp));
		}
	}
}

/*
 * zs detent <rpm> | off | show: identify the detent feedforward at constant
 * slow speed (P4.3): each direction two electrical periods after 0.3 s of
 * run-in, the commanded i_q fitted against the PLL angle once per step
 * (orders 2 and 4), the mean of both directions (friction drops out). The
 * result is applied at once and kept for later starts. Without
 * identification trials (docs/PLAN.md, IP).
 */
static int cmd_detent(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	static const unsigned int orders[FOC_HARM_MAX] = {2U, 4U, 0U};
	struct foc_harm r[2][FOC_HARM_MAX];
	struct foc_harm h[FOC_HARM_MAX];

	if (strcmp(argv[1], "show") == 0) {
		print_harm(sh, "detent", seq_cfg.detent);
		return 0;
	}
	if (strcmp(argv[1], "off") == 0) {
		memset(seq_cfg.detent, 0, sizeof(seq_cfg.detent));
		k_mutex_lock(&lock, K_FOREVER);
		foc_seq_set_detent(&seq, seq_cfg.detent);
		k_mutex_unlock(&lock);
		shell_print(sh, "detent feedforward off");
		return 0;
	}

	float rpm = fabsf(strtof(argv[1], NULL));

	if (!running() || !(rpm >= 0.5f && rpm <= 60.0f)) {
		shell_error(sh, "running ('zs start'), 0.5 <= rpm <= 60");
		return -EINVAL;
	}
	/* Identify without feedforward. */
	memset(h, 0, sizeof(h));
	k_mutex_lock(&lock, K_FOREVER);
	foc_seq_set_detent(&seq, h);
	k_mutex_unlock(&lock);

	int ms = (int)(2.0f * 60000.0f / (rpm * (float)FIT1036_PP));

	for (int d = 0; d < 2; d++) {
		(void)zs_set_speed(d == 0 ? rpm : -rpm);
		k_msleep(300);
		k_mutex_lock(&lock, K_FOREVER);
		foc_harm_fit_init(&fit, orders);
		k_mutex_unlock(&lock);
		atomic_set(&fit_on, 1);
		k_msleep(ms);
		atomic_set(&fit_on, 0);
		k_mutex_lock(&lock, K_FOREVER);
		foc_harm_fit_get(&fit, r[d]);
		k_mutex_unlock(&lock);
		if (!running()) {
			shell_error(sh, "drive stopped");
			return -EIO;
		}
	}
	(void)zs_set_speed(0.0f);
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		h[k] = (struct foc_harm){.n = orders[k],
					 .a = 0.5f * (r[0][k].a + r[1][k].a),
					 .b = 0.5f * (r[0][k].b + r[1][k].b)};
	}
	print_harm(sh, "forward", r[0]);
	print_harm(sh, "reverse", r[1]);
	print_harm(sh, "detent", h);
	memcpy(seq_cfg.detent, h, sizeof(h));
	k_mutex_lock(&lock, K_FOREVER);
	foc_seq_set_detent(&seq, h);
	k_mutex_unlock(&lock);
	shell_print(sh, "zs detent: applied (%d ms per direction)", ms);
	return 0;
}

/*
 * zs gains [speed Hz [pos Hz [J nano-kg-m^2]]]: loop gains and the inertia they
 * are computed from, for the next start (pos 0: the v2 speed loop).
 */
static int cmd_gains(const struct shell *sh, size_t argc, char **argv)
{
	if (argc > 1) {
		seq_cfg.bw_speed_hz = strtof(argv[1], NULL);
	}
	if (argc > 2) {
		seq_cfg.bw_pos_hz = strtof(argv[2], NULL);
	}
	if (argc > 3) {
		seq_cfg.j = strtof(argv[3], NULL) * 1e-9f;
	}
	shell_print(sh, "speed %.1f Hz, position %.1f Hz%s, J %.3e kg m^2 (next start)",
		    (double)seq_cfg.bw_speed_hz, (double)seq_cfg.bw_pos_hz,
		    seq_cfg.bw_pos_hz > 0.0f ? "" : " (off: v2 speed loop)", (double)seq_cfg.j);
	return 0;
}

/* clang-format off */
SHELL_STATIC_SUBCMD_SET_CREATE(zs_cmds,
	SHELL_CMD_ARG(start, NULL, "HFI start from standstill: start [rpm]", cmd_start, 1, 1),
	SHELL_CMD_ARG(speed, NULL, "Target speed: speed <rpm> (may cross 0)", cmd_speed, 2, 0),
	SHELL_CMD_ARG(stop, NULL, "Stop (bridge off)", cmd_stop, 1, 0),
	SHELL_CMD_ARG(status, NULL, "State, HFI, PLL vs encoder angle", cmd_status, 1, 0),
	SHELL_CMD_ARG(vh, NULL, "Injection amplitude for the next start: vh [mV]", cmd_vh, 1, 1),
	SHELL_CMD_ARG(pos, NULL, "Position mode: pos <deg> [rpm]", cmd_pos, 2, 1),
	SHELL_CMD_ARG(hold, NULL, "Hold, turn by hand, let go: hold <s>", cmd_hold, 2, 0),
	SHELL_CMD_ARG(rep, NULL, "Repeatability: rep <cycles> [turns] [rpm]", cmd_rep, 2, 2),
	SHELL_CMD_ARG(step, NULL, "Relative step, overshoot and settling: step <deg>", cmd_step, 2,
		      0),
	SHELL_CMD_ARG(slow, NULL, "Low speed, lag spread: slow <rpm> <s>", cmd_slow, 3, 0),
	SHELL_CMD_ARG(inertia, NULL, "Torque step, J from w^2 vs angle: inertia <mA> <deg>",
		      cmd_inertia, 3, 0),
	SHELL_CMD_ARG(detent, NULL, "Detent feedforward: detent <rpm> (identify, apply) | off | show",
		      cmd_detent, 2, 0),
	SHELL_CMD_ARG(gains, NULL,
		      "Loop gains for the next start: gains [speed Hz [pos Hz [J nano-kg-m^2]]]",
		      cmd_gains, 1, 3),
	SHELL_CMD_ARG(prof, NULL, "Speed profile vs encoder: prof <rpm> [<rpm> ...] (2 s each)",
		      cmd_prof, 2, 10),
	SHELL_CMD_ARG(pol, NULL, "Z5.1: n HFI starts over a turn: pol <n> [hold mA] [Ip mA] [window ms] [ramp ms]", cmd_pol, 2,
		      4),
	SHELL_SUBCMD_SET_END);
/* clang-format on */

SHELL_CMD_REGISTER(zs, &zs_cmds, "Zero-speed drive (HF injection) with the library", NULL);
