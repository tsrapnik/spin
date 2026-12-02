/*
 * SPDX-License-Identifier: MIT
 *
 * Common-mode current test (touch feasibility): does touching the motor
 * housing, with the body tied to the board ground, show up in the sum of
 * the three shunt currents?
 *
 * The edges of the bridge charge the winding-to-housing capacitance. With
 * the housing floating that charge has nowhere to go; with a path from the
 * housing to ground (a finger, a wire) it returns to ground outside the
 * shunts, so the sampled i_a + i_b + i_c (power_stage_sample.i0) is no
 * longer zero while it flows.
 *
 * "cm probe <duty %>" switches all three legs with the same duty: no phase
 * voltage, so no torque, but a full-V_bus common-mode step on every edge.
 * The currents are sampled around the counter peak, (1 - duty) * T_s / 2
 * after the falling edge, so the duty sets the delay from the edge to the
 * sample ("cm sweep" steps it). "cm stat" and "cm watch" average i0 from
 * whatever drives the bridge: the probe, "drive hold", "zs", or nothing
 * (bridge off: the noise floor).
 *
 * While "zs" runs at standstill, "cm every <n>" makes every n-th period a
 * zero-voltage probe period (foc_cycle_probe(): all legs at max_duty, a
 * full-V_bus common-mode edge 1.25 us before the sample, where the touch
 * current shows). zs.c skips it above CM_PROBE_RPM. The stats then take
 * only the samples of bin "cm bin <b>": sample k is in bin k mod n, the
 * period written at sample k is a probe when k mod n = 0 and reaches the
 * sample two periods later (duty_delay 1 plus the edge before the next
 * peak), so bin 2. The samples of the other bins are the reference: d_mA
 * is the bin's mean minus theirs.
 *
 * "cm button" turns i0 of the probe samples into touch events and a
 * double-tap gesture (see there).
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <pmsm/power_stage.h>

#include "bench.h"

/* Trip level of the probe, A: with equal duties any phase current is a fault. */
#define CM_I_TRIP 0.5f

static const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));

/* Thread -> ISR. */
static atomic_t probe_on;
static volatile float probe_duty;

/* ISR state. */
static bool pwm_on;
static atomic_t probe_trip; /* DRIVE_TRIP_* of the last probe fault. */

/* Probe periods inside the running drive (thread -> ISR). */
static atomic_t every;                /* Shift every n-th period; 0: off. */
static atomic_t bin = ATOMIC_INIT(2); /* Bin the stats take while every > 1. */
static uint32_t tap_k;                /* Sample counter (ISR). */

/* i0 sums, armed by the thread (left > 0), filled by the ISR. */
static atomic_t left;
static struct {
	uint32_t n;
	float s, ss;      /* Sum of i0 and i0^2, A, A^2. */
	float lo, hi;     /* Range of i0, A. */
	float sa, sb, sc; /* Sums of the (delivered) phase currents, A. */
	float vbus;       /* Sum of the bus voltage, V. */
	uint32_t nr;      /* Samples of the other bins while every > 1 (the reference). */
	float sr;         /* Their sum of i0, A. */
} acc;

/* Raw capture of the stats' samples ("cm dump"): i0 in 10 uA, phases in mA. */
#define DUMP_N 1000U
static int16_t dump[DUMP_N][4];
static atomic_t dump_left;

bool cm_active(void)
{
	return atomic_get(&probe_on) != 0;
}

void cm_tap(const struct power_stage_sample *s)
{
	uint32_t n = (uint32_t)atomic_get(&every);

	tap_k++;
	if (atomic_get(&dump_left) > 0 && (n <= 1U || tap_k % n == (uint32_t)atomic_get(&bin))) {
		atomic_val_t k = DUMP_N - atomic_get(&dump_left);

		dump[k][0] = (int16_t)lrintf(s->i0 * 1e5f);
		dump[k][1] = (int16_t)lrintf(s->ia * 1e3f);
		dump[k][2] = (int16_t)lrintf(s->ib * 1e3f);
		dump[k][3] = (int16_t)lrintf(s->ic * 1e3f);
		atomic_dec(&dump_left);
	}
	if (atomic_get(&left) <= 0) {
		return;
	}
	atomic_dec(&left);

	float x = s->i0;

	if (n > 1U && tap_k % n != (uint32_t)atomic_get(&bin)) {
		acc.nr++;
		acc.sr += x;
		return;
	}

	if (acc.n == 0U) {
		acc.lo = x;
		acc.hi = x;
	}
	acc.n++;
	acc.s += x;
	acc.ss += x * x;
	acc.lo = fminf(acc.lo, x);
	acc.hi = fmaxf(acc.hi, x);
	acc.sa += s->ia;
	acc.sb += s->ib;
	acc.sc += s->ic;
	acc.vbus += s->vbus;
}

void cm_set_every(unsigned int n)
{
	atomic_set(&every, (atomic_val_t)n);
}

bool cm_probe_due(void)
{
	uint32_t n = (uint32_t)atomic_get(&every);

	return n != 0U && tap_k % n == 0U;
}

static void probe_fault(const struct device *dev, uint32_t why)
{
	(void)atomic_cas(&probe_trip, 0, (atomic_val_t)why);
	power_stage_disable(dev);
	pwm_on = false;
}

void cm_isr(const struct device *dev, const struct power_stage_sample *s)
{
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		probe_fault(dev, DRIVE_TRIP_BREAK);
	}
	if (atomic_get(&probe_trip) != 0) {
		power_stage_disable(dev);
		pwm_on = false;
		return;
	}
	if (!(fabsf(s->ia) <= CM_I_TRIP && fabsf(s->ib) <= CM_I_TRIP &&
	      fabsf(s->ic) <= CM_I_TRIP)) {
		probe_fault(dev, DRIVE_TRIP_CURRENT);
		return;
	}

	float d = probe_duty;

	power_stage_set_duty(dev, d, d, d);
	if (!pwm_on) {
		pwm_on = power_stage_enable(dev) == 0;
		if (!pwm_on) {
			probe_fault(dev, DRIVE_TRIP_ENABLE);
		}
	}
}

/* Start the probe at \p duty (0..1), or change its duty while running. */
static int probe_start(float duty)
{
	if (!isfinite(duty)) {
		return -EINVAL;
	}
	if (!cm_active()) {
		zs_stop();
		drive_off();
		if (power_stage_calibrate_offsets(ps) != 0) {
			return -EIO;
		}
		atomic_set(&probe_trip, 0);
	}
	probe_duty = duty;
	atomic_set(&probe_on, 1);
	return 0;
}

static void probe_stop(void)
{
	if (!cm_active()) {
		return;
	}
	atomic_set(&probe_on, 0);
	/* drive.c's callback switches the bridge off in the next period. */
	k_msleep(2);
	pwm_on = false;
}

struct cm_stat {
	uint32_t n;
	float mean, sd, lo, hi; /* i0, A. */
	float ia, ib, ic;       /* Means, A. */
	float vbus;             /* Mean, V. */
	float d;                /* mean minus the other bins' mean, A; 0 without them. */
};

/* Average i0 over the next \p periods PWM periods. */
static int measure(unsigned int periods, struct cm_stat *st)
{
	int64_t deadline =
		k_uptime_get() + 20 + (int64_t)(2.0f * (float)periods * drive_ts() * 1e3f);

	memset(&acc, 0, sizeof(acc));
	atomic_set(&left, (atomic_val_t)periods);
	while (atomic_get(&left) > 0) {
		if (k_uptime_get() > deadline) {
			atomic_set(&left, 0);
			return -ETIMEDOUT;
		}
		if (cm_active() && atomic_get(&probe_trip) != 0) {
			atomic_set(&left, 0);
			return -EIO;
		}
		k_msleep(1);
	}

	float n = (float)acc.n;

	st->n = acc.n;
	st->mean = acc.s / n;
	st->sd = sqrtf(fmaxf(acc.ss / n - st->mean * st->mean, 0.0f));
	st->lo = acc.lo;
	st->hi = acc.hi;
	st->ia = acc.sa / n;
	st->ib = acc.sb / n;
	st->ic = acc.sc / n;
	st->vbus = acc.vbus / n;
	st->d = acc.nr > 0U ? st->mean - acc.sr / (float)acc.nr : 0.0f;
	return 0;
}

static unsigned int periods_of(unsigned int ms)
{
	return MAX(1U, (unsigned int)((float)ms * 1e-3f / drive_ts() + 0.5f));
}

/* Edge-to-peak time at duty \p d, us. */
static float edge_us(float d)
{
	return (1.0f - d) * drive_ts() * 0.5f * 1e6f;
}

static const char *mode(void)
{
	struct drive_stat ds;

	if (cm_active()) {
		return "probe";
	}
	if (zs_active()) {
		return "zs";
	}
	drive_get(&ds);
	return ds.on ? "hold" : "off";
}

static void print_header(const struct shell *sh)
{
	shell_print(sh, "cm,mode,duty,edge_us,n,i0_mA,sd_mA,sem_uA,lo_mA,hi_mA,vbus_V,d_mA");
}

static void print_stat(const struct shell *sh, const struct cm_stat *st)
{
	bool probe = cm_active();
	float d = probe_duty;

	shell_print(sh, "cm,%s,%.3f,%.2f,%u,%.4f,%.3f,%.1f,%.2f,%.2f,%.2f,%.4f", mode(),
		    probe ? (double)d : 0.0, probe ? (double)edge_us(d) : 0.0, st->n,
		    (double)(st->mean * 1e3f), (double)(st->sd * 1e3f),
		    (double)(st->sd / sqrtf((float)st->n) * 1e6f), (double)(st->lo * 1e3f),
		    (double)(st->hi * 1e3f), (double)st->vbus, (double)(st->d * 1e3f));
}

/* cm probe <duty %> */
static int cmd_probe(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	float d = strtof(argv[1], NULL) * 0.01f;
	float m = power_stage_get_info(ps)->max_duty;
	int ret;

	if (!(d >= 1.0f - m && d <= m)) {
		shell_error(sh, "duty must be %.1f..%.1f %%", (double)((1.0f - m) * 100.0f),
			    (double)(m * 100.0f));
		return -EINVAL;
	}
	ret = probe_start(d);
	if (ret != 0) {
		shell_error(sh, "probe failed (%d)", ret);
		return ret;
	}
	shell_print(sh, "probe on: all legs %.1f %%, edge to sample %.2f us", (double)(d * 100.0f),
		    (double)edge_us(d));
	return 0;
}

static int cmd_off(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	probe_stop();
	atomic_set(&probe_trip, 0);
	return 0;
}

/* cm every [n]: shift every n-th period of the running drive (0: off). */
static int cmd_every(const struct shell *sh, size_t argc, char **argv)
{
	if (argc > 1) {
		atomic_set(&every, (atomic_val_t)strtoul(argv[1], NULL, 10));
	}
	shell_print(sh, "every %ld, bin %ld", (long)atomic_get(&every), (long)atomic_get(&bin));
	return 0;
}

/* cm bin <b>: the bin the stats take while every > 1. */
static int cmd_bin(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	atomic_set(&bin, (atomic_val_t)strtoul(argv[1], NULL, 10));
	shell_print(sh, "every %ld, bin %ld", (long)atomic_get(&every), (long)atomic_get(&bin));
	return 0;
}

/* cm dump: capture DUMP_N samples of the stats' bin, print i0 (10 uA), ia, ib, ic (mA). */
static int cmd_dump(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	atomic_set(&dump_left, DUMP_N);
	for (int t = 0; t < 2000 && atomic_get(&dump_left) > 0; t++) {
		k_msleep(1);
	}
	if (atomic_get(&dump_left) > 0) {
		atomic_set(&dump_left, 0);
		shell_error(sh, "dump timed out");
		return -ETIMEDOUT;
	}
	for (unsigned int k = 0; k < DUMP_N; k++) {
		shell_print(sh, "d,%d,%d,%d,%d", dump[k][0], dump[k][1], dump[k][2], dump[k][3]);
	}
	return 0;
}

/* cm stat [ms] */
static int cmd_stat(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int ms = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 10) : 1000U;
	struct cm_stat st;
	int ret = measure(periods_of(ms), &st);

	if (ret != 0) {
		shell_error(sh, "measure failed (%d)", ret);
		return ret;
	}
	print_header(sh);
	print_stat(sh, &st);
	shell_print(sh, "phase means (one rebuilt by the driver): %.3f %.3f %.3f mA",
		    (double)(st.ia * 1e3f), (double)(st.ib * 1e3f), (double)(st.ic * 1e3f));
	return 0;
}

/* cm watch [ms] [lines]: one line per block, for touch / release while it runs. */
static int cmd_watch(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int ms = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 10) : 100U;
	unsigned int lines = argc > 2 ? (unsigned int)strtoul(argv[2], NULL, 10) : 100U;
	unsigned int p = periods_of(ms);

	print_header(sh);
	for (unsigned int k = 0; k < lines; k++) {
		struct cm_stat st;
		int ret = measure(p, &st);

		if (ret != 0) {
			shell_error(sh, "measure failed (%d)", ret);
			return ret;
		}
		print_stat(sh, &st);
	}
	return 0;
}

/*
 * cm sweep [ms] [steps]: the probe at duties from the lowest to the highest,
 * i.e. the sample from about T_s / 2 down to the shortest delay after the
 * falling edge; one line per duty, then the bridge off.
 */
static int cmd_sweep(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int ms = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 10) : 500U;
	unsigned int steps = argc > 2 ? (unsigned int)strtoul(argv[2], NULL, 10) : 19U;
	float m = power_stage_get_info(ps)->max_duty;
	unsigned int p = periods_of(ms);
	int ret = 0;

	steps = MAX(steps, 2U);
	print_header(sh);
	for (unsigned int k = 0; k < steps && ret == 0; k++) {
		float d = (1.0f - m) + (2.0f * m - 1.0f) * (float)k / (float)(steps - 1U);
		struct cm_stat st;

		ret = probe_start(d);
		if (ret == 0) {
			k_msleep(20); /* Let the switching settle. */
			ret = measure(p, &st);
		}
		if (ret == 0) {
			print_stat(sh, &st);
		}
	}
	probe_stop();
	if (ret != 0) {
		shell_error(sh, "sweep failed (%d)", ret);
	}
	return ret;
}

/*
 * Touch button on the probe samples ("cm every 5" with zs at standstill),
 * in BTN_BLOCK_MS blocks of i0.
 *
 * Model of the released level: i0 = c + k_a * i_alpha + k_b * i_beta (block
 * means of the probe samples). The probe edge moves with the phase
 * currents (dead time), about 0.3 mA per 0.1 A on the bench, so the
 * baseline follows the current the drive holds. Fitted by exponentially
 * weighted recursive least squares (memory BTN_MEM blocks), frozen while
 * touched. Touched when the residual is below -th in BTN_DEB blocks in a
 * row, released when above -th / 2 in BTN_DEB blocks in a row.
 *
 * Gesture, so that holding the motor does nothing: a double tap is two
 * touches of BTN_TAP_MIN..BTN_TAP_MAX ms with BTN_GAP_MIN..BTN_GAP_MAX ms
 * between them and no third touch within BTN_QUIET ms. A touch longer than
 * BTN_TAP_MAX is a hold and resets the gesture.
 */
#define BTN_BLOCK_MS 40U
#define BTN_MEM      125.0f /* 5 s. */
#define BTN_INIT     25U    /* Blocks of fitting before detecting. */
#define BTN_DEB      2U
#define BTN_TAP_MIN  80U
#define BTN_TAP_MAX  600U
#define BTN_GAP_MIN  40U
#define BTN_GAP_MAX  700U
#define BTN_QUIET    400U

/* Recursive least squares on x = (1, i_alpha, i_beta). */
struct btn_rls {
	float w[3];
	float p[3][3];
};

static void rls_init(struct btn_rls *r)
{
	memset(r, 0, sizeof(*r));
	/* Large initial covariance: offset in A, slopes in A/A. */
	r->p[0][0] = 1e-4f;
	r->p[1][1] = 1.0f;
	r->p[2][2] = 1.0f;
}

static float rls_predict(const struct btn_rls *r, const float x[3])
{
	return r->w[0] * x[0] + r->w[1] * x[1] + r->w[2] * x[2];
}

static void rls_update(struct btn_rls *r, const float x[3], float y)
{
	const float lam = 1.0f - 1.0f / BTN_MEM;
	float px[3];
	float den = lam;

	for (int i = 0; i < 3; i++) {
		px[i] = r->p[i][0] * x[0] + r->p[i][1] * x[1] + r->p[i][2] * x[2];
		den += x[i] * px[i];
	}

	float e = y - rls_predict(r, x);

	for (int i = 0; i < 3; i++) {
		r->w[i] += px[i] / den * e;
	}
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			r->p[i][j] = (r->p[i][j] - px[i] * px[j] / den) / lam;
		}
	}
}

/* cm button [s] [th uA] [verbose]: print touches and gestures for s seconds. */
static int cmd_button(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int secs = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 10) : 60U;
	float th = (argc > 2 ? strtof(argv[2], NULL) : 1200.0f) * 1e-6f;
	bool verbose = argc > 3 && argv[3][0] == '1';
	unsigned int blocks = secs * (1000U / BTN_BLOCK_MS);
	unsigned int p = periods_of(BTN_BLOCK_MS);
	struct btn_rls rls;
	bool on = false;
	unsigned int deb = 0U;
	uint32_t t_edge = 0U;  /* ms of the last touch or release. */
	uint32_t tap_end = 0U; /* ms the first tap of a pair ended; 0: none. */
	uint32_t dbl_end = 0U; /* ms a candidate double tap ended; 0: none. */
	unsigned int n_dbl = 0U;

	rls_init(&rls);
	shell_print(sh, "button: %u s, threshold %.0f uA, %u ms blocks", secs, (double)(th * 1e6f),
		    BTN_BLOCK_MS);
	for (unsigned int k = 0; k < blocks; k++) {
		struct cm_stat st;
		int ret = measure(p, &st);
		uint32_t t = k * BTN_BLOCK_MS;

		if (ret != 0) {
			shell_error(sh, "measure failed (%d)", ret);
			return ret;
		}

		float x[3] = {1.0f, (2.0f * st.ia - st.ib - st.ic) * (1.0f / 3.0f),
			      (st.ib - st.ic) * 0.57735027f};
		float y = st.mean - rls_predict(&rls, x);

		if (verbose) {
			shell_print(sh, "cm,res,%u,%.3f,%.3f,%.1f,%.1f", t,
				    (double)(st.mean * 1e3f), (double)(y * 1e3f),
				    (double)(x[1] * 1e3f), (double)(x[2] * 1e3f));
		}
		if (!on) {
			rls_update(&rls, x, st.mean);
		}
		if (k < BTN_INIT) {
			continue;
		}

		bool change = on ? (y > -0.5f * th) : (y < -th);

		deb = change ? deb + 1U : 0U;
		if (dbl_end != 0U && t - dbl_end >= BTN_QUIET) {
			shell_print(sh, "cm,btn,%u,double", t);
			n_dbl++;
			dbl_end = 0U;
		}
		if (deb < BTN_DEB) {
			continue;
		}
		deb = 0U;
		on = !on;
		/* The change began BTN_DEB - 1 blocks ago. */
		t -= (BTN_DEB - 1U) * BTN_BLOCK_MS;

		uint32_t dur = t - t_edge;

		t_edge = t;
		if (on) {
			bool pair = tap_end != 0U && t - tap_end >= BTN_GAP_MIN &&
				    t - tap_end <= BTN_GAP_MAX;

			dbl_end = 0U; /* A third touch: not a double tap. */
			if (!pair) {
				tap_end = 0U;
			}
			shell_print(sh, "cm,btn,%u,touch,%.2f", t, (double)(y * 1e3f));
			continue;
		}
		shell_print(sh, "cm,btn,%u,release,%u", t, dur);
		if (dur < BTN_TAP_MIN || dur > BTN_TAP_MAX) {
			tap_end = 0U; /* A hold (or a glitch). */
		} else if (tap_end != 0U) {
			dbl_end = t; /* Second tap: a double tap unless a third follows. */
			tap_end = 0U;
		} else {
			tap_end = t;
		}
	}
	shell_print(sh, "button: %u double taps", n_dbl);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	cm_cmds,
	SHELL_CMD_ARG(probe, NULL, "All legs at one duty (no torque): <duty %>", cmd_probe, 2, 0),
	SHELL_CMD(off, NULL, "Probe off", cmd_off),
	SHELL_CMD(dump, NULL, "Raw samples of the stats' bin: i0 (10 uA), ia, ib, ic (mA)",
		  cmd_dump),
	SHELL_CMD_ARG(every, NULL, "Probe every n-th period of zs at standstill (0: off): [n]",
		      cmd_every, 1, 1),
	SHELL_CMD_ARG(bin, NULL, "Bin the stats take while every > 1: <b>", cmd_bin, 2, 0),
	SHELL_CMD_ARG(stat, NULL, "Mean / spread of i_a + i_b + i_c: [ms]", cmd_stat, 1, 1),
	SHELL_CMD_ARG(watch, NULL, "One stat line per block: [ms] [lines]", cmd_watch, 1, 2),
	SHELL_CMD_ARG(sweep, NULL, "Probe over the duty range: [ms per duty] [steps]", cmd_sweep, 1,
		      2),
	SHELL_CMD_ARG(button, NULL, "Touches and double taps: [s] [threshold uA] [verbose 1]",
		      cmd_button, 1, 3),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(cm, &cm_cmds, "Common-mode current (touch feasibility)", NULL);
