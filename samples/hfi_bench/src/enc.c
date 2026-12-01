/*
 * SPDX-License-Identifier: MIT
 *
 * AS5600 reference encoder (Z1.1): fast raw reads, read rate and latency,
 * angle noise, filter setting, and the mechanical -> electrical offset from
 * an align with the fixed-angle current hold.
 *
 * The upstream ams,as5600 driver checks the magnet and is timed for
 * comparison; it reads STATUS and RAW ANGLE in two transactions per fetch.
 * enc_read() reads only RAW ANGLE, in one transaction.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motors/fit1036.h>

#include "bench.h"
#include "enc_cal.h"

/* AS5600 registers (datasheet, register map). */
#define REG_CONF_H    0x07U /* WD [5], FTH [4:2], SF [1:0] */
#define REG_RAW_ANGLE 0x0CU /* 12 bits, high byte first */
#define REG_STATUS    0x0BU /* MD [5], ML [4], MH [3] */
#define REG_AGC       0x1AU
#define REG_MAGNITUDE 0x1BU /* 12 bits, high byte first */

#define CONF_H_SF_MASK  0x03U
#define CONF_H_FTH_MASK 0x1CU
#define CONF_H_FTH_POS  2U

/* Slow-filter step response per SF value, datasheet (16x, 8x, 4x, 2x). */
static const char *const sf_name[] = {"16x, 2.2 ms", "8x, 1.1 ms", "4x, 0.55 ms", "2x, 0.286 ms"};

/* Reads averaged per align point. */
#define ALIGN_READS 64U

static const struct device *const enc_dev = DEVICE_DT_GET(DT_NODELABEL(enc));
static const struct i2c_dt_spec enc_i2c = I2C_DT_SPEC_GET(DT_NODELABEL(enc));

/*
 * Electrical offset in counts of an electrical turn and direction: from
 * enc_cal.h at boot, replaced by "enc align" or "enc map".
 */
#define DEG_TO_COUNTS(x) ((x) * ((float)ENC_COUNTS / 360.0f))
static float el_off = DEG_TO_COUNTS(ENC_CAL_OFFSET_DEG);
static int el_dir = ENC_CAL_DIR;

/*
 * Encoder error vs mechanical angle from "enc map", in counts of an
 * electrical turn: sum of corr_a[n] cos((n + 1) phi) + corr_b[n] sin((n + 1) phi),
 * phi the mechanical angle from the raw reading. Initialised in degrees
 * from enc_cal.h, scaled to counts by enc_cal_init().
 */
#define CORR_HARM 4U
static float corr_a[CORR_HARM] = ENC_CAL_A_DEG;
static float corr_b[CORR_HARM] = ENC_CAL_B_DEG;

int enc_read(struct enc_sample *s)
{
	uint8_t b[2];

	if (i2c_burst_read_dt(&enc_i2c, REG_RAW_ANGLE, b, sizeof(b)) != 0) {
		return -EIO;
	}
	s->cycles = k_cycle_get_32();
	s->raw = sys_get_be16(b) & (ENC_COUNTS - 1U);
	return 0;
}

/* Wrap a count difference to [-ENC_COUNTS/2, ENC_COUNTS/2). */
static int32_t wrap_counts(int32_t d)
{
	return (int32_t)(((uint32_t)(d + (int32_t)ENC_COUNTS / 2) & (ENC_COUNTS - 1U))) -
	       (int32_t)ENC_COUNTS / 2;
}

static float wrap_countsf(float d)
{
	return d - (float)ENC_COUNTS * roundf(d / (float)ENC_COUNTS);
}

/* Electrical position in counts of an electrical turn, [0, ENC_COUNTS). */
static float el_counts(float raw)
{
	float e = fmodf((float)el_dir * (float)FIT1036_PP * raw, (float)ENC_COUNTS);

	return e < 0.0f ? e + (float)ENC_COUNTS : e;
}

static float corr(float raw)
{
	float phi = raw * (FOC_2PI_F / (float)ENC_COUNTS);
	float c = 0.0f;

	for (unsigned int n = 0; n < CORR_HARM; n++) {
		struct foc_sincos sc = foc_sincos(foc_wrap_pi((float)(n + 1U) * phi));

		c += corr_a[n] * sc.cos + corr_b[n] * sc.sin;
	}
	return c;
}

float enc_theta_el(float raw)
{
	if (isnan(el_off)) {
		return NAN;
	}

	float e = el_counts(raw) - el_off - corr(raw);

	return foc_wrap_pi(e * (FOC_2PI_F / (float)ENC_COUNTS));
}

static float counts_to_deg(float c)
{
	return c * (360.0f / (float)ENC_COUNTS);
}

static uint32_t cyc_to_ns(uint32_t c)
{
	return (uint32_t)(((uint64_t)c * 1000000000ULL) / sys_clock_hw_cycles_per_sec());
}

/* Mean of \p n reads, unwrapped around the first one; counts in [0, 4096). */
static int read_mean(unsigned int n, float *mean)
{
	struct enc_sample s;
	int32_t first = -1;
	int64_t sum = 0;

	for (unsigned int k = 0; k < n; k++) {
		if (enc_read(&s) != 0) {
			return -EIO;
		}
		if (first < 0) {
			first = s.raw;
		}
		sum += wrap_counts((int32_t)s.raw - first);
	}

	float m = (float)first + (float)sum / (float)n;

	*mean = m - (float)ENC_COUNTS * floorf(m / (float)ENC_COUNTS);
	return 0;
}

static int enc_cal_init(void)
{
	for (unsigned int n = 0; n < CORR_HARM; n++) {
		corr_a[n] = DEG_TO_COUNTS(corr_a[n]);
		corr_b[n] = DEG_TO_COUNTS(corr_b[n]);
	}
	return 0;
}

SYS_INIT(enc_cal_init, APPLICATION, 0);

int bench_rotor_mech(float *theta)
{
	struct enc_sample s;
	int ret = enc_read(&s);

	if (ret == 0) {
		*theta =
			foc_wrap_pi((float)el_dir * (float)s.raw * (FOC_2PI_F / (float)ENC_COUNTS));
	}
	return ret;
}

int bench_rotor_theta_fast(float *theta)
{
	struct enc_sample s;
	int ret = enc_read(&s);

	if (ret == 0) {
		*theta = enc_theta_el((float)s.raw);
	}
	return ret;
}

int bench_rotor_theta(float *theta)
{
	float raw;
	int ret = read_mean(16U, &raw);

	if (ret == 0) {
		*theta = enc_theta_el(raw);
	}
	return ret;
}

/* enc angle: one reading, electrical angle, magnet status. */
static int cmd_angle(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	struct enc_sample s;
	uint8_t st;
	uint8_t agc;
	uint8_t mag[2];

	if (enc_read(&s) != 0 || i2c_reg_read_byte_dt(&enc_i2c, REG_STATUS, &st) != 0 ||
	    i2c_reg_read_byte_dt(&enc_i2c, REG_AGC, &agc) != 0 ||
	    i2c_burst_read_dt(&enc_i2c, REG_MAGNITUDE, mag, sizeof(mag)) != 0) {
		shell_error(sh, "I2C error");
		return -EIO;
	}

	float el = enc_theta_el((float)s.raw);

	shell_print(sh, "raw %u, mech %.2f deg", s.raw, (double)counts_to_deg((float)s.raw));
	if (isnan(el)) {
		shell_print(sh, "el: no offset yet (enc align)");
	} else {
		shell_print(sh, "el %.1f deg", (double)(el * (180.0f / FOC_PI_F)));
	}
	shell_print(sh, "magnet %s%s%s, AGC %u, magnitude %u",
		    (st & BIT(5)) ? "detected" : "MISSING", (st & BIT(4)) ? ", too weak" : "",
		    (st & BIT(3)) ? ", too strong" : "", agc, sys_get_be16(mag) & 0x0FFFU);
	return 0;
}

struct timing {
	uint32_t min, max;
	uint64_t sum;
	unsigned int n;
};

static void timing_add(struct timing *t, uint32_t c)
{
	t->min = (t->n == 0U || c < t->min) ? c : t->min;
	t->max = (t->n == 0U || c > t->max) ? c : t->max;
	t->sum += c;
	t->n++;
}

static void timing_print(const struct shell *sh, const char *what, const struct timing *t)
{
	uint32_t mean = (uint32_t)(t->sum / t->n);

	shell_print(sh, "%s: %u reads, %u / %u / %u us min / mean / max, %u reads/s", what, t->n,
		    cyc_to_ns(t->min) / 1000U, cyc_to_ns(mean) / 1000U, cyc_to_ns(t->max) / 1000U,
		    (uint32_t)(1000000000ULL / MAX(cyc_to_ns(mean), 1U)));
}

/* enc rate [n]: time n raw reads and n driver fetches, back to back. */
static int cmd_rate(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int n = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 0) : 1000U;
	struct timing raw = {0};
	struct timing drv = {0};
	struct enc_sample s;

	n = CLAMP(n, 1U, 100000U);
	for (unsigned int k = 0; k < n; k++) {
		uint32_t t0 = k_cycle_get_32();

		if (enc_read(&s) != 0) {
			shell_error(sh, "I2C error after %u reads", k);
			return -EIO;
		}
		timing_add(&raw, s.cycles - t0);
	}
	timing_print(sh, "raw angle (1 transaction)", &raw);
	for (unsigned int k = 0; k < n; k++) {
		uint32_t t0 = k_cycle_get_32();
		int ret = sensor_sample_fetch(enc_dev);

		if (ret != 0) {
			/* The driver rejects readings while STATUS reports a weak or strong magnet.
			 */
			shell_print(sh, "driver fetch: failed (%d) after %u reads", ret, k);
			return 0;
		}
		timing_add(&drv, k_cycle_get_32() - t0);
	}
	timing_print(sh, "driver fetch (2 transactions)", &drv);
	return 0;
}

/* enc noise [n]: n raw reads back to back, spread around their mean. */
static int cmd_noise(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int n = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 0) : 2000U;
	struct enc_sample s;
	int32_t first = -1;
	int32_t lo = 0;
	int32_t hi = 0;
	int64_t sum = 0;
	int64_t sum2 = 0;
	uint32_t t0 = k_cycle_get_32();

	n = CLAMP(n, 2U, 100000U);
	for (unsigned int k = 0; k < n; k++) {
		if (enc_read(&s) != 0) {
			shell_error(sh, "I2C error after %u reads", k);
			return -EIO;
		}
		if (first < 0) {
			first = s.raw;
		}

		int32_t d = wrap_counts((int32_t)s.raw - first);

		lo = MIN(lo, d);
		hi = MAX(hi, d);
		sum += d;
		sum2 += (int64_t)d * d;
	}

	uint32_t ms = cyc_to_ns(s.cycles - t0) / 1000000U;
	float mean = (float)sum / (float)n;
	float var = ((float)sum2 - (float)sum * mean) / (float)(n - 1U);
	float sd = sqrtf(MAX(var, 0.0f));
	struct drive_stat st;

	drive_get(&st);
	shell_print(sh, "%u reads in %u ms, bridge %s", n, ms, st.on ? "on" : "off");
	shell_print(sh, "mean %.2f counts, range %d..%d around it", (double)(first + mean),
		    (int)lroundf((float)lo - mean), (int)lroundf((float)hi - mean));
	shell_print(sh, "sigma %.3f counts = %.4f deg mech = %.3f deg el", (double)sd,
		    (double)counts_to_deg(sd), (double)(counts_to_deg(sd) * (float)FIT1036_PP));
	return 0;
}

/* enc filter [sf [fth]]: show or set the slow and fast filter (volatile). */
static int cmd_filter(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t c;

	if (i2c_reg_read_byte_dt(&enc_i2c, REG_CONF_H, &c) != 0) {
		shell_error(sh, "I2C error");
		return -EIO;
	}
	if (argc > 1) {
		unsigned long sf = strtoul(argv[1], NULL, 0);
		unsigned long fth = argc > 2 ? strtoul(argv[2], NULL, 0) : 0UL;

		if (sf > 3UL || fth > 7UL) {
			shell_error(sh, "sf 0..3, fth 0..7");
			return -EINVAL;
		}
		c = (uint8_t)((c & ~(CONF_H_SF_MASK | CONF_H_FTH_MASK)) | sf |
			      (fth << CONF_H_FTH_POS));
		if (i2c_reg_write_byte_dt(&enc_i2c, REG_CONF_H, c) != 0 ||
		    i2c_reg_read_byte_dt(&enc_i2c, REG_CONF_H, &c) != 0) {
			shell_error(sh, "I2C error");
			return -EIO;
		}
	}
	shell_print(sh, "CONF_H 0x%02x: slow filter %s, fast filter threshold %u%s", c,
		    sf_name[c & CONF_H_SF_MASK], (c & CONF_H_FTH_MASK) >> CONF_H_FTH_POS,
		    (c & CONF_H_FTH_MASK) == 0U ? " (slow filter only)" : "");
	return 0;
}

/*
 * enc align [mA [ms]]: hold the current at 0, 90, 180, 270 and 0 deg
 * electrical, average the encoder at each point. Gives the direction, the
 * step errors and the offset (from the last point; the first one only
 * pulls the rotor out of a possible dead point).
 */
static int cmd_align(const struct shell *sh, size_t argc, char **argv)
{
	float ma = argc > 1 ? strtof(argv[1], NULL) : 500.0f;
	unsigned int settle = argc > 2 ? (unsigned int)strtoul(argv[2], NULL, 0) : 500U;
	float raw[5];
	int ret = 0;

	for (unsigned int k = 0; k < ARRAY_SIZE(raw) && ret == 0; k++) {
		float theta = (float)(k % 4U) * (FOC_PI_F / 2.0f);

		ret = drive_hold(theta, ma * 1e-3f);
		if (ret == 0) {
			k_msleep(settle);

			struct drive_stat st;

			drive_get(&st);
			if (!st.on) {
				ret = -EIO;
				break;
			}
			ret = read_mean(ALIGN_READS, &raw[k]);
			shell_print(sh, "%3u deg el: raw %.1f, i_d %.3f A, i_q %.3f A",
				    (k % 4U) * 90U, (double)raw[k], (double)st.id, (double)st.iq);
		}
	}
	drive_off();
	if (ret != 0) {
		shell_error(sh, "align failed (%d), see drive status", ret);
		return ret;
	}

	/* Electrical steps with the positive direction first. */
	float sum = 0.0f;

	el_dir = 1;
	for (unsigned int k = 1; k < ARRAY_SIZE(raw); k++) {
		sum += wrap_countsf(el_counts(raw[k]) - el_counts(raw[k - 1U]));
	}
	el_dir = sum >= 0.0f ? 1 : -1;
	for (unsigned int k = 1; k < ARRAY_SIZE(raw); k++) {
		float step = wrap_countsf(el_counts(raw[k]) - el_counts(raw[k - 1U]));

		shell_print(sh, "step %u: %.1f deg el (error %.1f)", k, (double)counts_to_deg(step),
			    (double)(counts_to_deg(step) - 90.0f));
	}
	el_off = el_counts(raw[4]);
	memset(corr_a, 0, sizeof(corr_a));
	memset(corr_b, 0, sizeof(corr_b));
	shell_print(sh, "direction %s, offset %.1f deg el (raw %.1f at 0 deg el)",
		    el_dir > 0 ? "+ (encoder counts up with the field)" : "- (encoder counts down)",
		    (double)counts_to_deg(el_off), (double)raw[4]);
	shell_print(sh, "first vs last 0 deg point: %.1f deg el",
		    (double)counts_to_deg(wrap_countsf(el_counts(raw[0]) - el_off)));
	return 0;
}

/*
 * enc map [mA [settle ms]]: hold the current at MAP_N points over one
 * mechanical turn, forward and then backward, each point approached in
 * small steps from the same side. Per point, the error e = encoder angle -
 * commanded angle (electrical) holds the offset, the encoder error vs the
 * mechanical angle (smooth, a few harmonics per turn), cogging and
 * friction. The forward/backward mean cancels friction (half the
 * difference is reported as hysteresis); the mean over the turn is the
 * offset. MAP_N = 120 is no divisor of the 264 cogging periods per turn
 * (24 slots, 22 poles), so cogging averages out of the offset and shows up
 * at bin 264 mod 120 = 24; harmonics 1..CORR_HARM of the rest become the
 * correction used by enc_theta_el().
 */
#define MAP_N       120U
#define MAP_COGGING 264U /* Cogging periods per turn: lcm(24 slots, 22 poles). */
#define MAP_READS   32U

static float map_f[MAP_N];
static float map_b[MAP_N];

static int map_point(const struct shell *sh, float *theta, float to, float amps,
		     unsigned int settle, const char *pass, unsigned int k, float *raw)
{
	struct drive_stat st;
	int ret = drive_ramp(theta, to, amps);

	if (ret != 0) {
		return ret;
	}
	k_msleep(settle);
	drive_get(&st);
	if (!st.on) {
		return -EIO;
	}
	ret = read_mean(MAP_READS, raw);
	if (ret == 0) {
		shell_print(sh, "map,%s,%u,%.2f", pass, k, (double)*raw);
	}
	return ret;
}

/* Amplitude and phase of bin n of x[k] over the angles ph[k] * n. */
static void dft(const float *x, const float *ph, unsigned int n, float *a, float *b)
{
	*a = 0.0f;
	*b = 0.0f;
	for (unsigned int k = 0; k < MAP_N; k++) {
		struct foc_sincos sc = foc_sincos(foc_wrap_pi((float)n * ph[k]));

		*a += x[k] * sc.cos;
		*b += x[k] * sc.sin;
	}
	*a *= 2.0f / (float)MAP_N;
	*b *= 2.0f / (float)MAP_N;
}

static int cmd_map(const struct shell *sh, size_t argc, char **argv)
{
	float ma = argc > 1 ? strtof(argv[1], NULL) : 1000.0f;
	unsigned int settle = argc > 2 ? (unsigned int)strtoul(argv[2], NULL, 0) : 250U;
	float amps = ma * 1e-3f;
	float step = (float)FIT1036_PP * FOC_2PI_F / (float)MAP_N;
	float theta = -2.0f * step;
	int ret;

	shell_print(sh, "map: %u points per turn, %.1f deg el steps, %.0f mA, settle %u ms", MAP_N,
		    (double)(step * (180.0f / FOC_PI_F)), (double)ma, settle);
	ret = drive_hold(theta, amps);
	if (ret == 0) {
		k_msleep(settle);
	}
	for (unsigned int k = 0; k < MAP_N && ret == 0; k++) {
		ret = map_point(sh, &theta, (float)k * step, amps, settle, "f", k, &map_f[k]);
	}
	/* Overshoot by two points, then come back: every point approached from above. */
	if (ret == 0) {
		ret = drive_ramp(&theta, (float)(MAP_N + 2U) * step, amps);
	}
	for (unsigned int k = MAP_N; k > 0U && ret == 0; k--) {
		unsigned int i = k % MAP_N;

		ret = map_point(sh, &theta, (float)k * step, amps, settle, "b", i, &map_b[i]);
	}
	drive_off();
	if (ret != 0) {
		shell_error(sh, "map failed (%d), see drive status", ret);
		return ret;
	}

	/* Direction: the encoder travel over the forward pass. */
	float travel = 0.0f;

	for (unsigned int k = 1; k < MAP_N; k++) {
		travel += wrap_countsf(map_f[k] - map_f[k - 1U]);
	}
	el_dir = travel >= 0.0f ? 1 : -1;

	/* Errors in counts of an electrical turn, unwrapped around the first one. */
	static float m[MAP_N];
	static float ph[MAP_N];
	static float ph_cog[MAP_N];
	float ref = NAN;
	float off = 0.0f;
	float hyst = 0.0f;

	for (unsigned int k = 0; k < MAP_N; k++) {
		float cmd = fmodf((float)k * (float)FIT1036_PP * (float)ENC_COUNTS / (float)MAP_N,
				  (float)ENC_COUNTS);
		float ef = el_counts(map_f[k]) - cmd;
		float eb = el_counts(map_b[k]) - cmd;

		if (isnan(ref)) {
			ref = wrap_countsf(ef);
		}
		ef = ref + wrap_countsf(ef - ref);
		eb = ref + wrap_countsf(eb - ref);
		m[k] = 0.5f * (ef + eb);
		hyst += 0.5f * (ef - eb);
		off += m[k];
		/* Mechanical angle of the point, from the mean of both readings. */
		ph[k] = (map_f[k] + 0.5f * wrap_countsf(map_b[k] - map_f[k])) *
			(FOC_2PI_F / (float)ENC_COUNTS);
		ph_cog[k] = (float)k * FOC_2PI_F / (float)MAP_N;
	}
	off /= (float)MAP_N;
	hyst /= (float)MAP_N;

	static float res[MAP_N];

	for (unsigned int k = 0; k < MAP_N; k++) {
		m[k] -= off;
		res[k] = m[k];
	}

	shell_print(
		sh, "direction %s, offset %.2f deg el, friction hysteresis %.2f deg el",
		el_dir > 0 ? "+" : "-",
		(double)counts_to_deg(off - (float)ENC_COUNTS * floorf(off / (float)ENC_COUNTS)),
		(double)counts_to_deg(fabsf(hyst)));
	for (unsigned int n = 0; n < CORR_HARM; n++) {
		dft(m, ph, n + 1U, &corr_a[n], &corr_b[n]);
		shell_print(sh, "encoder error, %u per turn: %.2f deg el", n + 1U,
			    (double)counts_to_deg(
				    sqrtf(corr_a[n] * corr_a[n] + corr_b[n] * corr_b[n])));
	}

	float ca;
	float cb;

	dft(m, ph_cog, MAP_COGGING % MAP_N, &ca, &cb);
	shell_print(sh, "cogging (%u per turn, seen at bin %u): %.2f deg el", MAP_COGGING,
		    MAP_COGGING % MAP_N, (double)counts_to_deg(sqrtf(ca * ca + cb * cb)));

	/* Residual after the offset, the correction and the cogging line. */
	float rms = 0.0f;
	float peak = 0.0f;

	for (unsigned int k = 0; k < MAP_N; k++) {
		struct foc_sincos sc =
			foc_sincos(foc_wrap_pi((float)(MAP_COGGING % MAP_N) * ph_cog[k]));
		float r = res[k] - corr(map_f[k] + 0.5f * wrap_countsf(map_b[k] - map_f[k])) -
			  ca * sc.cos - cb * sc.sin;

		rms += r * r;
		peak = MAX(peak, fabsf(r));
	}
	shell_print(sh, "residual rms %.2f, peak %.2f deg el",
		    (double)counts_to_deg(sqrtf(rms / (float)MAP_N)), (double)counts_to_deg(peak));
	el_off = off - (float)ENC_COUNTS * floorf(off / (float)ENC_COUNTS);
	shell_print(sh, "offset and correction set for enc angle; for enc_cal.h:");
	shell_print(sh, "#define ENC_CAL_DIR        %d", el_dir);
	shell_print(sh, "#define ENC_CAL_OFFSET_DEG %.3ff", (double)counts_to_deg(el_off));
	shell_print(sh, "#define ENC_CAL_A_DEG      {%.3ff, %.3ff, %.3ff, %.3ff}",
		    (double)counts_to_deg(corr_a[0]), (double)counts_to_deg(corr_a[1]),
		    (double)counts_to_deg(corr_a[2]), (double)counts_to_deg(corr_a[3]));
	shell_print(sh, "#define ENC_CAL_B_DEG      {%.3ff, %.3ff, %.3ff, %.3ff}",
		    (double)counts_to_deg(corr_b[0]), (double)counts_to_deg(corr_b[1]),
		    (double)counts_to_deg(corr_b[2]), (double)counts_to_deg(corr_b[3]));
	return 0;
}

/*
 * enc watch: print the magnet quality every WATCH_MS until "enc watch"
 * again, for centring the sensor board. AGC near the middle of its range
 * (64 of 0..128 at 3.3 V) means a good air gap; a magnitude that stays
 * constant while the rotor turns by hand means the chip is on the axis.
 */
#define WATCH_MS     250
#define WATCH_WINDOW 8U /* Lines per min/max window: 2 s. */
#define AGC_MAX      128U
#define BAR_LEN      16U

static void watch_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(watch_work, watch_fn);
static bool watching;

static void watch_fn(struct k_work *work)
{
	static uint16_t mag_lo;
	static uint16_t mag_hi;
	static unsigned int n;
	struct enc_sample s;
	uint8_t st;
	uint8_t agc;
	uint8_t b[2];

	if (enc_read(&s) != 0 || i2c_reg_read_byte_dt(&enc_i2c, REG_STATUS, &st) != 0 ||
	    i2c_reg_read_byte_dt(&enc_i2c, REG_AGC, &agc) != 0 ||
	    i2c_burst_read_dt(&enc_i2c, REG_MAGNITUDE, b, sizeof(b)) != 0) {
		printk("enc watch: I2C error\n");
	} else {
		uint16_t mag = sys_get_be16(b) & 0x0FFFU;
		char bar[BAR_LEN + 1U];
		unsigned int fill = MIN(agc, AGC_MAX) * BAR_LEN / AGC_MAX;

		if (n % WATCH_WINDOW == 0U) {
			mag_lo = mag;
			mag_hi = mag;
		}
		mag_lo = MIN(mag_lo, mag);
		mag_hi = MAX(mag_hi, mag);
		n++;
		for (unsigned int k = 0; k < BAR_LEN; k++) {
			bar[k] = k < fill ? '#' : (k == BAR_LEN / 2U ? '|' : '.');
		}
		bar[BAR_LEN] = '\0';

		const char *q = (st & BIT(5)) == 0U   ? "NO MAGNET"
				: (st & BIT(4)) != 0U ? "too weak"
				: (st & BIT(3)) != 0U ? "too strong"
						      : "ok";

		printk("AGC %3u/%u [%s] mag %4u, 2 s %4u..%4u (swing %2u %%), %-10s mech %6.1f\n",
		       agc, AGC_MAX, bar, mag, mag_lo, mag_hi,
		       (unsigned int)((mag_hi - mag_lo) * 100U / MAX(mag_hi, 1U)), q,
		       (double)counts_to_deg((float)s.raw));
	}
	if (watching) {
		(void)k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(WATCH_MS));
	}
}

static int cmd_watch(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	watching = !watching;
	if (watching) {
		shell_print(sh, "watching; AGC target about %u ('|'), 'enc watch' again to stop",
			    AGC_MAX / 2U);
		(void)k_work_reschedule(&watch_work, K_NO_WAIT);
	} else {
		(void)k_work_cancel_delayable(&watch_work);
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	enc_cmds, SHELL_CMD(angle, NULL, "Angle and magnet status", cmd_angle),
	SHELL_CMD_ARG(rate, NULL, "Read time and rate: [n]", cmd_rate, 1, 1),
	SHELL_CMD_ARG(noise, NULL, "Angle noise from n reads: [n]", cmd_noise, 1, 1),
	SHELL_CMD_ARG(filter, NULL, "Show or set the filter: [sf 0..3 [fth 0..7]]", cmd_filter, 1,
		      2),
	SHELL_CMD_ARG(align, NULL, "Electrical offset and direction: [mA [settle ms]]", cmd_align,
		      1, 2),
	SHELL_CMD_ARG(map, NULL, "Offset and encoder error over one turn: [mA [settle ms]]",
		      cmd_map, 1, 2),
	SHELL_CMD(watch, NULL, "Print the magnet quality every 250 ms (toggle)", cmd_watch),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(enc, &enc_cmds, "AS5600 reference encoder", NULL);
