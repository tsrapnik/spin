/*
 * SPDX-License-Identifier: MIT
 *
 * Motor demos (see README.rst): the user button cycles through five
 * applications, the potentiometer drives each of them. The logic is in
 * demos.c; this file reads the pot and the button, blinks the application
 * number on the LED and passes the commands to the motor device.
 *
 * The application side is integer arithmetic in both builds (demos.h
 * units: mrad, mrad/s, uNm, us); only the motor_value helpers below differ
 * between the float build (SI) and the fixed-point build (milli-SI).
 */

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>
#include <pmsm/motors/fit1036.h>

#include "demos.h"
#include "sound.h"
#include "touch.h"

#define MOTOR_NODE DT_NODELABEL(motor0)
#define PS_NODE    DT_PHANDLE(MOTOR_NODE, power_stage)

/* The pot is the first aux-adc-channels input of the STM32 power stage. */
#define HAS_POT_ADC                                                                                \
	(IS_ENABLED(CONFIG_PMSM_POWER_STAGE_STM32) && DT_NODE_HAS_PROP(PS_NODE, aux_adc_channels))
#if HAS_POT_ADC || defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
#include <pmsm/power_stage_stm32.h>
#endif

/*
 * The housing touch front end (docs/HARDWARE.md) is the second
 * aux-adc-channels input; without it "demo touch <permille>" stands in.
 */
#if HAS_POT_ADC
#define HAS_TOUCH_ADC (DT_PROP_LEN(PS_NODE, aux_adc_channels) >= 2)
#else
#define HAS_TOUCH_ADC 0
#endif
#if HAS_TOUCH_ADC
#define TOUCH_VREF_MV DT_PROP(PS_NODE, adc_vref_millivolts)
#else
#define TOUCH_VREF_MV 3300
#endif
/* Released divider ratio of the simulated housing (bench: 0.90), Q24. */
#define TOUCH_SIM_R (TOUCH_ONE / 10 * 9)
#define ADC_COUNTS  4096

#define PERIOD_MS         DEMO_PERIOD_MS
/* Pot low-pass time constant, us. */
#define POT_TAU_US        20000
/* i_q low-pass for the touch detector, us. */
#define TOUCH_IQ_US       10000
/* Button: stable for this many periods counts; presses closer than this are ignored. */
#define BTN_STABLE        10
#define BTN_GAP_MS        250
/* LED: the application number in blinks, repeated every LED_CYCLE_MS. */
#define LED_ON_MS         150
#define LED_PITCH_MS      400
#define LED_CYCLE_MS      2500
/* RUN seen this many periods before the position is valid (origin set). */
#define RUN_SETTLE        2
/*
 * Per-turn detent feedforward: placed once after power-up (kept across
 * restarts), sweeping ALIGN_DEG each way at ALIGN_RPM (about 4 s, sim and
 * bench: docs/LOG.md P4.4).
 */
#define ALIGN_DEG         90
#define ALIGN_RPM         10
/* mrad per degree and mrad/s per rpm, 1e-3. */
#define MRAD_PER_DEG_M3   17453
#define MRAD_S_PER_RPM_M3 104720

/*
 * Switching: hold at 0 until the mean speed (position change over
 * STILL_WIN_MS) stays below STILL_RPM for STILL_WINS windows in a row (at
 * most HOLD_MS), then stop. Below CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM, which
 * the motor checks over the last 50..100 ms, the sound may start at once.
 * Not the speed estimate itself: at standstill under HFI it oscillates by
 * tens of rpm on the bench (docs/LOG.md, demo switch hangs on the bench).
 */
#define STILL_MRAD_S  (8 * CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM * MRAD_S_PER_RPM_M3 / 10000)
#define STILL_WIN_MS  50
#define STILL_WINS    2
#define HOLD_MS       3000
/* A sound refused because the rotor may coast: retry for this long, ms. */
#define SOUND_WAIT_MS (CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS + 1000)

/* The sound of each application (samples/common/sound, doc/motor_demo.pdf). */
static const char *const app_sound[DEMO_COUNT] = {
	[DEMO_SPEED] = "speed", [DEMO_POSITION] = "position", [DEMO_MULTITURN] = "multiturn",
	[DEMO_KNOB] = "knob",   [DEMO_FREE] = "freewheel",
};

/*
 * Zero-friction feedforward: friction torque (uNm) over speed (rpm).
 * nucleo_c542rc: steady-state i_q x K_t in speed mode on the bench
 * (FIT1036 + IHM16M1, 24 V, HFI with the HF angle map and the detent
 * feedforward; docs/LOG.md, P4.4 zero friction), 2 s means of the 10 ms
 * records at the measured speeds, mean of both directions (they agree
 * within 0.3 mNm). Far above the 2.1 mNm standstill bearing friction.
 * Re-measured with the whole-turn refined and per-turn detent feedforward
 * (2026-12-06): a narrow bump of +1.8 mNm at 860 rpm (+-15 rpm, four
 * repeats), mapped point by point.
 * native_sim: the sample's plant, "sim friction 2" + 20 uNm s/rad viscous.
 */
#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
static const int32_t fric_rpm[] = {10, 1000};
static const int32_t fric_unm[] = {2000, 4100};
#else
static const int32_t fric_rpm[] = {10,  29,  50,  79,  108, 138, 168, 207, 260, 361, 460, 560,
				   661, 761, 805, 825, 840, 850, 860, 875, 889, 904, 945};
static const int32_t fric_unm[] = {5900,  6280,  6740,  7290,  8130,  8620,  9260,  9670,
				   11000, 12340, 13480, 14420, 15450, 16030, 16390, 16350,
				   16590, 17110, 18260, 17210, 16580, 16940, 17020};
#endif

/*
 * motor_value <-> integers. mv_to(v, n): the quantity in units of 1/n of
 * its SI unit (n = 1000: mrad, mA, mV, ...); mv_from() back. tq_from(): a
 * torque from uNm.
 */
#if defined(CONFIG_PMSM_FOC_FIXED)
static int32_t mv_to(motor_value v, int32_t n)
{
	int64_t x = (int64_t)v * n;

	return (int32_t)CLAMP((x >= 0) ? (x + 500) / 1000 : -((-x + 500) / 1000), INT32_MIN,
			      INT32_MAX);
}

static motor_value mv_from(int32_t x, int32_t n)
{
	int64_t v = (int64_t)x * 1000;

	return (motor_value)CLAMP((v >= 0) ? (v + n / 2) / n : -((-v + n / 2) / n), INT32_MIN,
				  INT32_MAX);
}

static motor_value tq_from(int32_t unm)
{
	return unm;
}
#else
#include <math.h>

static int32_t mv_to(motor_value v, int32_t n)
{
	float x = v * (float)n;

	/* NaN gives 0. */
	return (x >= 2147483520.0f)    ? INT32_MAX
	       : (x <= -2147483520.0f) ? INT32_MIN
	       : (x == x)              ? (int32_t)lrintf(x)
				       : 0;
}

static motor_value mv_from(int32_t x, int32_t n)
{
	return (float)x / (float)n;
}

static motor_value tq_from(int32_t unm)
{
	return mv_from(unm, 1000000);
}
#endif

static const struct device *const motor = DEVICE_DT_GET(MOTOR_NODE);

#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(sw0))
static const struct gpio_dt_spec btn = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
#define HAS_BTN 1
#else
#define HAS_BTN 0
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(led0))
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#define HAS_LED 1
#else
#define HAS_LED 0
#endif

/* Shell requests to the loop: next application, a given one, a pot value. */
static atomic_t req_next;
static atomic_t req_app = ATOMIC_INIT(-1);
static atomic_t pot_override = ATOMIC_INIT(-1); /* permille, -1: none */
/* "demo kick": extra torque on top of a torque command (a hand), uNm, until kick_end ms. */
static atomic_t kick_unm;
static atomic_t kick_end;
/* Speed observer, Hz (DT speed-observer-hz, "demo obs"); 0: the knob damps on the 1 ms speed. */
static atomic_t obs_hz = ATOMIC_INIT(DT_PROP(MOTOR_NODE, speed_observer_hz));

/* Running state, read by "demo show" (display only, not locked). */
static struct demo d;
static struct demo_cmd last_cmd;
static int32_t pot; /* ppm */
static struct touch tc;
/* "demo touch <permille>": simulated drop of the divider ratio (no front end). */
static atomic_t touch_drop;
static atomic_t touch_events;
static int32_t touch_iq; /* Smoothed i_q for the detector, uA. */
/*
 * Cost of the touch read (ADC) and of the detector step, hardware cycles:
 * last, smallest and largest of each. Wall time: the PWM interrupt runs in
 * between, so the minimum is the cost of a step it did not interrupt.
 */
struct cyc_stat {
	uint32_t last, min, max;
};
static struct cyc_stat touch_read_cyc = {.min = UINT32_MAX};
static struct cyc_stat touch_step_cyc = {.min = UINT32_MAX};
/* Set by "demo touch": the loop starts new statistics (single writer). */
static atomic_t touch_cyc_reset;
/*
 * "demo touch cost": for this many loop steps the detector step runs once more
 * on a copy of its state, always gated on, with interrupts locked (≈ 5 us).
 * The PWM interrupt is zero-latency and still runs: a minimum well under its
 * run time (≈ 21 us) is the cost of an uninterrupted step. That needs a gap
 * between two interrupts longer than the step: in the speed and position
 * applications (ISR ≈ 20.5 us), not in the others (≈ 21.5 us).
 */
#define TOUCH_COST_CLEAN_NS 15000U
#define TOUCH_COST_STEPS    200
static atomic_t touch_cost_left;
static struct cyc_stat touch_cost_cyc;

static void cyc_note(struct cyc_stat *c, uint32_t v)
{
	c->last = v;
	c->min = MIN(c->min, v);
	c->max = MAX(c->max, v);
}

/*
 * Knock recording ("demo log"): per LOG_MS the loop stores min / mean / max
 * of i_q and of the fast speed and the mean torque command in a ring the
 * shell command drains (printing from the 1 ms loop would block it).
 */
#define LOG_MS 10
#define LOG_N  256
struct log_rec {
	uint32_t t;                 /* ms */
	int16_t iq_min, iq, iq_max; /* 0.1 mA */
	int16_t w_min, w, w_max;    /* 0.01 rad/s */
	int16_t tq;                 /* torque command, uNm (torque modes) */
	int32_t pos;                /* position, mrad */
	uint8_t app;
	uint8_t tap; /* A double tap was detected in this record. */
};
static struct log_rec log_ring[LOG_N];
static atomic_t log_head; /* Records written (loop). */
static atomic_t log_on;

static uint32_t abs32(int32_t v)
{
	return (v < 0) ? 0U - (uint32_t)v : (uint32_t)v;
}

static int16_t sat16(int64_t x)
{
	return (int16_t)CLAMP(x, INT16_MIN, INT16_MAX);
}

/* Mean of \p n values summing to \p s, rounded. */
static int64_t mean(int64_t s, int n)
{
	return (s >= 0) ? (s + n / 2) / n : -((-s + n / 2) / n);
}

/* One loop period into the record being built; stores it every LOG_MS. */
static __noinline void log_step(uint32_t now, const struct motor_status *st, enum demo_app app,
				bool tap)
{
	static struct {
		int n;
		int64_t iq_s, w_s, tq_s, pos_s;
		int32_t iq_lo, iq_hi, w_lo, w_hi;
		bool tap;
	} a;
	int32_t iq = mv_to(st->i.q, 10000);         /* 0.1 mA */
	int32_t w = mv_to(st->position_speed, 100); /* 0.01 rad/s */

	if (atomic_get(&log_on) == 0) {
		a.n = 0;
		return;
	}
	if (a.n == 0) {
		a.iq_lo = a.iq_hi = iq;
		a.w_lo = a.w_hi = w;
		a.iq_s = a.w_s = a.tq_s = a.pos_s = 0;
		a.tap = false;
	}
	a.pos_s += st->position_loop ? mv_to(st->position, 1000) : 0;
	a.tap |= tap;
	a.n++;
	a.iq_s += iq;
	a.iq_lo = MIN(a.iq_lo, iq);
	a.iq_hi = MAX(a.iq_hi, iq);
	a.w_s += w;
	a.w_lo = MIN(a.w_lo, w);
	a.w_hi = MAX(a.w_hi, w);
	a.tq_s += (last_cmd.kind == DEMO_CMD_TORQUE) ? last_cmd.value : 0;
	if (a.n * PERIOD_MS < LOG_MS) {
		return;
	}

	atomic_val_t h = atomic_get(&log_head);
	struct log_rec *r = &log_ring[h % LOG_N];

	r->t = now;
	r->iq_min = sat16(a.iq_lo);
	r->iq = sat16(mean(a.iq_s, a.n));
	r->iq_max = sat16(a.iq_hi);
	r->w_min = sat16(a.w_lo);
	r->w = sat16(mean(a.w_s, a.n));
	r->w_max = sat16(a.w_hi);
	r->tq = sat16(mean(a.tq_s, a.n));
	r->pos = (int32_t)mean(a.pos_s, a.n);
	r->app = (uint8_t)app;
	r->tap = a.tap ? 1U : 0U;
	atomic_set(&log_head, h + 1);
	a.n = 0;
}

/*
 * Touch recording ("demo touch log"): every TLOG_MS a record with the raw
 * ADC count of each loop period and the block's means, drained by the shell
 * command.
 */
#define TLOG_MS      20
#define TLOG_N       32
#define TLOG_TOUCHED BIT(0)
#define TLOG_EVENT   BIT(1)
#define TLOG_GATE    BIT(2)
struct tlog_rec {
	uint32_t t;            /* ms */
	uint16_t raw[TLOG_MS]; /* ADC counts, one per loop period */
	uint16_t vbus;         /* mV */
	uint16_t r, base;      /* divider ratio and its baseline, 1e-4 */
	int16_t w;             /* 0.01 rad/s */
	int16_t iq;            /* 0.1 mA */
	uint8_t app, state, flags;
};
static struct tlog_rec tlog_ring[TLOG_N];
static atomic_t tlog_head; /* Records written (loop). */
static atomic_t tlog_on;
/*
 * Recording goes on until this time, ms: TLOG_HOLD_MS past the end of the
 * shell command, so the next command continues without a gap.
 */
static atomic_t tlog_until;
#define TLOG_HOLD_MS 500

/* A Q24 ratio in 1e-4. */
static int32_t ratio_e4(int32_t q24)
{
	return (int32_t)(((int64_t)q24 * 10000 + TOUCH_ONE / 2) >> 24);
}

static __noinline void tlog_step(uint32_t now, const struct motor_status *st, enum demo_app app,
				 uint16_t raw, bool gate, bool event)
{
	static struct {
		int n;
		int64_t vbus_s, w_s, iq_s;
		uint8_t flags;
		uint16_t raw[TLOG_MS];
	} a;

	if (atomic_get(&tlog_on) != 0 && (int32_t)(now - (uint32_t)atomic_get(&tlog_until)) > 0) {
		atomic_set(&tlog_on, 0);
	}
	if (atomic_get(&tlog_on) == 0) {
		a.n = 0;
		return;
	}
	if (a.n == 0) {
		a.vbus_s = a.w_s = a.iq_s = 0;
		a.flags = 0U;
	}
	a.raw[a.n++] = raw;
	a.vbus_s += mv_to(st->vbus, 1000);
	a.w_s += mv_to(st->position_speed, 100);
	a.iq_s += mv_to(st->i.q, 10000);
	a.flags |= (tc.touched ? TLOG_TOUCHED : 0U) | (event ? TLOG_EVENT : 0U) |
		   (gate ? TLOG_GATE : 0U);
	if (a.n < TLOG_MS) {
		return;
	}

	atomic_val_t h = atomic_get(&tlog_head);
	struct tlog_rec *r = &tlog_ring[h % TLOG_N];

	r->t = now;
	memcpy(r->raw, a.raw, sizeof(r->raw));
	r->vbus = (uint16_t)CLAMP(mean(a.vbus_s, a.n), 0, UINT16_MAX);
	r->r = (uint16_t)CLAMP(ratio_e4(tc.r), 0, UINT16_MAX);
	r->base = (uint16_t)CLAMP(ratio_e4(tc.base), 0, UINT16_MAX);
	r->w = sat16(mean(a.w_s, a.n));
	r->iq = sat16(mean(a.iq_s, a.n));
	r->app = (uint8_t)app;
	r->state = (uint8_t)st->state;
	r->flags = a.flags;
	atomic_set(&tlog_head, h + 1);
	a.n = 0;
}

/* The pump output in ADC counts (0..ADC_COUNTS - 1); -1 if the read failed. */
static int32_t touch_read(int32_t vbus_mv)
{
#if HAS_TOUCH_ADC
	uint16_t raw;

	ARG_UNUSED(vbus_mv);
	if (power_stage_stm32_read_aux(DEVICE_DT_GET(PS_NODE), 1, &raw) == 0) {
		return raw;
	}
	return -1;
#else
	int32_t r = (int32_t)((int64_t)TOUCH_SIM_R * (1000 - atomic_get(&touch_drop)) / 1000);
	int64_t uv = touch_vout(&tc, r, vbus_mv);

	return (int32_t)CLAMP((uv * ADC_COUNTS + TOUCH_VREF_MV * 500) / (TOUCH_VREF_MV * 1000), 0,
			      ADC_COUNTS - 1);
#endif
}

/* ADC counts to the pump output, uV. */
static int32_t touch_uv(int32_t counts)
{
	return (int32_t)((int64_t)counts * TOUCH_VREF_MV * 1000 / ADC_COUNTS);
}

/* The pot, ppm of its travel. */
static int32_t pot_read(void)
{
	atomic_val_t ov = atomic_get(&pot_override);

	if (ov >= 0) {
		return (int32_t)ov * 1000;
	}
#if HAS_POT_ADC
	uint16_t raw;

	if (power_stage_stm32_read_aux(DEVICE_DT_GET(PS_NODE), 0, &raw) == 0) {
		int32_t r = (int32_t)((int64_t)raw * DEMO_POT_ONE / ADC_COUNTS);

		return IS_ENABLED(CONFIG_DEMO_POT_INVERT) ? DEMO_POT_ONE - r : r;
	}
#endif
	return DEMO_POT_ONE / 2;
}

static bool button_pressed(int64_t now)
{
#if HAS_BTN
	static int stable;
	static bool state;
	static int64_t t_last = -BTN_GAP_MS;
	bool raw = gpio_pin_get_dt(&btn) > 0;

	if (raw == state) {
		stable = 0;
		return false;
	}
	if (++stable < BTN_STABLE) {
		return false;
	}
	stable = 0;
	state = raw;
	if (raw && now - t_last >= BTN_GAP_MS) {
		t_last = now;
		return true;
	}
#else
	ARG_UNUSED(now);
#endif
	return false;
}

static void led_update(int64_t now, enum demo_app app)
{
#if HAS_LED
	int64_t t = now % LED_CYCLE_MS;
	int64_t k = t / LED_PITCH_MS;
	bool on = k <= (int64_t)app && t % LED_PITCH_MS < LED_ON_MS;

	(void)gpio_pin_set_dt(&led, on ? 1 : 0);
#else
	ARG_UNUSED(now);
	ARG_UNUSED(app);
#endif
}

static void send(const struct demo_cmd *c)
{
	int ret = 0;

	if (c->kind == DEMO_CMD_SPEED) {
		ret = motor_set_speed(motor, mv_from(c->value, 1000));
	} else if (c->kind == DEMO_CMD_POSITION) {
		ret = motor_set_position(motor, mv_from(c->value, 1000), mv_from(c->speed, 1000));
	} else if (c->kind == DEMO_CMD_TORQUE) {
		ret = motor_set_torque(motor, tq_from(c->value));
	}
	if (ret != 0) {
		printk("motor command failed (%d)\n", ret);
	}
}

/* Bring the rotor to rest and stop: the sound needs STOP and a still rotor. */
static void stop_still(void)
{
	struct motor_status st;
	int still = 0;

	/*
	 * A switch during the startup (HF lock, polarity, align, I/f): let it
	 * reach RUN first. The speed estimate there is no rotor speed (with HFI
	 * the PLL is still locking, hundreds of rpm), and a stop from it makes
	 * motor_excite_start() refuse the sound for the full coast-down
	 * allowance, CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS.
	 */
	(void)motor_get_status(motor, &st);
	for (int t = 0; t < HOLD_MS && st.state != FOC_STATE_RUN && st.state != FOC_STATE_STOP &&
			st.state != FOC_STATE_FAULT;
	     t++) {
		k_msleep(1);
		(void)motor_get_status(motor, &st);
	}

	/* Speed mode at 0 (with HFI a position ramp): brakes and holds. */
	if (st.state == FOC_STATE_RUN) {
		int64_t t_end = k_uptime_get() + HOLD_MS;
		int64_t t_win = k_uptime_get();
		int32_t p_win = mv_to(st.position, 1000);

		(void)motor_set_speed(motor, mv_from(0, 1));
		while (still < STILL_WINS && k_uptime_get() < t_end) {
			k_msleep(1);
			(void)motor_get_status(motor, &st);
			if (st.state != FOC_STATE_RUN) {
				break;
			}

			int64_t span = k_uptime_get() - t_win;

			if (span < STILL_WIN_MS) {
				continue;
			}
			/*
			 * Mean speed over the window, mrad/s mechanical (no position
			 * loop: the estimate).
			 */
			int32_t p = mv_to(st.position, 1000);
			int64_t w = st.position_loop ? (int64_t)(p - p_win) * 1000 / span
						     : mv_to(st.speed, 1000);

			w = (w < 0) ? -w : w;
			still = (w < STILL_MRAD_S) ? still + 1 : 0;
			p_win = p;
			t_win += span;
		}
	}
	(void)motor_stop(motor);
	for (int t = 0; t < 20 && st.state != FOC_STATE_STOP; t++) {
		k_msleep(1);
		(void)motor_get_status(motor, &st);
	}
	k_msleep(2); /* The controller in STOP too. */
}

/* Play the sound of \p app and wait for its end; skipped if the motor refuses. */
static void play_sound(enum demo_app app)
{
	int64_t end = k_uptime_get() + SOUND_WAIT_MS;
	int ret;

	while ((ret = sound_play(motor, app_sound[app], CONFIG_DEMO_SOUND_MA)) == -EAGAIN &&
	       k_uptime_get() < end) {
		k_msleep(50);
	}
	if (ret != 0) {
		printk("sound %s: not played (%d)\n", app_sound[app], ret);
		return;
	}
	while (sound_playing()) {
		k_msleep(5);
	}
}

static void start_motor(void)
{
	int ret = motor_start(motor, mv_from(0, 1));

	if (ret != 0) {
		printk("motor start failed (%d)\n", ret);
	}
}

/*
 * After a reset or a fault the d axis is unknown (electrical 0 at boot), so the
 * sound axis (SOUND_AXIS_DEG_DEFAULT from d) would be an arbitrary angle and
 * the loudness random. A brief run (start, hold, stop) leaves the real d axis.
 */
static void find_d_axis(void)
{
	start_motor();
	stop_still();
}

#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
/*
 * The detector on a scripted housing (1 ms steps, 24 V): a double tap is
 * one event, one tap or a long grab none. The full set is tests/touch.
 */
static int touch_run(struct touch *t, int32_t drop_permille, int ms)
{
	int32_t r = (int32_t)((int64_t)TOUCH_SIM_R * (1000 - drop_permille) / 1000);
	int hits = 0;

	for (int k = 0; k < ms; k++) {
		int32_t v = touch_vout(t, r, 24000);

		hits += touch_step(t, v, 24000, 0, true, 1000U) ? 1 : 0;
	}
	return hits;
}

static void touch_self_check(void)
{
	struct touch t = tc;
	int dbl = touch_run(&t, 0, 1000);

	dbl += touch_run(&t, 100, 100) + touch_run(&t, 0, 150);
	dbl += touch_run(&t, 100, 100) + touch_run(&t, 0, 1000);

	int one = touch_run(&t, 100, 100) + touch_run(&t, 0, 1000);
	int grab = touch_run(&t, 200, 3000) + touch_run(&t, 0, 1000);
	bool ok = dbl == 1 && one == 0 && grab == 0;

	printk("touch self-check: %s (double tap %d, one tap %d, grab %d)\n", ok ? "ok" : "FAILED",
	       dbl, one, grab);
}
#endif

int main(void)
{
	if (!device_is_ready(motor)) {
		printk("%s: not ready\n", motor->name);
		return 0;
	}
#if HAS_BTN
	if (gpio_is_ready_dt(&btn)) {
		(void)gpio_pin_configure_dt(&btn, GPIO_INPUT);
	}
#endif
#if HAS_LED
	if (gpio_is_ready_dt(&led)) {
		(void)gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	}
#endif

	const struct demo_cfg cfg = {
		.cw = IS_ENABLED(CONFIG_DEMO_CW_NEGATIVE) ? -1 : 1,
		.pot_range = CONFIG_DEMO_POT_RANGE_DEG * MRAD_PER_DEG_M3 / 1000,
		.inertia = FIT1036_INERTIA_NANO_KG_M2,
		.fric_rpm = fric_rpm,
		.fric_unm = fric_unm,
		.fric_n = ARRAY_SIZE(fric_rpm),
	};
	enum demo_app app = DEMO_SPEED;
	bool entered = false;
	bool fault_shown = false;
	int run_n = 0;
	bool aligned = false;

	pot = pot_read();
	int64_t t_prev = k_uptime_ticks();

	demo_init(&d, &cfg);
	touch_init(&tc, DT_PROP(PS_NODE, pwm_frequency_hz), TOUCH_RL_OHM, TOUCH_CM_PF, TOUCH_VD_UV);
#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
	touch_self_check();
#endif
	printk("motor demo ready: button, double tap or 'demo next' cycles, app 1: %s\n",
	       demo_name(app));
	find_d_axis();
	play_sound(app);
	start_motor();

	while (true) {
		k_msleep(PERIOD_MS);

		int64_t ticks = k_uptime_ticks();
		int64_t now = k_ticks_to_ms_floor64(ticks);
		uint32_t dt = (uint32_t)MIN(k_ticks_to_us_floor64(ticks - t_prev), UINT32_MAX);
		struct motor_status st;
		atomic_val_t want = atomic_set(&req_app, -1);
		bool next = atomic_set(&req_next, 0) != 0;

		t_prev = ticks;
		pot += (int32_t)((int64_t)(pot_read() - pot) * MIN(dt, POT_TAU_US) / POT_TAU_US);
		(void)motor_get_status(motor, &st);

		if (button_pressed(now)) {
			next = true;
		}
		/*
		 * Double tap on the housing = the button. The bridge's edges are
		 * the excitation: evaluated while the drive is on.
		 */
		uint32_t c0 = k_cycle_get_32();
		bool gate = st.state != FOC_STATE_STOP && st.state != FOC_STATE_FAULT;
		int32_t vbus_mv = mv_to(st.vbus, 1000);
		int32_t tr = touch_read(vbus_mv);
		uint32_t c1 = k_cycle_get_32();
		/* A failed read: as a bus too low to evaluate (nothing changes). */
		int32_t vb_eval = (tr >= 0) ? vbus_mv : 0;
		int32_t tv = touch_uv(MAX(tr, 0));

		/* |i_q| over about 10 ms: above TOUCH_I_MAX_UA a hand forces the rotor. */
		touch_iq += (int32_t)((int64_t)(mv_to(st.i.q, 1000000) - touch_iq) *
				      MIN(dt, TOUCH_IQ_US) / TOUCH_IQ_US);

		if (atomic_get(&touch_cost_left) > 0) {
			struct touch cp = tc;
			unsigned int key = irq_lock();
			uint32_t b0 = k_cycle_get_32();

			(void)touch_step(&cp, tv, vb_eval, touch_iq, true, dt);
			uint32_t b = k_cycle_get_32() - b0;

			irq_unlock(key);
			cyc_note(&touch_cost_cyc, b);
			atomic_dec(&touch_cost_left);
		}

		bool tap = touch_step(&tc, tv, vb_eval, touch_iq, gate, dt);

		if (atomic_cas(&touch_cyc_reset, 1, 0)) {
			touch_read_cyc = (struct cyc_stat){.min = UINT32_MAX};
			touch_step_cyc = (struct cyc_stat){.min = UINT32_MAX};
		}
		cyc_note(&touch_read_cyc, c1 - c0);
		cyc_note(&touch_step_cyc, k_cycle_get_32() - c1);
		log_step((uint32_t)now, &st, app, tap);
		tlog_step((uint32_t)now, &st, app, (uint16_t)MAX(tr, 0), gate, tap);
		if (tap) {
			atomic_inc(&touch_events);
			/* While a log records, a double tap is only marked there. */
			if (atomic_get(&log_on) == 0 && atomic_get(&tlog_on) == 0) {
				printk("double tap\n");
				next = true;
			}
		}
		if (st.state == FOC_STATE_FAULT) {
			if (!fault_shown) {
				printk("motor fault 0x%x: press the button to restart\n",
				       st.faults);
				fault_shown = true;
			}
			if (next || want >= 0) {
				(void)motor_stop(motor);
				k_msleep(10);
				find_d_axis();
				play_sound(app);
				start_motor();
				touch_pause(&tc);
				fault_shown = false;
				entered = false;
			}
			led_update(now, app);
			continue;
		}
		if (next) {
			app = (enum demo_app)((app + 1) % DEMO_COUNT);
		} else if (want >= 0) {
			app = (enum demo_app)(want % DEMO_COUNT);
		}
		if (next || want >= 0) {
			/* Stop, the new application's sound, start again (new origin). */
			printk("app %d: %s\n", app + 1, demo_name(app));
			stop_still();
			play_sound(app);
			start_motor();
			touch_pause(&tc);
			entered = false;
			run_n = 0;
			/* Requests made meanwhile are dropped. */
			atomic_set(&req_next, 0);
			atomic_set(&req_app, -1);
			t_prev = k_uptime_ticks();
			continue;
		}
		led_update(now, app);

		/* Commands need the closed loop: the position counts from its start. */
		run_n = (st.state == FOC_STATE_RUN && st.position_loop) ? MIN(run_n + 1, RUN_SETTLE)
									: 0;
		if (run_n < RUN_SETTLE) {
			entered = false;
			continue;
		}

		if (!aligned) {
			motor_value corr = mv_from(0, 1);
			int k = motor_align_detent(
				motor, mv_from(ALIGN_DEG * MRAD_PER_DEG_M3 / 1000, 1000),
				mv_from(ALIGN_RPM * MRAD_S_PER_RPM_M3 / 1000, 1000), &corr);

			/* Only once: without the property, or on failure, the demos run without. */
			aligned = true;
			if (k >= 0) {
				printk("per-turn detent placed (k %d, correlation %d %%)\n", k,
				       (int)mv_to(corr, 100));
			} else if (k != -ENODATA) {
				printk("per-turn detent not placed (%d)\n", k);
			}
			t_prev = k_uptime_ticks();
			continue;
		}

		const struct demo_in in = {
			.pot = pot,
			.pos = mv_to(st.position, 1000),
			.speed = mv_to(st.speed, 1000),
			.speed_fast = mv_to(st.position_speed, 1000),
			.speed_obs = mv_to(st.observer_speed, 1000),
			.has_obs = atomic_get(&obs_hz) > 0,
			.dt = dt,
		};
		struct demo_cmd c = entered ? demo_step(&d, &in) : demo_enter(&d, app, pot, in.pos);

		entered = true;
		if (c.kind == DEMO_CMD_TORQUE &&
		    (int32_t)((uint32_t)k_uptime_get() - (uint32_t)atomic_get(&kick_end)) < 0) {
			struct demo_cmd ck = c;

			ck.value += (int32_t)atomic_get(&kick_unm);
			send(&ck);
		} else {
			send(&c);
		}
		if (c.kind != DEMO_CMD_NONE) {
			last_cmd = c;
		}
	}
	return 0;
}

static int parse(const struct shell *sh, const char *arg, long min, long max, long *v)
{
	int err = 0;

	*v = shell_strtol(arg, 10, &err);
	if (err != 0 || *v < min || *v > max) {
		shell_error(sh, "%s: expected an integer in [%ld, %ld]", arg, min, max);
		return -EINVAL;
	}
	return 0;
}

static int cmd_next(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	atomic_set(&req_next, 1);
	return 0;
}

static int cmd_app(const struct shell *sh, size_t argc, char **argv)
{
	long v;
	int ret = parse(sh, argv[1], 1, DEMO_COUNT, &v);

	ARG_UNUSED(argc);
	if (ret == 0) {
		atomic_set(&req_app, v - 1);
	}
	return ret;
}

/* demo kick <mNm> <ms>: add a torque for a while, as a hand would (torque modes only). */
static int cmd_kick(const struct shell *sh, size_t argc, char **argv)
{
	long mnm;
	long ms;
	int ret = parse(sh, argv[1], -200, 200, &mnm);

	ARG_UNUSED(argc);
	if (ret == 0) {
		ret = parse(sh, argv[2], 1, 10000, &ms);
	}
	if (ret != 0) {
		return ret;
	}
	atomic_set(&kick_unm, (atomic_val_t)(mnm * 1000));
	atomic_set(&kick_end, (atomic_val_t)(uint32_t)(k_uptime_get() + ms));
	return 0;
}

static int cmd_obs(const struct shell *sh, size_t argc, char **argv)
{
	long hz;

	if (argc < 2) {
		shell_print(sh, "speed observer %d Hz", (int)atomic_get(&obs_hz));
		return 0;
	}
	int ret = parse(sh, argv[1], 0, 200, &hz);

	if (ret == 0) {
		ret = motor_set_observer(motor, mv_from((int32_t)hz, 1));
	}
	if (ret == 0) {
		atomic_set(&obs_hz, (atomic_val_t)hz);
	}
	return ret;
}

static int cmd_damp(const struct shell *sh, size_t argc, char **argv)
{
	long pct;

	if (argc < 2) {
		shell_print(sh, "knob damping %d %%", (int)demo_knob_damp_pct);
		return 0;
	}
	int ret = parse(sh, argv[1], 0, 300, &pct);

	if (ret == 0) {
		demo_knob_damp_pct = (int32_t)pct;
	}
	return ret;
}

static int cmd_pot(const struct shell *sh, size_t argc, char **argv)
{
	long v;
	int ret;

	if (argc < 2) {
		shell_print(sh, "pot %d permille%s", (int)((pot_read() + 500) / 1000),
			    atomic_get(&pot_override) >= 0 ? " (set from the shell)" : "");
		return 0;
	}
	if (strcmp(argv[1], "off") == 0) {
		atomic_set(&pot_override, -1);
		return 0;
	}
	ret = parse(sh, argv[1], 0, 1000, &v);
	if (ret == 0) {
		atomic_set(&pot_override, v);
	}
	return ret;
}

static int cmd_show(const struct shell *sh, size_t argc, char **argv)
{
	static const char *const kinds[] = {"none", "speed (rad/s)", "position (rad)",
					    "torque (mNm)"};
	struct demo_cmd c = last_cmd;
	/* mrad/s, mrad or uNm: in thousandths of rad/s, rad or mNm alike. */
	int32_t v = c.value;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "app %d: %s, pot %d permille", d.app + 1, demo_name(d.app),
		    (int)((pot + 500) / 1000));
	shell_print(sh, "last command %s %s%d.%03d", kinds[c.kind], (v < 0) ? "-" : "",
		    (int)(abs32(v) / 1000), (int)(abs32(v) % 1000));
	if (d.app == DEMO_FREE) {
		/* urad/s per rpm: 104720. */
		shell_print(sh, "speed %d rpm, %s %d rpm, residual friction %d uNm, J dw/dt %d uNm",
			    (int)(d.w / 104720), d.hold ? "holding" : "free, last held",
			    (int)(d.w_set / 104720), (int)(d.t_hat / 1000), (int)d.t_un);
	} else if (d.app == DEMO_KNOB) {
		struct motor_status st;

		(void)motor_get_status(motor, &st);

		/* mrad to 0.1 deg: x 0.5729578. */
		int32_t off = (int32_t)((int64_t)d.cfg.cw * (mv_to(st.position, 1000) - d.base) *
						5729578 / 10000000 -
					(int64_t)d.detent * (DEMO_DETENT_MDEG / 100));

		shell_print(sh, "detent %d, %s%d.%d deg off it", d.detent, (off < 0) ? "-" : "",
			    (int)(abs32(off) / 10U), (int)(abs32(off) % 10U));
	}
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	struct motor_status ts;

	(void)motor_get_status(motor, &ts);
	if (ts.temp) {
		/* 0.1 deg C, percent. */
		int32_t tw = mv_to(ts.winding_temp, 10);

		shell_print(sh, "winding %s%d.%d C, current limit %d %%", (tw < 0) ? "-" : "",
			    (int)(abs32(tw) / 10U), (int)(abs32(tw) % 10U),
			    (int)mv_to(ts.derate, 100));
	}
#endif
	return 0;
}

/* \p v with \p places decimals (v in units of 10^-places), into \p b (16 bytes). */
static const char *dec(char *b, int32_t v, int places)
{
	static const int32_t p10[] = {1, 10, 100, 1000};
	int64_t a = (v < 0) ? -(int64_t)v : v;

	snprintk(b, 16, "%s%u.%0*u", (v < 0) ? "-" : "", (unsigned int)(a / p10[places]), places,
		 (unsigned int)(a % p10[places]));
	return b;
}

/*
 * demo log <s>: print the knock records for s seconds, CSV
 * "k,t_ms,app,iq_min,iq,iq_max (mA),w_min,w,w_max (rad/s),torque cmd (mNm),
 * position (rad),double tap". A double tap while recording is only marked,
 * it does not switch.
 */
static int cmd_log(const struct shell *sh, size_t argc, char **argv)
{
	long secs;
	int ret = parse(sh, argv[1], 1, 600, &secs);

	ARG_UNUSED(argc);
	if (ret != 0) {
		return ret;
	}

	atomic_val_t tail = atomic_get(&log_head);
	int64_t end = k_uptime_get() + secs * 1000;
	unsigned int lost = 0U;

	atomic_set(&log_on, 1);
	while (k_uptime_get() < end) {
		atomic_val_t h = atomic_get(&log_head);

		if (h - tail > LOG_N) {
			lost += (unsigned int)(h - tail - LOG_N);
			tail = h - LOG_N;
		}
		for (; tail < h; tail++) {
			const struct log_rec *r = &log_ring[tail % LOG_N];

			char f[8][16];

			shell_print(sh, "k,%u,%u,%s,%s,%s,%s,%s,%s,%s,%s,%u", r->t, r->app + 1U,
				    dec(f[0], r->iq_min, 1), dec(f[1], r->iq, 1),
				    dec(f[2], r->iq_max, 1), dec(f[3], r->w_min, 2),
				    dec(f[4], r->w, 2), dec(f[5], r->w_max, 2), dec(f[6], r->tq, 3),
				    dec(f[7], r->pos, 3), r->tap);
		}
		k_msleep(20);
	}
	atomic_set(&log_on, 0);
	shell_print(sh, "log end, %u records lost", lost);
	return 0;
}

/*
 * demo touch log <s>: print the touch records for s seconds, one line per
 * 20 ms: "u,t_ms,app,state,flags,vbus_mV,ratio,reference (1e-4),speed
 * (0.01 rad/s),iq (0.1 mA),raw", raw = the ADC count of each 1 ms step as
 * three hex digits. Flags: 1 touched, 2 double tap, 4 evaluated. A double
 * tap while recording is only marked, it does not switch. A command given
 * within TLOG_HOLD_MS of the previous one's end continues its recording
 * without a gap (scripts/touch_log.py records in such pieces).
 */
static int touch_log(const struct shell *sh, long secs)
{
	static const char hex[] = "0123456789abcdef";
	static atomic_val_t tail;
	int64_t end = k_uptime_get() + secs * 1000;
	unsigned int lost = 0U;
	char raw[3 * TLOG_MS + 1];

	atomic_set(&tlog_until, (atomic_val_t)(uint32_t)(end + TLOG_HOLD_MS));
	if (atomic_set(&tlog_on, 1) == 0) {
		tail = atomic_get(&tlog_head);
	}
	while (k_uptime_get() < end) {
		atomic_val_t h = atomic_get(&tlog_head);

		if (h - tail > TLOG_N) {
			lost += (unsigned int)(h - tail - TLOG_N);
			tail = h - TLOG_N;
		}
		for (; tail < h; tail++) {
			const struct tlog_rec *r = &tlog_ring[tail % TLOG_N];

			for (int i = 0; i < TLOG_MS; i++) {
				raw[3 * i] = hex[(r->raw[i] >> 8) & 0xf];
				raw[3 * i + 1] = hex[(r->raw[i] >> 4) & 0xf];
				raw[3 * i + 2] = hex[r->raw[i] & 0xf];
			}
			raw[3 * TLOG_MS] = '\0';
			shell_print(sh, "u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%s", r->t, r->app + 1U,
				    r->state, r->flags, r->vbus, r->r, r->base, r->w, r->iq, raw);
		}
		k_msleep(10);
	}
	shell_print(sh, "touch log end, %u records lost", lost);
	return 0;
}

static int cmd_touch(const struct shell *sh, size_t argc, char **argv)
{
	long v;
	int ret;

	if (argc == 3 && strcmp(argv[1], "log") == 0) {
		ret = parse(sh, argv[2], 1, 600, &v);
		return (ret == 0) ? touch_log(sh, v) : ret;
	}
	if (argc == 2 && strcmp(argv[1], "cost") == 0) {
		touch_cost_cyc = (struct cyc_stat){.min = UINT32_MAX};
		atomic_set(&touch_cost_left, TOUCH_COST_STEPS);
		for (int k = 0; k < 100 && atomic_get(&touch_cost_left) > 0; k++) {
			k_msleep(20);
		}
		if (atomic_get(&touch_cost_left) > 0) {
			atomic_set(&touch_cost_left, 0);
			shell_error(sh, "the loop did not run");
			return -EIO;
		}
		unsigned int min_ns = (unsigned int)k_cyc_to_ns_floor64(touch_cost_cyc.min);

		shell_print(sh, "detector step over %d steps: min %u ns, max %u (%s)",
			    TOUCH_COST_STEPS, min_ns,
			    (unsigned int)k_cyc_to_ns_floor64(touch_cost_cyc.max),
			    (min_ns < TOUCH_COST_CLEAN_NS) ? "min = uninterrupted"
							   : "every step held a PWM interrupt: "
							     "measure in app 1 or 2");
		return 0;
	}
	if (argc == 2 && !HAS_TOUCH_ADC) {
		ret = parse(sh, argv[1], 0, 1000, &v);
		if (ret == 0) {
			atomic_set(&touch_drop, v);
		}
		return ret;
	}
	if (argc != 1) {
		shell_error(sh, "usage: demo touch [log <s> | cost%s]",
			    HAS_TOUCH_ADC ? "" : " | <permille>");
		return -EINVAL;
	}
	shell_print(sh, "touch %s: ratio %d, reference %d (1e-4), %s, %d double taps",
		    HAS_TOUCH_ADC ? "front end" : "simulated", (int)ratio_e4(tc.r),
		    (int)ratio_e4(tc.base), tc.touched ? "touched" : "released",
		    (int)atomic_get(&touch_events));
	/* Wall time since the last call; the PWM interrupt runs in between: min = uninterrupted. */
	static const char *const what[] = {"read", "detector"};
	struct cyc_stat *const cs[] = {&touch_read_cyc, &touch_step_cyc};

	for (size_t k = 0; k < ARRAY_SIZE(cs); k++) {
		shell_print(sh, "%-8s %u ns, min %u, max %u", what[k],
			    (unsigned int)k_cyc_to_ns_floor64(cs[k]->last),
			    (unsigned int)k_cyc_to_ns_floor64(cs[k]->min),
			    (unsigned int)k_cyc_to_ns_floor64(cs[k]->max));
	}
	atomic_set(&touch_cyc_reset, 1);
	shell_print(sh, "loop step %u us", (unsigned int)((tc.dt + 500U) / 1000U));
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	demo_cmds, SHELL_CMD_ARG(next, NULL, "Next application (as the button)", cmd_next, 1, 0),
	SHELL_CMD_ARG(app, NULL,
		      "<1..5> Select: 1 speed, 2 position, 3 multiturn, 4 knob, 5 zero friction",
		      cmd_app, 2, 0),
	SHELL_CMD_ARG(show, NULL, "State of the running application", cmd_show, 1, 0),
	SHELL_CMD_ARG(log, NULL, "<s> Record i_q and speed every 10 ms (knock data)", cmd_log, 2,
		      0),
	SHELL_CMD_ARG(kick, NULL, "<mNm> <ms> Add a torque (a hand) in the torque modes", cmd_kick,
		      3, 0),
	SHELL_CMD_ARG(obs, NULL, "[<hz>] Speed observer for the knob damping, 0: off", cmd_obs, 1,
		      1),
	SHELL_CMD_ARG(damp, NULL, "[<0..300>] Knob damping, percent of the default", cmd_damp, 1,
		      1),
	SHELL_CMD_ARG(pot, NULL, "[<0..1000> | off] Show the pot, or set it (permille)", cmd_pot, 1,
		      1),
	SHELL_CMD_ARG(touch, NULL,
		      "[log <s> | cost | <0..1000>] Housing touch: state, record it every 1 ms, "
		      "detector cost, or (no front end) lower the simulated ratio by permille",
		      cmd_touch, 1, 2),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(demo, &demo_cmds, "Motor demos", NULL);

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
/* \p part_ns in percent of \p whole_ns, rounded. */
static unsigned int pct(unsigned int part_ns, uint32_t whole_ns)
{
	return (unsigned int)(((uint64_t)part_ns * 100U + whole_ns / 2U) / whole_ns);
}

/* ps timing: ADC interrupt timing since the previous call (as in motor_basic). */
static int cmd_ps_timing(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	const struct device *ps = DEVICE_DT_GET(PS_NODE);
	const struct power_stage_info *info = power_stage_get_info(ps);
	struct power_stage_stm32_timing t;
	int ret = power_stage_stm32_timing(ps, &t, true);

	if (ret != 0) {
		shell_error(sh, "no timing (%d)", ret);
		return ret;
	}
	shell_print(sh,
		    "%u interrupts since the last call, times in ns after the counter peak:", t.n);
	shell_print(sh, "  entry   %u..%u", t.entry_min_ns, t.entry_max_ns);
	shell_print(sh, "  run     mean %u, max %u (%u %% of the period)", t.run_mean_ns,
		    t.run_max_ns, pct(t.run_max_ns, info->ts_ns));
	shell_print(sh, "  end     max %u (%u %% of the period)", t.end_max_ns,
		    pct(t.end_max_ns, info->ts_ns));
	if (info->control_div > 1U) {
		/* Inline split: the controller step may end after the next peak. */
		shell_print(sh, "  late    %u (ended after the next peak; up to 1 per %u)", t.late,
			    info->control_div);
	} else {
		shell_print(sh, "  late    %u (ended after the next peak; must be 0)", t.late);
	}
	shell_print(sh, "  late2   %u (two in a row: a duty missed its peak; must be 0)", t.late2);
	shell_print(sh, "  lost    %u (ended after the second peak; must be 0)", t.lost);
	if ((info->control_div <= 1U && t.late != 0U) || t.late2 != 0U || t.lost != 0U) {
		shell_warn(sh, "ADC interrupt overran: late %u, late2 %u, lost %u", t.late, t.late2,
			   t.lost);
	}
	if (info->control_div > 1U && t.def_n > 0U) {
		uint32_t tc = info->control_div * info->ts_ns;

		shell_print(sh, "deferred (controller, every %u periods): %u runs",
			    info->control_div, t.def_n);
		shell_print(sh, "  run     mean %u, max %u (%u %% of its %u periods)",
			    t.def_mean_ns, t.def_max_ns, pct(t.def_max_ns, tc), info->control_div);
		shell_print(sh, "  end     max %u after its pend (%u %%)", t.def_end_max_ns,
			    pct(t.def_end_max_ns, tc));
		shell_print(sh, "  over    %u (pended while still pending or running; must be 0)",
			    t.def_over);
		if (t.def_over != 0U) {
			shell_warn(sh, "controller overran its window %u times", t.def_over);
		}
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(ps_cmds,
			       SHELL_CMD(timing, NULL, "ADC interrupt timing since the last call",
					 cmd_ps_timing),
			       SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(ps, &ps_cmds, "Power stage", NULL);
#endif
