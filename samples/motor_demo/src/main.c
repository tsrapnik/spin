/*
 * SPDX-License-Identifier: MIT
 *
 * Motor demos (see README.rst): the user button cycles through five
 * applications, the potentiometer drives each of them. The logic is in
 * demos.c; this file reads the pot and the button, blinks the application
 * number on the LED and passes the commands to the motor device.
 */

#include <errno.h>
#include <math.h>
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
#define TOUCH_VREF_V ((float)DT_PROP(PS_NODE, adc_vref_millivolts) * 1e-3f)
#else
#define TOUCH_VREF_V 3.3f
#endif
/* Released divider ratio of the simulated housing (bench: 0.90). */
#define TOUCH_SIM_R 0.9f
#define ADC_COUNTS  4096.0f

#define PERIOD_MS    ((int)(DEMO_PERIOD_S * 1000.0f + 0.5f))
/* Pot low-pass time constant, s. */
#define POT_TAU_S    0.02f
/* Button: stable for this many periods counts; presses closer than this are ignored. */
#define BTN_STABLE   10
#define BTN_GAP_MS   250
/* LED: the application number in blinks, repeated every LED_CYCLE_MS. */
#define LED_ON_MS    150
#define LED_PITCH_MS 400
#define LED_CYCLE_MS 2500
/* RUN seen this many periods before the position is valid (origin set). */
#define RUN_SETTLE   2
/*
 * Per-turn detent feedforward: placed once after power-up (kept across
 * restarts), sweeping ALIGN_DEG each way at ALIGN_RPM (about 4 s, sim and
 * bench: docs/LOG.md P4.4).
 */
#define ALIGN_DEG    90.0f
#define ALIGN_RPM    10.0f

/*
 * Switching: hold at 0 until the mean speed (position change over
 * STILL_WIN_MS) stays below STILL_RPM for STILL_WINS windows in a row (at
 * most HOLD_MS), then stop. Below CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM, which
 * the motor checks over the last 50..100 ms, the sound may start at once.
 * Not the speed estimate itself: at standstill under HFI it oscillates by
 * tens of rpm on the bench (docs/LOG.md, demo switch hangs on the bench).
 */
#define STILL_RPM     (0.8f * CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM)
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
 * Zero-friction feedforward: friction torque over speed, mNm -> Nm.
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
static const float fric_rpm[] = {10.0f, 1000.0f};
static const float fric_nm[] = {2.0e-3f, 4.1e-3f};
#else
static const float fric_rpm[] = {10.0f,  29.0f,  50.0f,  79.0f,  108.0f, 138.0f, 168.0f, 207.0f,
				 260.0f, 361.0f, 460.0f, 560.0f, 661.0f, 761.0f, 805.0f, 825.0f,
				 840.0f, 850.0f, 860.0f, 875.0f, 889.0f, 904.0f, 945.0f};
static const float fric_nm[] = {5.90e-3f,  6.28e-3f,  6.74e-3f,  7.29e-3f,  8.13e-3f,  8.62e-3f,
				9.26e-3f,  9.67e-3f,  11.00e-3f, 12.34e-3f, 13.48e-3f, 14.42e-3f,
				15.45e-3f, 16.03e-3f, 16.39e-3f, 16.35e-3f, 16.59e-3f, 17.11e-3f,
				18.26e-3f, 17.21e-3f, 16.58e-3f, 16.94e-3f, 17.02e-3f};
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
static float pot;
static struct touch tc;
/* "demo touch <permille>": simulated drop of the divider ratio (no front end). */
static atomic_t touch_drop;
static atomic_t touch_events;
static float touch_iq; /* Smoothed i_q for the detector, A. */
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

static int16_t sat16(float x)
{
	return (int16_t)CLAMP(lrintf(x), INT16_MIN, INT16_MAX);
}

/* One loop period into the record being built; stores it every LOG_MS. */
static __noinline void log_step(uint32_t now, const struct motor_status *st, enum demo_app app,
				bool tap)
{
	static struct {
		int n;
		float iq_s, iq_lo, iq_hi, w_s, w_lo, w_hi, tq_s, pos_s;
		bool tap;
	} a;
	float iq = st->i.q;
	float w = st->position_speed;

	if (atomic_get(&log_on) == 0) {
		a.n = 0;
		return;
	}
	if (a.n == 0) {
		a.iq_lo = a.iq_hi = iq;
		a.w_lo = a.w_hi = w;
		a.iq_s = a.w_s = a.tq_s = a.pos_s = 0.0f;
		a.tap = false;
	}
	a.pos_s += st->position_loop ? st->position : 0.0f;
	a.tap |= tap;
	a.n++;
	a.iq_s += iq;
	a.iq_lo = fminf(a.iq_lo, iq);
	a.iq_hi = fmaxf(a.iq_hi, iq);
	a.w_s += w;
	a.w_lo = fminf(a.w_lo, w);
	a.w_hi = fmaxf(a.w_hi, w);
	a.tq_s += (last_cmd.kind == DEMO_CMD_TORQUE) ? last_cmd.value : 0.0f;
	if (a.n * PERIOD_MS < LOG_MS) {
		return;
	}

	atomic_val_t h = atomic_get(&log_head);
	struct log_rec *r = &log_ring[h % LOG_N];
	float n = (float)a.n;

	r->t = now;
	r->iq_min = sat16(a.iq_lo * 1e4f);
	r->iq = sat16(a.iq_s / n * 1e4f);
	r->iq_max = sat16(a.iq_hi * 1e4f);
	r->w_min = sat16(a.w_lo * 100.0f);
	r->w = sat16(a.w_s / n * 100.0f);
	r->w_max = sat16(a.w_hi * 100.0f);
	r->tq = sat16(a.tq_s / n * 1e6f);
	r->pos = lrintf(a.pos_s / n * 1e3f);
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

static __noinline void tlog_step(uint32_t now, const struct motor_status *st, enum demo_app app,
				 uint16_t raw, bool gate, bool event)
{
	static struct {
		int n;
		float vbus_s, w_s, iq_s;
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
		a.vbus_s = a.w_s = a.iq_s = 0.0f;
		a.flags = 0U;
	}
	a.raw[a.n++] = raw;
	a.vbus_s += st->vbus;
	a.w_s += st->position_speed;
	a.iq_s += st->i.q;
	a.flags |= (tc.touched ? TLOG_TOUCHED : 0U) | (event ? TLOG_EVENT : 0U) |
		   (gate ? TLOG_GATE : 0U);
	if (a.n < TLOG_MS) {
		return;
	}

	atomic_val_t h = atomic_get(&tlog_head);
	struct tlog_rec *r = &tlog_ring[h % TLOG_N];
	float n = (float)a.n;

	r->t = now;
	memcpy(r->raw, a.raw, sizeof(r->raw));
	r->vbus = (uint16_t)CLAMP(lrintf(a.vbus_s / n * 1e3f), 0, UINT16_MAX);
	r->r = (uint16_t)CLAMP(lrintf(tc.r * 1e4f), 0, UINT16_MAX);
	r->base = (uint16_t)CLAMP(lrintf(tc.base * 1e4f), 0, UINT16_MAX);
	r->w = sat16(a.w_s / n * 100.0f);
	r->iq = sat16(a.iq_s / n * 1e4f);
	r->app = (uint8_t)app;
	r->state = (uint8_t)st->state;
	r->flags = a.flags;
	atomic_set(&tlog_head, h + 1);
	a.n = 0;
}

/* The pump output as a fraction of the ADC range. */
static float touch_read(float vbus)
{
#if HAS_TOUCH_ADC
	float r;

	ARG_UNUSED(vbus);
	if (power_stage_stm32_read_aux(DEVICE_DT_GET(PS_NODE), 1, &r) == 0) {
		return r;
	}
	return NAN;
#else
	float r = TOUCH_SIM_R * (1.0f - (float)atomic_get(&touch_drop) * 1e-3f);

	return touch_vout(&tc, r, vbus) / TOUCH_VREF_V;
#endif
}

static float pot_read(void)
{
	atomic_val_t ov = atomic_get(&pot_override);

	if (ov >= 0) {
		return (float)ov * 1e-3f;
	}
#if HAS_POT_ADC
	float r;

	if (power_stage_stm32_read_aux(DEVICE_DT_GET(PS_NODE), 0, &r) == 0) {
		return IS_ENABLED(CONFIG_DEMO_POT_INVERT) ? 1.0f - r : r;
	}
#endif
	return 0.5f;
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
		ret = motor_set_speed(motor, c->value);
	} else if (c->kind == DEMO_CMD_POSITION) {
		ret = motor_set_position(motor, c->value, c->speed);
	} else if (c->kind == DEMO_CMD_TORQUE) {
		ret = motor_set_torque(motor, c->value);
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
		float p_win = st.position;

		(void)motor_set_speed(motor, 0.0f);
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
			 * Mean speed over the window, rad/s mechanical (no position
			 * loop: the estimate).
			 */
			float w = st.position_loop
					  ? fabsf(st.position - p_win) / ((float)span * 1e-3f)
					  : fabsf(st.speed);

			still = (w < STILL_RPM * (6.28318530718f / 60.0f)) ? still + 1 : 0;
			p_win = st.position;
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

	while ((ret = sound_play(motor, app_sound[app], CONFIG_DEMO_SOUND_MA * 1e-3f)) == -EAGAIN &&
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
	int ret = motor_start(motor, 0.0f);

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
static int touch_run(struct touch *t, float drop, int ms)
{
	int hits = 0;

	for (int k = 0; k < ms; k++) {
		float v = touch_vout(t, TOUCH_SIM_R * (1.0f - drop), 24.0f);

		hits += touch_step(t, v, 24.0f, 0.0f, true, 0.001f) ? 1 : 0;
	}
	return hits;
}

static void touch_self_check(void)
{
	struct touch t = tc;
	int dbl = touch_run(&t, 0.0f, 1000);

	dbl += touch_run(&t, 0.1f, 100) + touch_run(&t, 0.0f, 150);
	dbl += touch_run(&t, 0.1f, 100) + touch_run(&t, 0.0f, 1000);

	int one = touch_run(&t, 0.1f, 100) + touch_run(&t, 0.0f, 1000);
	int grab = touch_run(&t, 0.2f, 3000) + touch_run(&t, 0.0f, 1000);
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
		.cw = IS_ENABLED(CONFIG_DEMO_CW_NEGATIVE) ? -1.0f : 1.0f,
		.pot_range = (float)CONFIG_DEMO_POT_RANGE_DEG * (6.28318530718f / 360.0f),
		.inertia = FIT1036_J,
		.fric_rpm = fric_rpm,
		.fric_nm = fric_nm,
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
	touch_init(&tc, (float)DT_PROP(PS_NODE, pwm_frequency_hz), TOUCH_RL_OHM, TOUCH_CM_F,
		   TOUCH_VD_V);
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
		float dt = (float)(ticks - t_prev) / (float)CONFIG_SYS_CLOCK_TICKS_PER_SEC;
		struct motor_status st;
		atomic_val_t want = atomic_set(&req_app, -1);
		bool next = atomic_set(&req_next, 0) != 0;

		t_prev = ticks;
		pot += fminf(dt / POT_TAU_S, 1.0f) * (pot_read() - pot);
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
		float tr = touch_read(st.vbus);
		uint32_t c1 = k_cycle_get_32();

		/* |i_q| over about 10 ms: above TOUCH_I_MAX_A a hand forces the rotor. */
		touch_iq += fminf(dt / 0.01f, 1.0f) * (st.i.q - touch_iq);

		if (atomic_get(&touch_cost_left) > 0) {
			struct touch cp = tc;
			unsigned int key = irq_lock();
			uint32_t b0 = k_cycle_get_32();

			(void)touch_step(&cp, tr * TOUCH_VREF_V, st.vbus, touch_iq, true, dt);
			uint32_t b = k_cycle_get_32() - b0;

			irq_unlock(key);
			cyc_note(&touch_cost_cyc, b);
			atomic_dec(&touch_cost_left);
		}

		bool tap = touch_step(&tc, tr * TOUCH_VREF_V, st.vbus, touch_iq, gate, dt);

		if (atomic_cas(&touch_cyc_reset, 1, 0)) {
			touch_read_cyc = (struct cyc_stat){.min = UINT32_MAX};
			touch_step_cyc = (struct cyc_stat){.min = UINT32_MAX};
		}
		cyc_note(&touch_read_cyc, c1 - c0);
		cyc_note(&touch_step_cyc, k_cycle_get_32() - c1);
		log_step((uint32_t)now, &st, app, tap);
		tlog_step((uint32_t)now, &st, app,
			  (uint16_t)CLAMP(lrintf(tr * ADC_COUNTS), 0, (long)ADC_COUNTS - 1), gate,
			  tap);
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
			float corr = 0.0f;
			int k = motor_align_detent(motor, ALIGN_DEG * (6.28318530718f / 360.0f),
						   ALIGN_RPM * (6.28318530718f / 60.0f), &corr);

			/* Only once: without the property, or on failure, the demos run without. */
			aligned = true;
			if (k >= 0) {
				printk("per-turn detent placed (k %d, correlation %d %%)\n", k,
				       (int)(100.0f * corr));
			} else if (k != -ENODATA) {
				printk("per-turn detent not placed (%d)\n", k);
			}
			t_prev = k_uptime_ticks();
			continue;
		}

		const struct demo_in in = {
			.pot = pot,
			.pos = st.position,
			.speed = st.speed,
			.speed_fast = st.position_speed,
			.speed_obs = (atomic_get(&obs_hz) > 0) ? st.observer_speed : NAN,
			.dt = dt,
		};
		struct demo_cmd c =
			entered ? demo_step(&d, &in) : demo_enter(&d, app, pot, st.position);

		entered = true;
		if (c.kind == DEMO_CMD_TORQUE &&
		    (int32_t)((uint32_t)k_uptime_get() - (uint32_t)atomic_get(&kick_end)) < 0) {
			struct demo_cmd ck = c;

			ck.value += (float)atomic_get(&kick_unm) * 1e-6f;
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
		ret = motor_set_observer(motor, (float)hz);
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
		shell_print(sh, "knob damping %d %%", (int)(demo_knob_damp * 100.0f + 0.5f));
		return 0;
	}
	int ret = parse(sh, argv[1], 0, 300, &pct);

	if (ret == 0) {
		demo_knob_damp = (float)pct * 0.01f;
	}
	return ret;
}

static int cmd_pot(const struct shell *sh, size_t argc, char **argv)
{
	long v;
	int ret;

	if (argc < 2) {
		shell_print(sh, "pot %d permille%s", (int)(pot_read() * 1000.0f + 0.5f),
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
	float v = c.value * ((c.kind == DEMO_CMD_TORQUE) ? 1e3f : 1.0f);

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "app %d: %s, pot %d permille", d.app + 1, demo_name(d.app),
		    (int)(pot * 1000.0f + 0.5f));
	shell_print(sh, "last command %s %d.%03d", kinds[c.kind], (int)v,
		    (int)(fabsf(v - (float)(int)v) * 1000.0f));
	if (d.app == DEMO_FREE) {
		shell_print(sh, "speed %d rpm, %s %d rpm, residual friction %d uNm, J dw/dt %d uNm",
			    (int)(d.w * 9.549f), d.hold ? "holding" : "free, last held",
			    (int)(d.w_set * 9.549f), (int)(d.t_hat * 1e6f), (int)(d.t_un * 1e6f));
	} else if (d.app == DEMO_KNOB) {
		struct motor_status st;

		(void)motor_get_status(motor, &st);

		float off = d.cfg.cw * (st.position - d.base) * (360.0f / 6.28318531f) -
			    (float)d.detent * DEMO_DETENT_DEG;

		shell_print(sh, "detent %d, %d.%d deg off it", d.detent, (int)off,
			    (int)(fabsf(off - (float)(int)off) * 10.0f));
	}
	return 0;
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

			shell_print(sh, "k,%u,%u,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.3f,%.3f,%u", r->t,
				    r->app + 1U, (double)r->iq_min * 0.1, (double)r->iq * 0.1,
				    (double)r->iq_max * 0.1, (double)r->w_min * 0.01,
				    (double)r->w * 0.01, (double)r->w_max * 0.01,
				    (double)r->tq * 1e-3, (double)r->pos * 1e-3, r->tap);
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
		    HAS_TOUCH_ADC ? "front end" : "simulated", (int)lrintf(tc.r * 1e4f),
		    (int)lrintf(tc.base * 1e4f), tc.touched ? "touched" : "released",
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
	shell_print(sh, "loop step %u us", (unsigned int)lrintf(tc.dt * 1e6f));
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
static unsigned int ns(float s)
{
	return (unsigned int)(s * 1e9f + 0.5f);
}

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
	shell_print(sh, "  entry   %u..%u", ns(t.entry_min), ns(t.entry_max));
	shell_print(sh, "  run     mean %u, max %u (%u %% of the period)", ns(t.run_mean),
		    ns(t.run_max), pct(ns(t.run_max), info->ts_ns));
	shell_print(sh, "  end     max %u (%u %% of the period)", ns(t.end_max),
		    pct(ns(t.end_max), info->ts_ns));
	shell_print(sh, "  late    %u (ended after the next peak; must be 0)", t.late);
	if (t.late != 0U) {
		shell_warn(sh, "ADC interrupt overran the period %u times", t.late);
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(ps_cmds,
			       SHELL_CMD(timing, NULL, "ADC interrupt timing since the last call",
					 cmd_ps_timing),
			       SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(ps, &ps_cmds, "Power stage", NULL);
#endif
