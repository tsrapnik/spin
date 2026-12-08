/*
 * SPDX-License-Identifier: MIT
 *
 * Double-tap detector of samples/motor_demo (src/touch.c) on synthetic
 * traces: the divider ratio as a function of time, through the front-end
 * model, in 1 ms steps.
 */

#include <float.h>
#include <math.h>
#include <string.h>
#include <zephyr/ztest.h>

#include "touch.h"

#define F_PWM 36000.0f
/* Bench (docs/LOG.md, v4): released ratio, light and firm touch. */
#define R_REL 0.91f
#define LIGHT 0.084f
#define FIRM  0.19f

struct sim {
	struct touch t;
	float dt;    /* Step, s. */
	float i;     /* Motor current, A. */
	double time; /* s */
	float vbus;
	float hum;   /* Amplitude of a 50 Hz ripple on the ratio, fraction. */
	float level; /* Released ratio. */
	int k;       /* Steps so far. */
	int events;
	int last; /* Step of the last event. */
};

static void sim_init(struct sim *s, float vbus)
{
	memset(s, 0, sizeof(*s));
	touch_init(&s->t, F_PWM, TOUCH_RL_OHM, TOUCH_CM_F, TOUCH_VD_V);
	s->vbus = vbus;
	s->level = R_REL;
	s->dt = 0.001f;
	s->last = -1;
}

/* ms milliseconds with the ratio lowered by the fraction drop; s->k counts ms. */
static void run_gate(struct sim *s, float drop, int ms, bool gate)
{
	int end = s->k + ms;

	while (s->k < end) {
		float r = s->level * (1.0f - drop) *
			  (1.0f + s->hum * sinf(6.2831853f * 50.0f * (float)s->time));

		if (touch_step(&s->t, touch_vout(&s->t, r, s->vbus), s->vbus, s->i, gate, s->dt)) {
			s->events++;
			s->last = s->k;
		}
		s->time += (double)s->dt;
		s->k = (int)(s->time * 1000.0 + 1e-3);
	}
}

static void run(struct sim *s, float drop, int ms)
{
	run_gate(s, drop, ms, true);
}

/* n taps of tap_ms, gap_ms apart, then 1 s released. */
static void taps(struct sim *s, int n, float drop, int tap_ms, int gap_ms)
{
	for (int i = 0; i < n; i++) {
		run(s, drop, tap_ms);
		run(s, 0.0f, (i + 1 < n) ? gap_ms : 1000);
	}
}

ZTEST(touch, test_front_end)
{
	struct touch t;

	touch_init(&t, F_PWM, TOUCH_RL_OHM, TOUCH_CM_F, TOUCH_VD_V);
	/* k = 47 k x 36 kHz x 47 pF. */
	zassert_within((double)t.k, 0.079524, 1e-5);
	/* Bench: 1.56 V at 24 V is a swing of 21.7 V. */
	zassert_within((double)touch_ratio(&t, 1.56f, 24.0f), 0.9028, 2e-3);
	for (float r = 0.3f; r < 1.0f; r += 0.1f) {
		for (float v = 12.0f; v <= 30.0f; v += 6.0f) {
			zassert_within((double)touch_ratio(&t, touch_vout(&t, r, v), v), (double)r,
				       1e-5);
		}
	}
	/* No bus voltage: not evaluated. */
	zassert_true(isnan(touch_ratio(&t, 1.0f, 0.0f)));
	zassert_true(isnan(touch_ratio(&t, 1.0f, NAN)));
	zassert_true(isnan(touch_ratio(&t, 1.0f, INFINITY)));
}

ZTEST(touch, test_double_tap)
{
	static const float drops[] = {LIGHT, FIRM};
	static const int lens[] = {40, 80, 120, 170};
	static const int gaps[] = {60, 150, 210};

	for (size_t d = 0; d < ARRAY_SIZE(drops); d++) {
		for (size_t l = 0; l < ARRAY_SIZE(lens); l++) {
			for (size_t g = 0; g < ARRAY_SIZE(gaps); g++) {
				struct sim s;

				sim_init(&s, 24.0f);
				run(&s, 0.0f, 1000);

				int start = s.k;

				taps(&s, 2, drops[d], lens[l], gaps[g]);
				zassert_equal(s.events, 1, "drop %d %% tap %d ms gap %d ms: %d",
					      (int)(drops[d] * 100.0f), lens[l], gaps[g], s.events);

				/* Reported at most 150 ms after the second release. */
				int release = start + 2 * lens[l] + gaps[g];

				zassert_true(s.last >= release && s.last <= release + 150,
					     "event %d ms after the release", s.last - release);
			}
		}
	}
}

ZTEST(touch, test_not_a_double_tap)
{
	struct sim s;

	/* One tap; a long grab; two taps too far apart; two long touches. */
	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	taps(&s, 1, FIRM, 100, 0);
	zassert_equal(s.events, 0);
	taps(&s, 1, FIRM, 3000, 0);
	zassert_equal(s.events, 0);
	taps(&s, 2, FIRM, 100, 900);
	zassert_equal(s.events, 0);
	taps(&s, 2, FIRM, 100, 350);
	zassert_equal(s.events, 0);
	taps(&s, 2, FIRM, 800, 150);
	zassert_equal(s.events, 0);
	taps(&s, 2, FIRM, 300, 150);
	zassert_equal(s.events, 0);
	/* A long touch, then one tap. */
	run(&s, FIRM, 800);
	run(&s, 0.0f, 150);
	taps(&s, 1, FIRM, 100, 0);
	zassert_equal(s.events, 0);
	/* Too small: a hand hovering (bench: -1.8 %), also in two short moves. */
	taps(&s, 2, 0.02f, 100, 150);
	run(&s, 0.02f, 5000);
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 0);
	/* Too short. */
	taps(&s, 2, LIGHT, 5, 150);
	zassert_equal(s.events, 0);
	/* And it still works afterwards. */
	taps(&s, 2, LIGHT, 100, 150);
	zassert_equal(s.events, 1);
}

ZTEST(touch, test_hand_on_the_rotor)
{
	struct sim s;

	/*
	 * Turning the rotor by hand, gripping again and again (bench: touches
	 * of 75-420 ms, 150-700 ms apart): never two taps after a quiet time.
	 */
	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	run(&s, FIRM, 270);
	run(&s, 0.0f, 320);
	for (int i = 0; i < 12; i++) {
		run(&s, FIRM, 100 + 30 * (i % 4));
		run(&s, 0.0f, 150 + 60 * (i % 3));
	}
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 0);
	/* Flicks 0.5-0.8 s apart. */
	for (int i = 0; i < 6; i++) {
		run(&s, FIRM, 90);
		run(&s, 0.0f, 500 + 100 * (i % 4));
	}
	zassert_equal(s.events, 0);
	run(&s, 0.0f, 1000);
	taps(&s, 2, LIGHT, 80, 120);
	zassert_equal(s.events, 1);
}

/* A bench recording (scripts/touch_log.py) through the detector. */
struct trace_rec {
	uint16_t dt_ms; /* Since the previous record. */
	uint16_t vbus_mv;
	int16_t iq;      /* 0.1 mA, mean of the record. */
	uint8_t gate;    /* Evaluated in the firmware (the bridge on). */
	const char *raw; /* ADC counts, three hex digits each. */
};

#include "trace_taps1.h"
#include "trace_play.h"
#include "trace_valid.h"
#include "trace_valid3.h"

static int hexval(char c)
{
	return (c <= '9') ? c - '0' : c - 'a' + 10;
}

/* Events of the trace; their times (s from the start) into t_ev[]. */
static int replay(const struct trace_rec *rec, size_t n, float *t_ev, int max)
{
	struct touch t;
	int events = 0;
	float time = 0.0f;

	touch_init(&t, F_PWM, TOUCH_RL_OHM, TOUCH_CM_F, TOUCH_VD_V);
	for (size_t i = 0; i < n; i++) {
		size_t len = strlen(rec[i].raw) / 3;
		/* A long gap is an application switch: the loop did not run. */
		bool gap = rec[i].dt_ms > 100U;
		float dt = (gap ? 25.0f : (float)rec[i].dt_ms) * 1e-3f / (float)len;

		time += (float)rec[i].dt_ms * 1e-3f - dt * (float)len;
		if (gap) {
			touch_pause(&t);
		}
		for (size_t k = 0; k < len; k++) {
			const char *h = &rec[i].raw[3 * k];
			int raw = (hexval(h[0]) << 8) | (hexval(h[1]) << 4) | hexval(h[2]);
			float v = (float)raw / 4096.0f * 3.3f;

			time += dt;
			if (touch_step(&t, v, (float)rec[i].vbus_mv * 1e-3f,
				       (float)rec[i].iq * 1e-4f, rec[i].gate != 0U, dt)) {
				if (events < max) {
					t_ev[events] = time;
				}
				events++;
			}
		}
	}
	return events;
}

ZTEST(touch, test_recorded_taps1)
{
	/*
	 * Bench 2026-12-08 (docs/LOG.md, v4), zero-friction demo, 24 V, front
	 * end without R_m: two light double taps (10.2 s, 12.0 s), two firm
	 * ones (15.4 s, 17.1 s), a 6 s grab, a hand hovering, then the rotor
	 * turned by hand with 20 touches (38-51 s).
	 */
	static const float expect[] = {10.25f, 12.0f, 15.4f, 17.1f};
	float t_ev[8];
	int n = replay(trace_taps1, ARRAY_SIZE(trace_taps1), t_ev, ARRAY_SIZE(t_ev));

	zassert_equal(n, ARRAY_SIZE(expect), "%d events", n);
	for (int i = 0; i < n; i++) {
		zassert_within((double)t_ev[i], (double)expect[i], 0.15, "event %d at %d ms", i,
			       (int)(t_ev[i] * 1e3f));
	}
}

ZTEST(touch, test_recorded_play)
{
	/*
	 * 163 s of playing with the motor in all five applications, switched
	 * with the button, without a double tap: turning and blocking the
	 * rotor (i_q at the 0.8 A limit for a quarter of the time), grabs.
	 */
	float t_ev[4];
	int n = replay(trace_play, ARRAY_SIZE(trace_play), t_ev, ARRAY_SIZE(t_ev));

	zassert_equal(n, 0, "%d events, first at %d ms", n, (int)(t_ev[0] * 1e3f));
}

ZTEST(touch, test_recorded_valid)
{
	/*
	 * 81 s with 38 double taps the user counts as valid, in all five
	 * applications: all found.
	 */
	float t_ev[64];
	int n = replay(trace_valid, ARRAY_SIZE(trace_valid), t_ev, ARRAY_SIZE(t_ev));

	zassert_equal(n, 38, "%d events", n);
	/* None closer than 0.6 s: every pair counted once. */
	for (int i = 1; i < n; i++) {
		zassert_true(t_ev[i] - t_ev[i - 1] > 0.6f);
	}
}

ZTEST(touch, test_recorded_valid3)
{
	/*
	 * 56 s with 45 valid double taps, some only 0.43 s after the previous
	 * one: 44 found (a single dip at 26.3 s has no visible partner).
	 */
	float t_ev[64];
	int n = replay(trace_valid3, ARRAY_SIZE(trace_valid3), t_ev, ARRAY_SIZE(t_ev));

	zassert_equal(n, 44, "%d events", n);
	for (int i = 1; i < n; i++) {
		zassert_true(t_ev[i] - t_ev[i - 1] > 0.5f);
	}
}

ZTEST(touch, test_more_taps_one_event)
{
	for (int n = 3; n <= 6; n++) {
		struct sim s;

		sim_init(&s, 24.0f);
		run(&s, 0.0f, 1000);
		taps(&s, n, FIRM, 100, 150);
		zassert_equal(s.events, 1, "%d taps: %d events", n, s.events);
		/* The next double tap counts. */
		taps(&s, 2, FIRM, 100, 150);
		zassert_equal(s.events, 2);
	}

	/* Double taps in a row, 0.43 s apart (bench): each one counts. */
	struct sim s;

	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	for (int i = 0; i < 4; i++) {
		run(&s, LIGHT, 70);
		run(&s, 0.0f, 110);
		run(&s, LIGHT, 80);
		run(&s, 0.0f, 430);
	}
	zassert_equal(s.events, 4);
}

ZTEST(touch, test_bus_voltage)
{
	static const float vbus[] = {12.0f, 24.0f, 30.0f};

	for (size_t i = 0; i < ARRAY_SIZE(vbus); i++) {
		struct sim s;

		sim_init(&s, vbus[i]);
		run(&s, 0.0f, 1000);
		zassert_within((double)s.t.base, (double)R_REL, 1e-3);
		taps(&s, 2, LIGHT, 100, 150);
		zassert_equal(s.events, 1, "%d V", (int)vbus[i]);
	}

	/* The bus moving by 20 % (braking) with the ratio unchanged: nothing. */
	struct sim s;

	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	for (int i = 0; i < 20; i++) {
		s.vbus = (i % 2 == 0) ? 28.8f : 24.0f;
		run(&s, 0.0f, 100);
	}
	zassert_equal(s.events, 0);
	zassert_false(s.t.touched);
}

ZTEST(touch, test_hum_and_drift)
{
	struct sim s;

	/* Unearthed board: 3 % of 50 Hz on the ratio, removed by the 20 ms mean. */
	sim_init(&s, 24.0f);
	s.hum = 0.03f;
	run(&s, 0.0f, 5000);
	zassert_equal(s.events, 0);
	zassert_false(s.t.touched);
	taps(&s, 2, LIGHT, 100, 150);
	zassert_equal(s.events, 1);

	/* The released level drifting down by 10 % in 60 s, then up again in 2 s. */
	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	for (int i = 0; i < 60000; i++) {
		s.level = R_REL * (1.0f - 0.1f * (float)i / 60000.0f);
		run(&s, 0.0f, 1);
		zassert_false(s.t.touched);
	}
	for (int i = 0; i < 2000; i++) {
		s.level = R_REL * (0.9f + 0.1f * (float)i / 2000.0f);
		run(&s, 0.0f, 1);
	}
	zassert_equal(s.events, 0);
	run(&s, 0.0f, 2000);
	zassert_within((double)s.t.base, (double)R_REL, 2e-3);
	taps(&s, 2, LIGHT, 100, 150);
	zassert_equal(s.events, 1);
}

ZTEST(touch, test_step_length)
{
	/* The loop on the bench steps every 1.2 ms: the mean still spans 20 ms. */
	static const float dts[] = {0.0005f, 0.001f, 0.00122f, 0.002f, 0.005f};

	for (size_t i = 0; i < ARRAY_SIZE(dts); i++) {
		struct sim s;

		sim_init(&s, 24.0f);
		s.dt = dts[i];
		s.hum = 0.03f;
		run(&s, 0.0f, 3000);
		zassert_false(s.t.touched, "step %d us", (int)(dts[i] * 1e6f));
		/* The hum is averaged out: within 0.5 % of the level. */
		for (int k = 0; k < 100; k++) {
			run(&s, 0.0f, 1);
			zassert_within((double)s.t.r, (double)R_REL, 0.005 * (double)R_REL,
				       "step %d us", (int)(dts[i] * 1e6f));
		}
		taps(&s, 2, LIGHT, 100, 150);
		taps(&s, 1, FIRM, 2000, 0);
		taps(&s, 2, FIRM, 100, 150);
		zassert_equal(s.events, 2, "step %d us: %d", (int)(dts[i] * 1e6f), s.events);
	}
}

ZTEST(touch, test_gate)
{
	struct sim s;

	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);

	/* The bridge stops between the taps: no event. */
	run(&s, FIRM, 100);
	run_gate(&s, 1.0f, 150, false);
	run(&s, FIRM, 100);
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 0);

	/* Off for long (output at 0 V), on again: the pump charging up is not a release. */
	run_gate(&s, 1.0f, 3000, false);
	run(&s, 0.6f, 50);
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 0);
	zassert_false(s.t.touched);
	zassert_within((double)s.t.base, (double)R_REL, 2e-3);

	/* A double tap right after the start (an application switch): counts. */
	run_gate(&s, 1.0f, 500, false);
	run(&s, 0.0f, 200);
	taps(&s, 2, LIGHT, 100, 150);
	zassert_equal(s.events, 1);

	/* Held while the bridge starts, released later: no event. */
	touch_reset(&s.t);
	run_gate(&s, 1.0f, 100, false);
	run(&s, FIRM, 2000);
	run(&s, 0.0f, 3000);
	zassert_equal(s.events, 1);
	zassert_within((double)s.t.base, (double)R_REL, 2e-3);
	taps(&s, 2, LIGHT, 100, 150);
	zassert_equal(s.events, 2);
}

ZTEST(touch, test_level_changes)
{
	struct sim s;

	/*
	 * Bench: the released level moves by a few percent with the motor's
	 * operating point. A step down is not a touch that lasts ...
	 */
	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	s.level = R_REL * 0.9f;
	run(&s, 0.0f, 150);
	zassert_true(s.t.touched);
	run(&s, 0.0f, 850);
	zassert_false(s.t.touched);
	zassert_within((double)s.t.base, (double)s.level, 1e-3);
	zassert_equal(s.events, 0);
	taps(&s, 2, LIGHT, 100, 150);
	zassert_equal(s.events, 1);
	/* ... nor is a step up, or back. */
	s.level = R_REL * 1.1f;
	run(&s, 0.0f, 500);
	s.level = R_REL;
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 1);
	/* Two short bursts upwards: the way back down in between is no tap pair. */
	for (int i = 0; i < 2; i++) {
		s.level = R_REL * 1.1f;
		run(&s, 0.0f, 100);
		s.level = R_REL;
		run(&s, 0.0f, 100);
	}
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 1);

	/* The level 2.5 % lower after the first tap (it pushed the rotor): still a pair. */
	run(&s, LIGHT, 80);
	s.level = R_REL * 0.975f;
	run(&s, 0.0f, 120);
	run(&s, LIGHT, 80);
	run(&s, 0.0f, 1000);
	zassert_equal(s.events, 2);
}

ZTEST(touch, test_current)
{
	struct sim s;

	/* A hand forcing the rotor: 0.8 A, the output 8 % up. Nothing counts. */
	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	s.i = 0.8f;
	s.level = R_REL * 1.08f;
	taps(&s, 2, FIRM, 100, 150);
	zassert_equal(s.events, 0);
	/* Bursts of current with touches in between, as when turning against a hold. */
	for (int i = 0; i < 6; i++) {
		s.i = (i % 2 == 0) ? -0.8f : 0.05f;
		s.level = R_REL * ((i % 2 == 0) ? 1.08f : 1.0f);
		run(&s, 0.0f, 120);
		run(&s, FIRM, 80);
		run(&s, 0.0f, 100);
	}
	zassert_equal(s.events, 0);
	/* Back to a small current: a first tap needs the quiet time again. */
	s.i = 0.05f;
	s.level = R_REL;
	run(&s, 0.0f, 150);
	taps(&s, 2, FIRM, 80, 120);
	zassert_equal(s.events, 0);
	taps(&s, 2, FIRM, 80, 120);
	zassert_equal(s.events, 1);
	/* Just below the limit it is evaluated. */
	s.i = -0.9f * TOUCH_I_MAX_A;
	taps(&s, 2, LIGHT, 80, 120);
	zassert_equal(s.events, 2);
}

ZTEST(touch, test_nonfinite)
{
	static const float bad[] = {NAN, INFINITY, -INFINITY, FLT_MAX, -FLT_MAX, -1.0f};
	struct sim s;

	sim_init(&s, 24.0f);
	run(&s, 0.0f, 1000);
	run(&s, FIRM, 100);
	run(&s, 0.0f, 100);

	/* In the middle of a double tap: bad inputs change nothing. */
	for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
		struct touch before = s.t;
		float v = touch_vout(&s.t, R_REL, 24.0f);

		if (!(bad[i] == FLT_MAX || bad[i] == -FLT_MAX || bad[i] == -1.0f)) {
			zassert_false(touch_step(&s.t, bad[i], 24.0f, 0.0f, true, 0.001f));
			zassert_mem_equal(&before, &s.t, sizeof(before));
		}
		if (bad[i] != FLT_MAX) {
			zassert_false(touch_step(&s.t, v, bad[i], 0.0f, true, 0.001f));
			zassert_mem_equal(&before, &s.t, sizeof(before));
		}
		zassert_false(touch_step(&s.t, v, 24.0f, 0.0f, true, bad[i]));
		zassert_mem_equal(&before, &s.t, sizeof(before));
		if (!isfinite(bad[i])) {
			zassert_false(touch_step(&s.t, v, 24.0f, bad[i], true, 0.001f));
		}
		zassert_mem_equal(&before, &s.t, sizeof(before));
		zassert_false(touch_step(&s.t, bad[i], bad[i], bad[i], true, bad[i]));
		zassert_mem_equal(&before, &s.t, sizeof(before));
	}
	/* Huge readings are finite ratios: the state stays finite. */
	(void)touch_step(&s.t, FLT_MAX, 24.0f, 0.0f, true, 0.001f);
	(void)touch_step(&s.t, -FLT_MAX, 24.0f, 0.0f, true, 0.001f);
	zassert_false(touch_step(&s.t, 1.5f, 24.0f, FLT_MAX, true, 0.001f));
	run(&s, 0.0f, 12000);
	zassert_true(isfinite(s.t.r) && isfinite(s.t.base));

	/* A front end that makes no sense: never reports. */
	for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
		struct touch t;
		bool ev = false;

		touch_init(&t, bad[i], TOUCH_RL_OHM, TOUCH_CM_F, bad[i]);
		for (int k = 0; k < 3000; k++) {
			float v = (k > 1000 && (k / 100) % 2 == 0) ? 1.2f : 1.5f;

			ev |= touch_step(&t, v, 24.0f, 0.0f, true, 0.001f);
		}
		zassert_false(ev);
	}
}

ZTEST_SUITE(touch, NULL, NULL, NULL, NULL, NULL);
