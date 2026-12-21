/*
 * SPDX-License-Identifier: MIT
 *
 * The integer applications of samples/motor_demo against double-precision
 * references of the same formulas (the float demos.c of v4).
 */

#include <math.h>
#include <limits.h>
#include <zephyr/ztest.h>

#include "demos.h"

#define PI_D   3.14159265358979323846
#define RPM_D  (2.0 * PI_D / 60.0)
/* FIT1036 rotor, 1e-9 kg m^2 (pmsm/motors/fit1036.h). */
#define J_NANO 24000

static const int32_t fric_rpm[] = {10, 100, 1000};
static const int32_t fric_unm[] = {2000, 3000, 4100};

static void init(struct demo *d, int32_t cw)
{
	const struct demo_cfg cfg = {
		.cw = cw,
		.pot_range = 4712, /* 270 deg */
		.inertia = J_NANO,
		.fric_rpm = fric_rpm,
		.fric_unm = fric_unm,
		.fric_n = 3U,
	};

	demo_init(d, &cfg);
}

/* Reference detent profile (0..1) at a (fraction of the spacing past the dead band). */
static double shape_ref(double a)
{
	const double p = DEMO_KNOB_PEAK_PPM * 1e-6;
	const double f = DEMO_KNOB_FALL_PPM * 1e-6;
	const double m = (double)DEMO_KNOB_MID_UNM / DEMO_KNOB_UNM;

	if (a < p) {
		return sin(0.5 * PI_D * a / p);
	}
	if (a < f) {
		return m + (1.0 - m) * 0.5 * (1.0 + cos(PI_D * (a - p) / (f - p)));
	}
	return m;
}

/* Reference knob torque at rest (no damping, no feedforward), uNm; detent and snap state. */
static double knob_ref(double deg, int *detent, bool *snap)
{
	const double s = DEMO_DETENT_MDEG * 1e-3;
	const double h = DEMO_KNOB_HYST_MDEG / (double)DEMO_DETENT_MDEG;
	const double dead = DEMO_KNOB_DEAD_MDEG / (double)DEMO_DETENT_MDEG;
	const double pk = DEMO_KNOB_PEAK_PPM * 1e-6;
	const int last = DEMO_DETENTS - 1;
	double x = deg / s - *detent;
	double t;

	while (x > 0.5 + h && *detent < last) {
		(*detent)++;
		*snap = true;
		x -= 1.0;
	}
	while (x < -0.5 - h && *detent > 0) {
		(*detent)--;
		*snap = true;
		x += 1.0;
	}

	double a = fmax(fabs(x) - dead, 0.0);

	if (a < pk) {
		*snap = false;
	}

	if ((*detent == 0 && x < 0.0) || (*detent == last && x > 0.0)) {
		if (a < pk) {
			t = DEMO_KNOB_UNM * shape_ref(a);
		} else {
			double k =
				(DEMO_KNOB_WALL_UNM - DEMO_KNOB_UNM) / (DEMO_KNOB_WALL_MDEG * 1e-3);
			t = fmin(DEMO_KNOB_UNM + k * (a - pk) * s, DEMO_KNOB_WALL_UNM);
		}
		return -copysign(t, x);
	}
	t = DEMO_KNOB_UNM * shape_ref(a);
	if (*snap) {
		t = fmax(t, DEMO_KNOB_SNAP_UNM);
	}
	return -copysign(t, x);
}

ZTEST(demos, test_speed_map)
{
	struct demo d;

	init(&d, 1);
	/* 1000 rpm = 104719.8 mrad/s at the ends, 0 in the dead band. */
	zassert_within(demo_enter(&d, DEMO_SPEED, 0, 0).value, -104720, 1);
	zassert_within(demo_enter(&d, DEMO_SPEED, DEMO_POT_ONE, 0).value, 104720, 1);
	zassert_equal(demo_enter(&d, DEMO_SPEED, 500000, 0).value, 0);
	zassert_equal(demo_enter(&d, DEMO_SPEED, 519999, 0).value, 0);
	/* Continuous at the edge of the dead band: 1 ppm past it. */
	zassert_true(demo_enter(&d, DEMO_SPEED, 520001, 0).value <= 1);
	/* Out of range pot readings clamp. */
	zassert_within(demo_enter(&d, DEMO_SPEED, INT32_MAX, 0).value, 104720, 1);
	zassert_within(demo_enter(&d, DEMO_SPEED, INT32_MIN, 0).value, -104720, 1);
	init(&d, -1);
	zassert_within(demo_enter(&d, DEMO_SPEED, DEMO_POT_ONE, 0).value, -104720, 1);
}

ZTEST(demos, test_position_maps)
{
	struct demo d;
	struct demo_in in = {.pot = 1000000, .dt = 1000U};

	init(&d, 1);
	(void)demo_enter(&d, DEMO_POSITION, 500000, 1000);
	/* Pot end: half the 270 deg range further, 2356 mrad. */
	zassert_within(demo_step(&d, &in).value, 1000 + 2356, 1);
	/* Multiturn: ten turns up (62832 mrad) past 55 %, back below 45 %. */
	(void)demo_enter(&d, DEMO_MULTITURN, 0, 500);
	zassert_equal(demo_step(&d, &in).value, 500 + 62832);
	in.pot = 500000;
	zassert_equal(demo_step(&d, &in).kind, DEMO_CMD_NONE);
	in.pot = 400000;
	zassert_equal(demo_step(&d, &in).value, 500);
}

ZTEST(demos, test_knob_profile)
{
	struct demo d;
	int detent = 0;
	bool snap = false;
	double err = 0.0;
	int snaps = 0;
	struct demo_in in = {.has_obs = true, .dt = 1000U};

	init(&d, 1);
	(void)demo_enter(&d, DEMO_KNOB, 0, 0);
	/* At rest across all detents and into both walls, up and down again. */
	for (int dir = 0; dir < 2; dir++) {
		for (int k = 0; k <= 5000; k++) {
			int32_t pos = (dir == 0) ? -400 + k : 4600 - k; /* mrad */
			double deg = pos * (180.0 / PI_D) * 1e-3;

			in.pos = pos;
			struct demo_cmd c = demo_step(&d, &in);
			int before = detent;
			double ref = knob_ref(deg, &detent, &snap);

			zassert_equal(c.kind, DEMO_CMD_TORQUE);
			zassert_equal(d.detent, detent, "pos %d", pos);
			zassert_equal(d.snap, snap, "pos %d", pos);
			if (detent != before) {
				/* The snap: at once DEMO_KNOB_SNAP_UNM toward the new detent. */
				zassert_within(fabs(c.value), DEMO_KNOB_SNAP_UNM, 15.0, "pos %d",
					       pos);
				zassert_true((c.value > 0) == (detent > before), "pos %d", pos);
				snaps++;
			}
			err = fmax(err, fabs(c.value - ref));
		}
	}
	/* Three detent changes up, three down. */
	zassert_equal(snaps, 2 * (DEMO_DETENTS - 1));
	printf("knob profile: largest error %.1f uNm of %d\n", err, DEMO_KNOB_UNM);
	/* sin fit 1.1e-4 (6 uNm) plus the rounding of the integer chain. */
	zassert_true(err < 15.0, "error %f uNm", err);
}

ZTEST(demos, test_knob_damping)
{
	struct demo d;
	/* Detent spring: DEMO_KNOB_UNM pi/2 over the peak distance. */
	double p_rad = DEMO_KNOB_PEAK_PPM * 1e-6 * DEMO_DETENT_MDEG * 1e-3 * PI_D / 180.0;
	double k = DEMO_KNOB_UNM * 1e-6 * 0.5 * PI_D / p_rad;
	double kw = (DEMO_KNOB_WALL_UNM - DEMO_KNOB_UNM) * 1e-6 /
		    (DEMO_KNOB_WALL_MDEG * 1e-3 * PI_D / 180.0);
	double j = J_NANO * 1e-9;

	init(&d, 1);
	zassert_within(d.c_detent * 1e-9, 2.0 * sqrt(k * j), 1e-3 * 2.0 * sqrt(k * j));
	zassert_within(d.c_wall * 1e-9, 2.0 * sqrt(kw * j), 1e-3 * 2.0 * sqrt(kw * j));

	/* At a detent turning at 5 rpm (observer): pure damping, zeta 0.7. */
	struct demo_in in = {.has_obs = true, .speed_obs = 524, .dt = 1000U};

	(void)demo_enter(&d, DEMO_KNOB, 0, 0);
	double want = -0.7 * 2.0 * sqrt(k * j) * 0.524 * 1e6; /* uNm */
	/* Outside the fade (3 deg past the dead band): the 1 ms speed alone. */
	in.pos = 70; /* 4.0 deg */
	struct demo_cmd c = demo_step(&d, &in);
	int detent = 0;
	bool snap = false;
	double prof = knob_ref(70 * (180.0 / PI_D) * 1e-3, &detent, &snap);

	zassert_within(c.value - prof, want, 10.0, "%d vs %f", c.value, prof + want);
}

ZTEST(demos, test_free_friction)
{
	struct demo d;
	struct demo_in in = {.speed = (int32_t)(300 * RPM_D * 1000.0), .dt = 1000U};
	struct demo_cmd c = {0};

	init(&d, 1);
	(void)demo_enter(&d, DEMO_FREE, 0, 0);
	/* 150 ms at 300 rpm: free (not yet held), friction from the table. */
	for (int k = 0; k < 150; k++) {
		c = demo_step(&d, &in);
	}
	zassert_false(d.hold);
	zassert_within(c.value, 3000.0 + (4100.0 - 3000.0) * 200.0 / 900.0, 5.0, "%d", c.value);
	/* Steady: held after DEMO_FREE_SETTLE_US, at the speed it had. */
	for (int k = 0; k < 300; k++) {
		c = demo_step(&d, &in);
	}
	zassert_true(d.hold);
	zassert_within(d.w_set, 300 * RPM_D * 1e6, 2000.0);
	/* A hand slowing it 1 rpm: pushes back, DEMO_FREE_HAND_UNM per DEMO_FREE_HAND_RPM. */
	in.speed -= (int32_t)(RPM_D * 1000.0);
	for (int k = 0; k < 100; k++) {
		c = demo_step(&d, &in);
	}
	zassert_true(d.hold);
	zassert_within(c.value - (3000.0 + 1100.0 * 200.0 / 900.0) - d.t_hat * 1e-3,
		       DEMO_FREE_HAND_UNM / (double)DEMO_FREE_HAND_RPM, 10.0, "%d", c.value);
	/* Below DEMO_FREE_MIN_RPM: no torque. */
	in.speed = 500; /* 4.8 rpm */
	for (int k = 0; k < 100; k++) {
		c = demo_step(&d, &in);
	}
	zassert_equal(c.value, 0);
	zassert_false(d.hold);
}

/* Every input at the int32_t extremes, every application. */
ZTEST(demos, test_extremes)
{
	static const int32_t v[] = {INT32_MIN, INT32_MIN + 1, -1, 0, 1, INT32_MAX - 1, INT32_MAX};
	struct demo d;

	for (int app = 0; app < DEMO_COUNT; app++) {
		for (size_t i = 0; i < ARRAY_SIZE(v); i++) {
			for (size_t k = 0; k < ARRAY_SIZE(v); k++) {
				struct demo_in in = {.pot = v[i],
						     .pos = v[k],
						     .speed = v[i],
						     .speed_fast = v[k],
						     .speed_obs = v[i],
						     .has_obs = (k & 1U) != 0U,
						     .dt = (uint32_t)v[k]};

				init(&d, (i & 1U) ? -1 : 1);
				(void)demo_enter(&d, (enum demo_app)app, v[i], v[k]);
				for (int n = 0; n < 3; n++) {
					struct demo_cmd c = demo_step(&d, &in);

					/*
					 * No overflow (UBSan scenario); the damping may
					 * saturate at absurd speeds: the motor clamps the
					 * torque.
					 */
					zassert_true(c.kind <= DEMO_CMD_TORQUE);
				}
			}
		}
	}
}

/* Knob damping at its limits: the largest inertia, `demo damp 300`, int32 speeds. */
ZTEST(demos, test_knob_damping_extremes)
{
	static const int32_t w[] = {INT32_MIN, -1, 0, 1, INT32_MAX};
	const struct demo_cfg cfg = {.cw = 1, .pot_range = 4712, .inertia = INT32_MAX};
	int32_t pct = demo_knob_damp_pct;
	struct demo d;

	demo_knob_damp_pct = 300;
	for (size_t i = 0; i < ARRAY_SIZE(w); i++) {
		struct demo_in in = {.pot = DEMO_POT_ONE / 2,
				     .pos = 0,
				     .speed = w[i],
				     .speed_fast = w[i],
				     .speed_obs = w[i],
				     .has_obs = true,
				     .dt = 1000U};

		demo_init(&d, &cfg);
		zassert_true(d.c_wall > 0 && d.c_detent > 0);
		(void)demo_enter(&d, DEMO_KNOB, DEMO_POT_ONE / 2, 0);
		for (int n = 0; n < 3; n++) {
			struct demo_cmd c = demo_step(&d, &in);

			/* Damping opposes the motion (no overflow flipping its sign). */
			zassert_true((w[i] <= 0 || c.value <= 0) && (w[i] >= 0 || c.value >= 0),
				     "w %d: torque %d", w[i], c.value);
		}
	}
	demo_knob_damp_pct = pct;
}

ZTEST_SUITE(demos, NULL, NULL, NULL, NULL, NULL);
