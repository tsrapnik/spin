/*
 * SPDX-License-Identifier: MIT
 *
 * Low speed and hold with the v2 speed loop (baseline for v3, docs/PLAN.md
 * P1.1): salient FIT1036 plant with the measured detent torque and bearing
 * friction, sense noise, 0.8 A current limit as on the bench. Reproduces
 * what the bench showed (LOG.md, Z5.2 and Z5.3): the rotor stays where a
 * hand leaves it, and runs unevenly at 1 and 30 rpm.
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"
#include "hfi_cfg.h"
#include "sim.h"

#define DEG    HFI_DEG
#define RPM    (2.0 * PLANT_PI / 60.0)
/* Friction smoothing: well below 1 rpm, so the rotor really sticks. */
#define FRIC_W 0.01

/*
 * A hand on the rotor: a stiff spring-damper from the hand angle to the
 * rotor, stronger than the motor at 0.8 A within a few degrees.
 */
#define HAND_K 2.0  /* Nm/rad mechanical: 0.8 A of torque (127 mNm) at 3.6 deg */
#define HAND_D 0.01 /* Nm s/rad: about critical with the rotor inertia */

static void init(struct drive *d)
{
	struct plant_params prm = hfi_detent();
	struct foc_cycle_cfg cc = hfi_cycle_cfg();
	struct foc_seq_cfg sc = hfi_seq_cfg();

	sc.i_max = 0.8f;
	drive_init(d, &prm, &cc, &sc);
	d->i_noise = 2e-3f;
	d->p.theta_e = 0.4;
	d->p.t_fric = FIT1036_FRICTION;
	d->p.fric_w_eps = FRIC_W;
	foc_seq_start(&d->s, 0.0f);
	zassert_true(drive_until(d, FOC_STATE_RUN, 0.5f) > 0.0);
	drive_run(d, 0.1f);
}

/* One cycle with the hand at angle th (mechanical, unwrapped) moving at w. */
static void hand_cycle(struct drive *d, double th, double w)
{
	d->p.t_load = -(HAND_K * (th - d->p.theta_m) + HAND_D * (w - d->p.wm));
	drive_cycle(d);
}

/*
 * Grab the rotor, turn it by \p dist (rad mechanical) at \p w (rad/s), hold
 * for 0.2 s, let go, wait 1 s. Returns the rest position minus the start.
 */
static double hand_push(struct drive *d, double dist, double w)
{
	double th0 = d->p.theta_m;
	double t_move = fabs(dist / w);
	unsigned int n_move = (unsigned int)(t_move / d->p.ts);
	unsigned int n_hold = (unsigned int)(0.2 / d->p.ts);
	double iq_max = 0.0;

	for (unsigned int k = 0; k < n_move; k++) {
		hand_cycle(d, th0 + dist * (double)k / (double)n_move, copysign(w, dist));
		iq_max = fmax(iq_max, fabs((double)d->st.i.q));
	}
	for (unsigned int k = 0; k < n_hold; k++) {
		hand_cycle(d, th0 + dist, 0.0);
		iq_max = fmax(iq_max, fabs((double)d->st.i.q));
	}
	d->p.t_load = 0.0;
	drive_run(d, 1.0f);
	printf("push %+.0f deg mech at %.0f rpm: |iq| max %.2f A, rest %+.2f deg mech from the "
	       "start, state %d\n",
	       dist / DEG, w / RPM, iq_max, (d->p.theta_m - th0) / DEG, d->s.state);
	return d->p.theta_m - th0;
}

/*
 * v2 at 0 rpm: the speed-PI integrator holds the integral of the speed
 * error, i.e. the position error, so a small push springs back (stiffness
 * K_i K_t). A push that drives the integrator into the current limit is
 * forgotten by the anti-windup: the rotor rests where it was let go. v3
 * (position loop) brings it back from any distance: test_position.c.
 */
ZTEST(sim_low_speed, test_push_at_zero_speed)
{
	struct drive d;
	/* K_i K_t = 0.6 Nm/rad with the measured inertia: 0.8 A at ~12 deg. */
	const double dist[] = {8.0 * DEG, -8.0 * DEG, 360.0 * DEG, -360.0 * DEG};

	init(&d);
	for (size_t k = 0; k < ARRAY_SIZE(dist); k++) {
		double rest = hand_push(&d, dist[k], 60.0 * RPM);

		zassert_equal(d.s.state, FOC_STATE_RUN);
		if (fabs(dist[k]) < 10.0 * DEG) {
			/* Below the current limit: springs back to within a few degrees. */
			zassert_true(fabs(rest) < 3.0 * DEG, "rest %f deg", rest / DEG);
		} else {
			/* Baseline: most of a saturating push stays. */
			zassert_true(fabs(rest) > 0.5 * fabs(dist[k]), "rest %f deg", rest / DEG);
		}
	}
}

/*
 * Speed mode at \p rpm for \p t seconds after a 0.5 s run-in: speed sd and
 * stuck time of the true rotor, and the spread of the position lag behind
 * the ideal ramp (stick-slip shows as a large spread).
 */
static void run_at(struct drive *d, double rpm, float t, double *sd_rel, double *stuck,
		   double *lag_pp)
{
	double w = rpm * RPM;
	unsigned int n = (unsigned int)((double)t / d->p.ts);
	double sum = 0.0, sum2 = 0.0, lag_min = 1e9, lag_max = -1e9;
	unsigned int n_stuck = 0U;

	foc_seq_set_speed(&d->s, (float)w);
	drive_run(d, 0.5f);

	double th0 = d->p.theta_m;

	for (unsigned int k = 0; k < n; k++) {
		drive_cycle(d);
		double lag = w * (double)(k + 1U) * d->p.ts - (d->p.theta_m - th0);

		sum += d->p.wm;
		sum2 += d->p.wm * d->p.wm;
		n_stuck += (fabs(d->p.wm) < 0.2 * w) ? 1U : 0U;
		lag_min = fmin(lag_min, lag);
		lag_max = fmax(lag_max, lag);
	}

	double mean = sum / n;

	*sd_rel = sqrt(fmax(sum2 / n - mean * mean, 0.0)) / w;
	*stuck = (double)n_stuck / n;
	*lag_pp = lag_max - lag_min;
	printf("%4.0f rpm for %.1f s: mean %.2f rpm, speed sd %.0f %% of the reference, stuck "
	       "(< 20 %%) %.0f %% of the time, position lag spread %.2f deg mech\n",
	       rpm, (double)t, mean / RPM, *sd_rel * 100.0, *stuck * 100.0, *lag_pp / DEG);
}

/* 1 rpm: one electrical period (two detent periods) takes 5.5 s. */
ZTEST(sim_low_speed, test_1rpm)
{
	struct drive d;
	double sd, stuck, lag;

	init(&d);
	run_at(&d, 1.0, 6.0f, &sd, &stuck, &lag);
	zassert_equal(d.s.state, FOC_STATE_RUN);
	/*
	 * Baseline (stick-slip, as on the bench); the position loop: test_position.c.
	 * Measured inertia: stuck 44 % of the time, 4.0 deg (was 75 %, 8.2 deg).
	 */
	zassert_true(stuck > 0.3 && lag > 3.0 * DEG, "stuck %f lag %f deg", stuck, lag / DEG);
}

ZTEST(sim_low_speed, test_30rpm)
{
	struct drive d;
	double sd, stuck, lag;

	init(&d);
	run_at(&d, 30.0, 1.0f, &sd, &stuck, &lag);
	zassert_equal(d.s.state, FOC_STATE_RUN);
	/*
	 * Baseline (uneven, as on the bench); the position loop: test_position.c.
	 * Measured inertia: speed sd 27 %, 2.1 deg (was 105 %, 6.5 deg).
	 */
	zassert_true(sd > 0.15 && lag > 1.5 * DEG, "sd %f lag %f deg", sd, lag / DEG);
}

ZTEST_SUITE(sim_low_speed, NULL, NULL, NULL, NULL, NULL);
