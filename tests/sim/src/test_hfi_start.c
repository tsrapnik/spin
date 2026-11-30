/*
 * SPDX-License-Identifier: MIT
 *
 * Zero-speed start with HF injection through the sequencer: HF_LOCK,
 * one-sided polarity test, RUN with a speed reference that may be 0 or
 * cross zero. Salient FIT1036 plant with sense noise.
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"
#include "sim.h"

#define DEG (PLANT_PI / 180.0)

static struct plant_params salient(void)
{
	struct plant_params p = sim_motor;

	p.ld = FIT1036_LD;
	p.lq = FIT1036_LQ;
	p.dsat = FIT1036_DSAT;
	p.cross = FIT1036_CROSS;
	return p;
}

static struct foc_cycle_cfg cycle_cfg(void)
{
	struct foc_cycle_cfg c = drive_cycle_cfg;

	c.hfi_vh = 2.0f;
	c.hfi_ks = (FIT1036_LQ - FIT1036_LD) / (FIT1036_LQ + FIT1036_LD);
	c.hfi_w_lo = 100.0f;
	c.hfi_w_hi = 200.0f;
	c.hfi_w_off = 300.0f;
	c.hfi_t_fade = 0.02f;
	return c;
}

static struct foc_seq_cfg seq_cfg(void)
{
	struct foc_seq_cfg s = drive_seq_cfg;

	s.hfi = 1U;
	s.t_lock = 0.05f;
	s.i_pol = 0.5f;
	s.t_pol_ramp = 0.01f;
	s.t_pol_meas = 0.02f;
	return s;
}

static void init(struct drive *d, const struct plant_params *prm, double th0)
{
	struct foc_cycle_cfg cc = cycle_cfg();
	struct foc_seq_cfg sc = seq_cfg();

	drive_init(d, prm, &cc, &sc);
	d->i_noise = 2e-3f;
	d->p.theta_e = th0;
	d->p.t_fric = 0.005;
}

/* Rotor angle moved since th0, electrical, wrapped. */
static double moved(const struct drive *d, double th0)
{
	double x = d->p.theta_e - th0;

	return fabs(x - 2.0 * PLANT_PI * round(x / (2.0 * PLANT_PI)));
}

ZTEST(sim_hfi_start, test_start_from_36_angles)
{
	struct plant_params prm = salient();
	int ok = 0, flips = 0;
	double r_min = 10.0, r_max = 0.0, mv_max = 0.0, err_max = 0.0;

	for (int n = 0; n < 36; n++) {
		double th0 = -PLANT_PI + (n + 0.5) * PLANT_PI / 18.0;
		struct drive d;

		init(&d, &prm, th0);
		foc_seq_start(&d.s, 0.0f);

		double t = drive_until(&d, FOC_STATE_RUN, 0.5f);

		zassert_true(t > 0.0, "th0 %.0f: no RUN (state %d, faults 0x%x)", th0 / DEG,
			     d.s.state, d.s.faults);

		double mv = moved(&d, th0) / (double)prm.pole_pairs;

		drive_run(&d, 0.05f);

		double e = fabs(drive_angle_err(&d));
		bool good = e < 5.0 * DEG && mv < 5.0 * DEG;

		ok += good ? 1 : 0;
		flips += d.s.pol_flipped;
		r_min = fmin(r_min, (double)d.s.pol_ratio);
		r_max = fmax(r_max, (double)d.s.pol_ratio);
		mv_max = fmax(mv_max, mv);
		err_max = fmax(err_max, e);
		if (!good) {
			printf("th0 %+.0f deg: err %.1f deg, moved %.2f deg mech, ratio %.4f\n",
			       th0 / DEG, e / DEG, mv / DEG, (double)d.s.pol_ratio);
		}
	}
	printf("36 starts: %d ok, %d flipped, |ratio - 1| %.4f..%.4f (ratio %.4f..%.4f), "
	       "max err %.2f deg el, max motion before RUN %.3f deg mech\n",
	       ok, flips, fmin(fabs(r_min - 1.0), fabs(r_max - 1.0)),
	       fmax(fabs(r_min - 1.0), fabs(r_max - 1.0)), r_min, r_max, err_max / DEG,
	       mv_max / DEG);
	zassert_equal(ok, 36);
	/* PLL starts at 0: about half the angles lock on -d first. */
	zassert_true(flips > 10 && flips < 26, "flips %d", flips);
}

/* Hold 0 rpm, then a load step of about 0.3 A worth of torque. */
ZTEST(sim_hfi_start, test_hold_zero_with_load_step)
{
	struct plant_params prm = salient();
	struct drive d;
	double kt = 1.5 * FIT1036_PP * (double)FIT1036_PSI;
	double err_max = 0.0;

	init(&d, &prm, 1.0);
	d.p.t_fric = 0.0;
	foc_seq_start(&d.s, 0.0f);
	zassert_true(drive_until(&d, FOC_STATE_RUN, 0.5f) > 0.0);
	drive_run(&d, 0.1f);

	double th_hold = d.p.theta_e;

	d.p.t_load = kt * 0.3;
	for (int k = 0; k < 8000; k++) {
		drive_cycle(&d);
		err_max = fmax(err_max, fabs(drive_angle_err(&d)));
	}
	printf("hold 0 rpm, load step %.1f mNm: max angle err %.2f deg el, iq %.3f A, "
	       "speed %.3f rad/s, drift %.1f deg mech\n",
	       d.p.t_load * 1e3, err_max / DEG, (double)d.st.i.q, d.p.wm,
	       moved(&d, th_hold) / (double)prm.pole_pairs / DEG);
	zassert_equal(d.s.state, FOC_STATE_RUN);
	zassert_true(err_max < 10.0 * DEG, "err %f deg", err_max / DEG);
	zassert_within(d.p.wm, 0.0, 0.5, "wm %f", d.p.wm);
	zassert_within((double)d.st.i.q, 0.3, 0.05);
}

/* Speed steps that cross zero and the blend region, both ways. */
ZTEST(sim_hfi_start, test_reversal_and_blend)
{
	struct plant_params prm = salient();
	struct drive d;
	/* rad/s mechanical: +-50 rpm stays in HF; +-60 rad/s is above hfi_w_off. */
	const float targets[] = {5.24f, -5.24f, 60.0f, -60.0f, 0.0f};

	init(&d, &prm, -2.0);
	foc_seq_start(&d.s, 0.0f);
	zassert_true(drive_until(&d, FOC_STATE_RUN, 0.5f) > 0.0);
	for (size_t k = 0; k < ARRAY_SIZE(targets); k++) {
		double err_max = 0.0;

		foc_seq_set_speed(&d.s, targets[k]);
		for (int n = 0; n < 12000; n++) {
			drive_cycle(&d);
			err_max = fmax(err_max, fabs(drive_angle_err(&d)));
		}
		printf("target %+.2f rad/s: speed %+.3f, max angle err %.2f deg el, level %.2f\n",
		       (double)targets[k], d.p.wm, err_max / DEG, (double)d.c.hfi_level);
		zassert_equal(d.s.state, FOC_STATE_RUN);
		zassert_true(err_max < 10.0 * DEG, "target %f: err %f deg", (double)targets[k],
			     err_max / DEG);
		zassert_within(d.p.wm, (double)targets[k], 0.05 * fabs((double)targets[k]) + 0.3,
			       "target %f: wm %f", (double)targets[k], d.p.wm);
	}
}

/* Sequencer asks for HF_LOCK, controller has no injection configured: trips. */
ZTEST(sim_hfi_start, test_hfi_not_configured)
{
	struct plant_params prm = salient();
	struct foc_seq_cfg sc = seq_cfg();
	struct drive d;

	drive_init(&d, &prm, &drive_cycle_cfg, &sc);
	foc_seq_start(&d.s, 0.0f);
	zassert_true(drive_until(&d, FOC_STATE_FAULT, 0.1f) > 0.0);
	zassert_equal(d.s.faults, FOC_FAULT_CFG);
}

/* Round rotor: no polarity contrast, the start refuses to guess. */
ZTEST(sim_hfi_start, test_no_contrast_fails)
{
	struct plant_params prm = sim_motor;
	struct drive d;

	prm.ld = FIT1036_LD;
	prm.lq = FIT1036_LQ;
	init(&d, &prm, 0.5);
	foc_seq_start(&d.s, 0.0f);
	zassert_true(drive_until(&d, FOC_STATE_FAULT, 0.5f) > 0.0, "state %d ratio %f", d.s.state,
		     (double)d.s.pol_ratio);
	zassert_equal(d.s.faults, FOC_FAULT_HFI);
	printf("no saturation: ratio %.4f -> FOC_FAULT_HFI\n", (double)d.s.pol_ratio);
}

ZTEST_SUITE(sim_hfi_start, NULL, NULL, NULL, NULL, NULL);
