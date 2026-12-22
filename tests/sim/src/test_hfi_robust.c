/*
 * SPDX-License-Identifier: MIT
 *
 * Zero-speed start and operation with the plant off the controller's
 * parameters by +-30 %: inductance level (L_d and L_q together), saliency
 * k_s (L_q moved), d saturation (polarity contrast) and Rs, sense noise on.
 * Each variant: 12 start angles (polarity, motion), then speed steps through
 * zero and through the blend region.
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"
#include "hfi_cfg.h"

#define DEG HFI_DEG

struct variant {
	const char *name;
	float l_scale;   /* L_d and L_q */
	float ks_scale;  /* k_s, by moving L_q */
	float sat_scale; /* d saturation */
	float rs_scale;
};

static struct plant_params plant_of(const struct variant *v)
{
	struct plant_params p = hfi_salient();
	float ks = (FIT1036_LQ - FIT1036_LD) / (FIT1036_LQ + FIT1036_LD) * v->ks_scale;

	p.ld = FIT1036_LD * v->l_scale;
	p.lq = p.ld * (1.0f + ks) / (1.0f - ks);
	p.dsat = FIT1036_DSAT * v->sat_scale;
	p.rs = FIT1036_RS * v->rs_scale;
	return p;
}

static void init(struct drive *d, const struct plant_params *prm, double th0)
{
	drive_cc_t cc = hfi_cycle_cfg();
	drive_sc_t sc = hfi_seq_cfg();

	drive_init(d, prm, &cc, &sc);
	d->i_noise = 2e-3f;
	d->p.theta_e = th0;
	d->p.t_fric = 0.005;
}

static double wrap(double x)
{
	return x - 2.0 * PLANT_PI * round(x / (2.0 * PLANT_PI));
}

static void run_variant(const struct variant *v)
{
	struct plant_params prm = plant_of(v);
	double r_lo = 10.0, r_hi = 0.0, mv_max = 0.0, err_start = 0.0;

	for (int n = 0; n < 12; n++) {
		double th0 = -PLANT_PI + (n + 0.5) * PLANT_PI / 6.0;
		struct drive d;

		init(&d, &prm, th0);
		drive_start(&d, 0.0f);
		zassert_true(drive_until(&d, FOC_STATE_RUN, 0.5f) > 0.0,
			     "%s th0 %.0f: no RUN (state %d, faults 0x%x, ratio %f)", v->name,
			     th0 / DEG, d.s.state, d.s.faults, (double)d.s.pol_ratio);

		double mv = fabs(wrap(d.p.theta_e - th0)) / (double)prm.pole_pairs;

		drive_run(&d, 0.05f);

		double e = fabs(drive_angle_err(&d));

		zassert_true(e < DRIVE_HF_TOL(5.0 * DEG) && mv < 5.0 * DEG,
			     "%s th0 %.0f: err %.1f deg el, moved %.2f deg mech, ratio %.4f",
			     v->name, th0 / DEG, e / DEG, mv / DEG, (double)d.s.pol_ratio);
		/* Contrast from the side of 1 that was measured. */
		double c = (d.s.pol_ratio > 1.0f) ? (double)d.s.pol_ratio
						  : 1.0 / (double)d.s.pol_ratio;

		r_lo = fmin(r_lo, c);
		r_hi = fmax(r_hi, c);
		mv_max = fmax(mv_max, mv);
		err_start = fmax(err_start, e);
	}

	/* Through zero (+-50 rpm) and through the blend region (+-60 rad/s). */
	const float targets[] = {5.24f, -5.24f, 60.0f, -60.0f, 0.0f};
	struct drive d;
	double err_run = 0.0, w_err = 0.0;

	init(&d, &prm, 0.4);
	drive_start(&d, 0.0f);
	zassert_true(drive_until(&d, FOC_STATE_RUN, 0.5f) > 0.0);
	for (size_t k = 0; k < ARRAY_SIZE(targets); k++) {
		double w_sum = 0.0;

		drive_set_speed(&d, targets[k]);
		for (int n = 0; n < DRIVE_CYCLES(10000); n++) {
			drive_cycle(&d);
			err_run = fmax(err_run, fabs(drive_angle_err(&d)));
			/* Mean over the last 0.1 s: the HF noise ripples the speed. */
			w_sum += (n >= DRIVE_CYCLES(8000)) ? d.p.wm : 0.0;
		}
		zassert_equal(d.s.state, FOC_STATE_RUN, "%s", v->name);
		w_err = fmax(w_err, fabs(w_sum / DRIVE_CYCLES(2000.0) - (double)targets[k]) /
					    (0.05 * fabs((double)targets[k]) + 0.3));
	}
	printf("%-10s contrast %.3f..%.3f, start err <= %.2f deg el, motion <= %.3f deg mech, "
	       "run err <= %.2f deg el, speed err <= %.2f of tolerance\n",
	       v->name, r_lo, r_hi, err_start / DEG, mv_max / DEG, err_run / DEG, w_err);
	zassert_true(err_run < 10.0 * DEG, "%s: run err %f deg", v->name, err_run / DEG);
	zassert_true(w_err < 1.0, "%s: speed error %f of tolerance", v->name, w_err);
}

ZTEST(sim_hfi_robust, test_inductance)
{
	const struct variant v[] = {
		{"L -30%", 0.7f, 1.0f, 1.0f, 1.0f},
		{"L +30%", 1.3f, 1.0f, 1.0f, 1.0f},
	};

	for (size_t k = 0; k < ARRAY_SIZE(v); k++) {
		run_variant(&v[k]);
	}
}

ZTEST(sim_hfi_robust, test_saliency)
{
	const struct variant v[] = {
		{"ks -30%", 1.0f, 0.7f, 1.0f, 1.0f},
		{"ks +30%", 1.0f, 1.3f, 1.0f, 1.0f},
	};

	for (size_t k = 0; k < ARRAY_SIZE(v); k++) {
		run_variant(&v[k]);
	}
}

ZTEST(sim_hfi_robust, test_saturation)
{
	const struct variant v[] = {
		{"sat -30%", 1.0f, 1.0f, 0.7f, 1.0f},
		{"sat +30%", 1.0f, 1.0f, 1.3f, 1.0f},
	};

	for (size_t k = 0; k < ARRAY_SIZE(v); k++) {
		run_variant(&v[k]);
	}
}

ZTEST(sim_hfi_robust, test_resistance)
{
	const struct variant v[] = {
		{"Rs -30%", 1.0f, 1.0f, 1.0f, 0.7f},
		{"Rs +30%", 1.0f, 1.0f, 1.0f, 1.3f},
	};

	for (size_t k = 0; k < ARRAY_SIZE(v); k++) {
		run_variant(&v[k]);
	}
}

/* All at once, in the direction that makes the HF signal weakest. */
ZTEST(sim_hfi_robust, test_worst_corner)
{
	const struct variant v = {"worst", 1.3f, 0.7f, 0.7f, 1.3f};

	run_variant(&v);
}

ZTEST_SUITE(sim_hfi_robust, NULL, NULL, NULL, NULL, NULL);
