/*
 * SPDX-License-Identifier: MIT
 *
 * Thermal model with the resistance update (v5, W3.3), against a reference
 * node in double precision: soaked start, self-heating under load, cool-down
 * without measurements, model constants off, ambient drift. Measurements are
 * the winding resistance with Gaussian noise, as foc_resist.r_meas gives
 * them per block.
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "est.h"

/* One-node guess for the FIT1036 until W1.3 measures it: tau = 200 s. */
#define C_TH    10.0
#define R_TH    20.0
#define T_REF   20.0
#define T_SOAK  25.0
#define DT      1e-3
#define K_PER_R (1.0 / ((double)FIT1036_RW * (double)FIT1036_ALPHA))

struct ref {
	double tw, ta, c, rth;
	uint32_t rng;
};

static double gauss(uint32_t *s)
{
	double u[2];

	for (int k = 0; k < 2; k++) {
		*s = *s * 1664525U + 1013904223U;
		u[k] = ((double)(*s >> 8) + 0.5) / 16777216.0;
	}
	return sqrt(-2.0 * log(u[0])) * cos(6.283185307179586 * u[1]);
}

static double ref_r(const struct ref *x)
{
	return (double)FIT1036_RW * (1.0 + (double)FIT1036_ALPHA * (x->tw - T_REF));
}

static struct est_thermal_si params(double c_k, double rth_k)
{
	return (struct est_thermal_si){
		.r_ref = FIT1036_RW,
		.t_ref = (float)T_REF,
		.alpha = FIT1036_ALPHA,
		.c_th = (float)(C_TH * c_k),
		.r_th = (float)(R_TH * rth_k),
		.t0 = (float)T_SOAK,
		.t_sigma0 = 5.0f,
		.w_rate = 0.1f,
		.amb_rate = 0.05f,
	};
}

struct run {
	struct ref x;
	est_thermal_t t;
	double err_max; /* Largest |tw error| from 1 s after the first measurement on. */
	double t_upd;   /* Time since the first measurement. */
	double sigma_r; /* Measurement noise, ohm. */
	double t_meas;  /* Measurement interval while |i| >= 0.3 A, s. */
	double since;   /* Time since the last measurement. */
	double ta_rate; /* Ambient drift, K/s. */
};

static void start(struct run *r, double c_k, double rth_k, double t_meas)
{
	struct est_thermal_si p = params(c_k, rth_k);

	*r = (struct run){
		.x = {.tw = T_SOAK, .ta = T_SOAK, .c = C_TH, .rth = R_TH, .rng = 0x2545f491U},
		.sigma_r = 2.0 / K_PER_R, /* 2 K per block */
		.t_meas = t_meas,
	};
	zassert_true(est_thermal_init(&r->t, &p));
}

/* Run for t at current i (amplitude); measure every t_meas while i >= 0.3 A. */
static void run(struct run *r, double t, double i)
{
	unsigned int n = (unsigned int)(t / DT + 0.5);

	for (unsigned int k = 0; k < n; k++) {
		struct ref *x = &r->x;
		double loss = 1.5 * ref_r(x) * i * i;

		x->tw += (loss - (x->tw - x->ta) / x->rth) / x->c * DT;
		x->ta += r->ta_rate * DT;
		est_thermal_predict(&r->t, (float)DT, (float)(i * i), 0.0f);
		r->since += DT;
		if (i >= 0.3 && r->since >= r->t_meas - 0.5 * DT) {
			double z = ref_r(x) + r->sigma_r * gauss(&x->rng);

			zassert_true(est_thermal_update(&r->t, z, r->sigma_r * r->sigma_r));
			r->since = 0.0;
		}
		if (est_thermal_updates(&r->t) > 0U) {
			r->t_upd += DT;
		}
		if (r->t_upd > 1.0) {
			r->err_max = fmax(r->err_max, fabs(est_tw(&r->t) - x->tw));
		}
	}
}

static double err(const struct run *r)
{
	return est_tw(&r->t) - r->x.tw;
}

static void report(const char *name, const struct run *r)
{
	printf("%s: Tw %.2f C (true %.2f), error %+.2f K (max %.2f), sigma %.2f K, Tamb %.2f "
	       "(true %.2f) sigma %.2f K, updates %u\n",
	       name, est_tw(&r->t), r->x.tw, err(r), r->err_max, sqrt(est_tw_var(&r->t)),
	       est_tamb(&r->t), r->x.ta, sqrt(est_tamb_var(&r->t)), est_thermal_updates(&r->t));
}

/* Model exact: 0.8 A for 300 s (+30 K), then 600 s at rest without measurements. */
ZTEST(foc_thermal, test_self_heat)
{
	static struct run r;

	start(&r, 1.0, 1.0, 0.02);
	run(&r, 300.0, 0.8);
	report("0.8 A 300 s, measured every 20 ms", &r);
	zassert_true(r.x.tw - T_SOAK >= 30.0, "rise %.1f K", r.x.tw - T_SOAK);
	zassert_true(r.err_max < 1.5, "max %.2f K", r.err_max);
	zassert_true(fabs(err(&r)) < 1.0);

	r.err_max = 0.0;
	run(&r, 600.0, 0.0);
	report("then 600 s at rest", &r);
	zassert_true(r.err_max < 1.5, "max %.2f K", r.err_max);
	zassert_true(r.x.tw - T_SOAK < 2.0); /* Back near ambient. */
}

/*
 * Heat capacity and thermal resistance 20 % off both ways, an estimate only
 * every 2 s (the coverage target): within 5 K while heating and in the
 * cool-down that has none.
 */
ZTEST(foc_thermal, test_model_off)
{
	static const double k[][2] = {{1.2, 0.8}, {0.8, 1.2}, {1.2, 1.0},
				      {0.8, 1.0}, {1.0, 1.2}, {1.0, 0.8}};

	for (size_t m = 0; m < ARRAY_SIZE(k); m++) {
		static struct run r;
		char name[64];

		start(&r, k[m][0], k[m][1], 2.0);
		run(&r, 300.0, 0.8);
		snprintf(name, sizeof(name), "C x%.1f, Rth x%.1f, heat", k[m][0], k[m][1]);
		report(name, &r);
		zassert_true(r.err_max < 5.0, "max %.2f K", r.err_max);

		r.err_max = 0.0;
		run(&r, 600.0, 0.0);
		snprintf(name, sizeof(name), "C x%.1f, Rth x%.1f, cool", k[m][0], k[m][1]);
		report(name, &r);
		zassert_true(r.err_max < 5.0, "max %.2f K", r.err_max);
	}
}

/* Ambient rising 10 K over 40 min, load on and off every 2 min: T_amb follows. */
ZTEST(foc_thermal, test_ambient_drift)
{
	static struct run r;

	start(&r, 1.0, 1.0, 0.02);
	r.ta_rate = 10.0 / 2400.0;
	for (int s = 0; s < 20; s++) {
		run(&r, 120.0, (s & 1) ? 0.0 : 0.6);
	}
	report("ambient +10 K, load cycled", &r);
	zassert_true(r.err_max < 3.0, "max %.2f K", r.err_max);
	zassert_true(fabs(est_tamb(&r.t) - r.x.ta) < 3.0, "Tamb %.2f true %.2f", est_tamb(&r.t),
		     r.x.ta);
}

/* Soaked, but 6 K away from the start guess: the first measurement moves both. */
ZTEST(foc_thermal, test_soaked_start)
{
	static struct run r;

	start(&r, 1.0, 1.0, 0.02);
	r.x.tw = r.x.ta = T_SOAK + 6.0;
	r.sigma_r = 0.5 / K_PER_R;
	run(&r, 0.02, 0.5);
	report("soaked 6 K above t0, one measurement", &r);
	zassert_equal(est_thermal_updates(&r.t), 1U);
	zassert_true(fabs(err(&r)) < 1.0);
	zassert_true(fabs(est_tamb(&r.t) - r.x.ta) < 1.0);
}

/* No information, no change; a measurement is refused before init succeeds. */
ZTEST(foc_thermal, test_no_info)
{
	struct est_thermal_si p = params(1.0, 1.0);
	est_thermal_t t;

	zassert_true(est_thermal_init(&t, &p));
	zassert_false(est_thermal_update(&t, (double)FIT1036_RW, 0.0));
	zassert_false(est_thermal_update(&t, 0.0, 1e-4));
	zassert_equal(est_thermal_updates(&t), 0U);
	zassert_within(est_tw(&t), T_SOAK, 1e-6);

	/* Loss from speed alone: friction / iron heat the node. */
	p.p_w1 = 1e-3f;
	zassert_true(est_thermal_init(&t, &p));
	est_thermal_predict(&t, 10.0f, 0.0f, -1000.0f);
	zassert_within(est_loss(&t), 1.0, EST_TOL(1e-6, 1e-5));
	zassert_true(est_tw(&t) > T_SOAK);

	p.c_th = 0.0f;
	zassert_false(est_thermal_init(&t, &p));
	zassert_false(est_thermal_update(&t, (double)FIT1036_RW, 1e-4));
	est_thermal_predict(&t, 1.0f, 1.0f, 0.0f);
	zassert_equal(est_tw(&t), 0.0);
}

ZTEST_SUITE(foc_thermal, NULL, NULL, NULL, NULL, NULL);
