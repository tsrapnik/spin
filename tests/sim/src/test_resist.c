/*
 * SPDX-License-Identifier: MIT
 *
 * Resistance estimator (v5, W3.2) on the closed-loop drive: 24 V, 36 kHz,
 * 160 ns dead time, winding at a set temperature, the controller with the
 * cold value. The estimator sees two consecutive periods per millisecond
 * (what the ISR is meant to hand to the thread, W4.2), with sample noise,
 * and the bridge model with the plant's values. Scored as the temperature
 * error of R: (R_est - R_w) / (R_w0 alpha).
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"
#include "hfi_cfg.h"

#define TS      (1.0f / 36000.0f)
#define VH      2.59f /* HF amplitude at 36 kHz on the bench (LOG.md, eddy saliency). */
#define I_DEAD  0.02f
#define T_REF   20.0f
#define RPM     (2.0 * PLANT_PI / 60.0)
#define PER_MS  36U /* PWM periods per thread step. */
#define K_PER_R (1.0 / ((double)FIT1036_RW * (double)FIT1036_ALPHA))

struct run {
	struct drive d;
	struct foc_resist e;
	struct foc_thermal t; /* Fed when therm is set. */
	bool therm;
	bool fresh; /* A block measurement not yet given to the thermal model. */
	uint32_t rng;
	unsigned int gates[5];
	/* Block measurements against the plant, K: count, sum, sum of squares, of z / sigma. */
	unsigned int nm;
	double m_sum, m_sq, m_z2;
};

static struct foc_bridge bridge(void)
{
	struct foc_bridge_params m = {
		.t_dead = {FIT1036_T_DEAD, FIT1036_T_DEAD, FIT1036_T_DEAD},
		.i_dead = I_DEAD,
		.r_hs = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
		.r_ls = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
		.t_ref = 25.0f,
		.ld = FIT1036_LD,
		.lq = FIT1036_LQ,
		.rs = FIT1036_RS,
		.ts = TS,
	};
	struct foc_bridge b;

	zassert_true(foc_bridge_init(&b, &m));
	return b;
}

static struct foc_resist_params est_params(void)
{
	return (struct foc_resist_params){
		.r0 = FIT1036_RW,
		.psi0 = FIT1036_PSI,
		.r_sigma0 = 0.2f,
		.psi_sigma0 = 0.05f * FIT1036_PSI,
		.r_rate = 2e-3f,
		.psi_rate = 1e-6f,
		.v_floor = 2e-3f,
		.i_min = 0.1f,
		.di_max = 0.1f,
		.dw_max = 30.0f,
		.t_block = 0.02f,
		.n_block = 40U,
		.ld = FIT1036_LD,
		.lq = FIT1036_LQ,
		.ts = TS,
	};
}

/* HFI drive in RUN at standstill (stiff rotor), winding dt above T_REF, flux psi_k times nominal.
 */
static void start(struct run *x, float dt, float psi_k)
{
	struct plant_params prm = hfi_salient();
	drive_cc_t cc = hfi_cycle_cfg();
	struct foc_bridge br = bridge();
	struct foc_resist_params ep = est_params();

	prm.ts = TS;
	prm.rs = FIT1036_RW;
	prm.r_bridge = FIT1036_R_BRIDGE;
	prm.alpha = FIT1036_ALPHA;
	prm.t_ref = T_REF;
	prm.t_amb = T_REF + dt;
	prm.t_dead = FIT1036_T_DEAD;
	prm.i_dead = I_DEAD;
	prm.psi = FIT1036_PSI * psi_k;
	prm.j = 1e6f;
	cc.ts = TS;
	cc.t_adv = DRIVE_ADV * TS;
	cc.hfi_vh = VH;
	cc.hfi_k_cross = 9.25f * (float)HFI_DEG;
	drive_init(&x->d, &prm, &cc, &drive_seq_cfg);
	x->d.manual = true;
	x->d.i_noise = 2e-3f;
	x->d.p.theta_e = 0.4;
	x->d.cmd = (struct foc_cmd){.state = FOC_STATE_RUN};
	zassert_true(foc_resist_init(&x->e, &ep, &br));
	x->rng = 0x9e3779b9U;
	x->therm = false;
	x->fresh = false;
	x->nm = 0U;
	x->m_sum = x->m_sq = x->m_z2 = 0.0;
	for (size_t k = 0; k < ARRAY_SIZE(x->gates); k++) {
		x->gates[k] = 0U;
	}
	drive_run(&x->d, 0.05f);
}

static struct foc_ab sample_ab(struct run *x)
{
	const struct plant *p = &x->d.p;
	double c = cos(p->theta_e), s = sin(p->theta_e);
	float n = x->d.i_noise;

	return (struct foc_ab){
		.alpha = (float)(p->id * c - p->iq * s) + n * drive_gauss(&x->rng),
		.beta = (float)(p->id * s + p->iq * c) + n * drive_gauss(&x->rng),
	};
}

/* Run for t, speed ramped from the present one to wm (mechanical) over t_ramp; feed the estimator.
 */
static void run(struct run *x, float t, double wm, float t_ramp)
{
	struct drive *d = &x->d;
	unsigned int n = (unsigned int)((double)t / d->p.ts + 0.5);
	unsigned int nr = (unsigned int)((double)t_ramp / d->p.ts + 0.5);
	double w0 = d->p.wm;

	for (unsigned int k = 0; k < n; k++) {
		if (k < nr) {
			d->p.wm = w0 + (wm - w0) * (double)(k + 1U) / (double)nr;
		} else {
			d->p.wm = wm;
		}

		bool take = d->k % PER_MS < 2U;
		struct foc_ab i0 = take ? sample_ab(x) : (struct foc_ab){0};

		drive_cycle(d);
		if (!take) {
			continue;
		}

		const struct plant_abc *a = &d->p.applied;
		struct foc_resist_period in = {
			.b = {.duty = {a->a, a->b, a->c},
			      .i0 = i0,
			      .i1 = sample_ab(x),
			      .sc = foc_sincos(d->st.theta),
			      .vbus = 24.0f},
			.omega = d->st.omega_f,
			.t_pcb = 25.0f,
			.use = (d->st.state == FOC_STATE_RUN) ? FOC_RESIST_Q : 0U,
		};

		if (d->c.hfi_w >= 1.0f) {
			in.use |= FOC_RESIST_D;
		}

		enum foc_resist_gate g = foc_resist_period(&x->e, &in);

		x->gates[g]++;
		if (g == FOC_RESIST_UPDATED && x->e.r_meas_var > 0.0f) {
			double ek = ((double)x->e.r_meas - plant_rw(&d->p)) * K_PER_R;

			x->nm++;
			x->m_sum += ek;
			x->m_sq += ek * ek;
			x->m_z2 += ek * ek / ((double)x->e.r_meas_var * K_PER_R * K_PER_R);
			x->fresh = true;
		}
		if (!x->therm || d->k % PER_MS != 1U) {
			continue;
		}

		/* Once per ms, after the second period: the mean |i|^2 of the two. */
		const struct foc_bridge_period *b = &in.b;
		float i2 = 0.5f * (b->i0.alpha * b->i0.alpha + b->i0.beta * b->i0.beta +
				   b->i1.alpha * b->i1.alpha + b->i1.beta * b->i1.beta);

		foc_thermal_predict(&x->t, 1e-3f, i2, d->st.omega_f);
		if (x->fresh) {
			(void)foc_thermal_update(&x->t, x->e.r_meas, x->e.r_meas_var);
			x->fresh = false;
		}
	}
}

static double err_k(const struct run *x)
{
	return ((double)x->e.r - plant_rw(&x->d.p)) * K_PER_R;
}

static double sigma_k(const struct run *x)
{
	return sqrt((double)x->e.p_rr) * K_PER_R;
}

static void report(const char *name, const struct run *x)
{
	printf("%s: Tw %.1f C, R %.4f (true %.4f) ohm, error %+.2f K, sigma %.2f K, psi %.3f%% "
	       "(sigma %.2f%%), blocks upd %u few %u low %u unsteady %u\n",
	       name, x->d.p.tw, (double)x->e.r, plant_rw(&x->d.p), err_k(x), sigma_k(x),
	       100.0 * ((double)x->e.psi / x->d.p.psi - 1.0),
	       100.0 * sqrt((double)x->e.p_pp) / x->d.p.psi, x->gates[FOC_RESIST_UPDATED],
	       x->gates[FOC_RESIST_FEW], x->gates[FOC_RESIST_LOW_I], x->gates[FOC_RESIST_UNSTEADY]);
}

/* Holding under load: R from both axes of the HF angle, cold and +30 K. */
ZTEST(sim_resist, test_hold)
{
	static const float dt[] = {0.0f, 30.0f};

	for (size_t k = 0; k < ARRAY_SIZE(dt); k++) {
		static struct run x;

		start(&x, dt[k], 1.0f);
		x.d.cmd.i_ref.q = 0.5f;
		run(&x, 2.0f, 0.0, 0.0f);
		report(k == 0 ? "hold 0.5 A, cold" : "hold 0.5 A, +30 K", &x);
		zassert_true(fabs(err_k(&x)) < 1.0, "error %.2f K", err_k(&x));
		zassert_true(fabs(err_k(&x)) < 4.0 * sigma_k(&x) + 0.2);
	}
}

/*
 * Moving at 100 rpm (HF blend) and 300 rpm (back-EMF observer) under load,
 * psi known, after the short hold every start has (the HF lock): the hold
 * gives R, the speed then keeps it.
 */
ZTEST(sim_resist, test_speed)
{
	static const double rpm[] = {100.0, 300.0};

	for (size_t k = 0; k < ARRAY_SIZE(rpm); k++) {
		static struct run x;
		char name[40];

		start(&x, 30.0f, 1.0f);
		x.d.cmd.i_ref.q = 0.5f;
		run(&x, 0.5f, 0.0, 0.0f);
		run(&x, 0.3f, rpm[k] * RPM, 0.2f);
		run(&x, 2.0f, rpm[k] * RPM, 0.0f);
		snprintf(name, sizeof(name), "%.0f rpm 0.5 A, +30 K", rpm[k]);
		report(name, &x);
		zassert_true(fabs(err_k(&x)) < 1.5, "error %.2f K", err_k(&x));
	}
}

/*
 * Flux 3 % below the prior (a warm magnet): at one speed and current R and
 * psi do not separate; a hold first, or a load change at speed, splits them.
 */
ZTEST(sim_resist, test_flux_unknown)
{
	static struct run x;

	start(&x, 30.0f, 0.97f);
	x.d.cmd.i_ref.q = 0.5f;
	run(&x, 0.3f, 300.0 * RPM, 0.2f);
	run(&x, 2.0f, 300.0 * RPM, 0.0f);
	report("300 rpm, psi -3 %, no hold", &x);

	double e_one = err_k(&x);

	for (int s = 0; s < 4; s++) {
		x.d.cmd.i_ref.q = (s & 1) ? 0.5f : 0.25f;
		run(&x, 0.5f, 300.0 * RPM, 0.0f);
	}
	report("300 rpm, psi -3 %, 0.25 / 0.5 A steps", &x);
	zassert_true(fabs(err_k(&x)) < 2.0, "error %.2f K", err_k(&x));
	zassert_true(fabs((double)x.e.psi / x.d.p.psi - 1.0) < 0.005);
	zassert_true(fabs(e_one) > fabs(err_k(&x)));

	start(&x, 30.0f, 0.97f);
	x.d.cmd.i_ref.q = 0.5f;
	run(&x, 1.0f, 0.0, 0.0f);
	run(&x, 0.3f, 300.0 * RPM, 0.2f);
	run(&x, 2.0f, 300.0 * RPM, 0.0f);
	report("hold, then 300 rpm, psi -3 %", &x);
	zassert_true(fabs(err_k(&x)) < 2.0, "error %.2f K", err_k(&x));
}

/* No current: the blocks are gated, the estimate holds, its variance grows. */
ZTEST(sim_resist, test_gates)
{
	static struct run x;

	start(&x, 30.0f, 1.0f);
	x.d.cmd.i_ref.q = 0.5f;
	run(&x, 1.0f, 0.0, 0.0f);

	float r = x.e.r, p = x.e.p_rr;
	uint32_t u = x.e.updates;

	x.d.cmd.i_ref.q = 0.0f;
	run(&x, 0.5f, 0.0, 0.0f);
	report("no current", &x);
	zassert_true(x.e.updates <= u + 1U); /* The block that holds the step at most. */
	zassert_true(fabsf(x.e.r - r) < 2e-3f);
	zassert_true(x.e.p_rr > p);

	/* A steep speed ramp: unsteady blocks are not taken. */
	x.d.cmd.i_ref.q = 0.5f;
	unsigned int us = x.gates[FOC_RESIST_UNSTEADY];

	run(&x, 0.3f, 300.0 * RPM, 0.1f); /* 69 rad/s el per block, dw_max 30 */
	report("ramp to 300 rpm in 0.1 s", &x);
	zassert_true(x.gates[FOC_RESIST_UNSTEADY] >= us + 4U);
	zassert_true(fabs(err_k(&x)) < 2.0, "error %.2f K", err_k(&x));
}

/*
 * Self-heating under load, the thermal model fed by the block measurements:
 * a fast node in the plant (0.5 J/K, 20 K/W: tau 10 s, so a few seconds of
 * sim heat it by > 10 K), the model with the same constants. Also checks
 * that the block measurements are unbiased and their variance honest.
 */
ZTEST(sim_resist, test_self_heat)
{
	static struct run x;
	struct foc_thermal_params tp = {
		.r_ref = FIT1036_RW,
		.t_ref = T_REF,
		.alpha = FIT1036_ALPHA,
		.c_th = 0.5f,
		.r_th = 20.0f,
		.t0 = T_REF,
		.t_sigma0 = 5.0f,
		.w_rate = 0.1f,
		.amb_rate = 0.05f,
	};

	start(&x, 0.0f, 1.0f);
	x.d.p.c_th = 0.5;
	x.d.p.r_th = 20.0;
	x.d.p.tw = x.d.p.t_amb = (double)T_REF;
	zassert_true(foc_thermal_init(&x.t, &tp));
	x.therm = true;
	x.d.cmd.i_ref.q = 0.8f;

	double e_max = 0.0;

	for (int s = 0; s < 8; s++) {
		run(&x, 0.5f, 0.0, 0.0f);
		if (s >= 1) {
			e_max = fmax(e_max, fabs((double)x.t.tw - x.d.p.tw));
		}
	}

	double n = (double)x.nm, mean = x.m_sum / n;

	printf("self-heat 0.8 A 4 s: Tw %.2f C (plant %.2f), error %+.2f K (max %.2f from 0.5 s), "
	       "sigma %.2f K, R error %+.2f K; block measurements %u: mean %+.2f K, sd %.2f K, "
	       "rms z %.2f\n",
	       (double)x.t.tw, x.d.p.tw, (double)x.t.tw - x.d.p.tw, e_max, sqrt((double)x.t.p_ww),
	       err_k(&x), x.nm, mean, sqrt(x.m_sq / n - mean * mean), sqrt(x.m_z2 / n));
	zassert_true(x.d.p.tw - (double)T_REF > 10.0, "rise %.1f K", x.d.p.tw - (double)T_REF);
	zassert_true(e_max < 2.0, "max %.2f K", e_max);
	zassert_true(fabs(mean) < 0.5);
	zassert_true(fabs((double)x.t.tw - x.d.p.tw) < 3.0 * sqrt((double)x.t.p_ww));
	/* Not over-confident; the block variance is conservative (LOG.md, W3.3). */
	zassert_true(x.m_z2 / n < 1.5);
	zassert_true(x.t.updates + 1U >= x.nm); /* The last one may wait for the next ms. */
}

ZTEST_SUITE(sim_resist, NULL, NULL, NULL, NULL, NULL);
