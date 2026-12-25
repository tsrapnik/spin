/*
 * SPDX-License-Identifier: MIT
 *
 * Winding temperature as the motor thread runs it (v5, W4.2): the
 * controller's records (struct foc_rec) into foc_temp once per thread
 * millisecond, a new request after each. Same drive and estimator settings
 * as test_resist.c (24 V, 36 kHz controller, 160 ns dead time, cold R in
 * the controller), so the numbers compare; here the periods come from the
 * controller instead of the plant, which also checks the recorder's
 * alignment of samples, duties and angles. Runs in the split scenarios too
 * (the window recorder) at the same PWM frequency: at 72 kHz the dead time
 * is twice the voltage and the 300 rpm case reads +2 K (LOG.md, W4.2).
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"
#include "est.h"
#include "hfi_cfg.h"

/* PWM at 36 kHz in every scenario (the split ones run the controller at 36 / DRIVE_SPLIT kHz). */
#define TS_PWM  (1.0f / 36000.0f)
#define TS      ((float)DRIVE_SPLIT * TS_PWM) /* Controller period. */
#define VH      2.59f
#define I_DEAD  0.02f
#define T_REF   20.0f
#define RPM     (2.0 * PLANT_PI / 60.0)
#define PER_MS  36U /* PWM periods per thread step. */
#define K_PER_R (1.0 / ((double)FIT1036_RW * (double)FIT1036_ALPHA))

struct run {
	struct drive d;
	est_temp_t t;
	unsigned int ms, got;
};

static const struct est_bridge_si bridge = {
	.t_dead = {FIT1036_T_DEAD, FIT1036_T_DEAD, FIT1036_T_DEAD},
	.i_dead = I_DEAD,
	.r_hs = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
	.r_ls = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
	.t_ref = 25.0f,
	.ld = FIT1036_LD,
	.lq = FIT1036_LQ,
	.rs = FIT1036_RS,
	.ts = TS_PWM,
};

static const struct est_resist_si resist = {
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
	.ts = TS_PWM,
};

/* A slow node (the bench motor's order): the winding stays near the plant's over a run. */
static const struct est_thermal_si thermal = {
	.r_ref = FIT1036_RW,
	.t_ref = T_REF,
	.alpha = FIT1036_ALPHA,
	.c_th = 50.0f,
	.r_th = 5.0f,
	.t0 = T_REF,
	.t_sigma0 = 20.0f,
	.w_rate = 0.1f,
	.amb_rate = 0.05f,
};

/* HFI drive in RUN at standstill (stiff rotor), winding dt above T_REF. */
static void start(struct run *x, float dt, float t_limit, float t_band)
{
	struct plant_params prm = hfi_salient();
	drive_cc_t cc = hfi_cycle_cfg();

	prm.ts = TS;
	prm.rs = FIT1036_RW;
	prm.r_bridge = FIT1036_R_BRIDGE;
	prm.alpha = FIT1036_ALPHA;
	prm.t_ref = T_REF;
	prm.t_amb = T_REF + dt;
	prm.t_dead = FIT1036_T_DEAD;
	prm.i_dead = I_DEAD;
	prm.psi = FIT1036_PSI;
	prm.j = 1e6f;
	cc.ts = TS;
	cc.t_adv = DRIVE_ADV * TS;
	cc.hfi_vh = VH;
	cc.hfi_k_cross = 9.25f * (float)HFI_DEG;
	drive_init(&x->d, &prm, &cc, &drive_seq_cfg);
	x->d.manual = true;
	x->d.i_noise = 2e-3f;
	x->d.p.theta_e = 0.4;
	x->d.cmd = (drive_cmd_t){.state = FOC_STATE_RUN};
	/* The plant's node: soaked at T_REF + dt, slow. */
	x->d.p.c_th = 50.0;
	x->d.p.r_th = 5.0;
	x->d.p.tw = (double)(T_REF + dt);
	zassert_true(est_temp_init(&x->t, &bridge, &resist, &thermal, 25.0f, t_limit, t_band));
	x->ms = x->got = 0U;
	drive_run(&x->d, 0.05f);
}

/* Run for t, speed ramped from the present one to wm (mechanical) over t_ramp. */
static void run(struct run *x, float t, double wm, float t_ramp)
{
	struct drive *d = &x->d;
	unsigned int n = (unsigned int)((double)t / d->p.ts + 0.5);
	unsigned int nr = (unsigned int)((double)t_ramp / d->p.ts + 0.5);
	double w0 = d->p.wm;

	for (unsigned int k = 0; k < n; k++) {
		d->p.wm = (k < nr) ? w0 + (wm - w0) * (double)(k + 1U) / (double)nr : wm;
		drive_cycle(d);
		if (d->k % PER_MS == 0U) {
			x->ms++;
			x->got += est_temp_step(&x->t, d, 1e-3f) ? 1U : 0U;
		}
	}
}

static double r_err_k(const struct run *x)
{
	return (est_r(est_temp_resist(&x->t)) - plant_rw(&x->d.p)) * K_PER_R;
}

static double t_err_k(const struct run *x)
{
	return est_tw(est_temp_thermal(&x->t)) - x->d.p.tw;
}

static void report(const char *name, const struct run *x)
{
	printf("%s (div %d): Tw %.2f C (plant %.2f), error %+.2f K, R error %+.2f K, records %u of "
	       "%u ms, blocks %u, derate %.3f\n",
	       name, DRIVE_SPLIT, est_tw(est_temp_thermal(&x->t)), x->d.p.tw, t_err_k(x),
	       r_err_k(x), x->got, x->ms, est_resist_updates(est_temp_resist(&x->t)),
	       est_temp_derate(&x->t));
}

/* Holding 0.5 A, winding +30 K over the start guess: R and T_w from the records. */
ZTEST(sim_temp, test_hold)
{
	static struct run x;

	start(&x, 30.0f, 0.0f, 0.0f);
	x.d.cmd.i_ref.q = 0.5f;
	run(&x, 1.5f, 0.0, 0.0f);
	report("hold 0.5 A, +30 K", &x);
	/* One request per ms, answered within the ms (3 samples, or one window). */
	zassert_true(x.got + 1U >= x.ms, "%u of %u", x.got, x.ms);
	zassert_true(fabs(r_err_k(&x)) < 1.5, "R error %.2f K", r_err_k(&x));
	zassert_true(fabs(t_err_k(&x)) < 2.0, "T error %.2f K", t_err_k(&x));
	zassert_equal(est_temp_derate(&x.t), 1.0);
}

/* 300 rpm on the back-EMF observer after the hold: the q equation keeps R. */
ZTEST(sim_temp, test_speed)
{
	static struct run x;

	start(&x, 30.0f, 0.0f, 0.0f);
	x.d.cmd.i_ref.q = 0.5f;
	run(&x, 0.5f, 0.0, 0.0f);
	run(&x, 0.3f, 300.0 * RPM, 0.2f);
	run(&x, 1.0f, 300.0 * RPM, 0.0f);
	report("300 rpm 0.5 A, +30 K", &x);
	zassert_true(fabs(r_err_k(&x)) < 2.0, "R error %.2f K", r_err_k(&x));
	zassert_true(fabs(t_err_k(&x)) < 2.5, "T error %.2f K", t_err_k(&x));
}

/*
 * Stopped: no records (the request waits), the loss from the status (0);
 * after the restart the records come back. Derating: limit 5 K above the
 * winding, 10 K band, so the factor settles near 0.5.
 */
ZTEST(sim_temp, test_stop_derate)
{
	static struct run x;

	start(&x, 30.0f, T_REF + 35.0f, 10.0f);
	x.d.cmd.i_ref.q = 0.5f;
	run(&x, 0.6f, 0.0, 0.0f);

	unsigned int got = x.got;

	x.d.cmd = (drive_cmd_t){.state = FOC_STATE_STOP};
	run(&x, 0.1f, 0.0, 0.0f);
	zassert_true(x.got <= got + 1U, "records while stopped: %u", x.got - got);

	x.d.cmd = (drive_cmd_t){.state = FOC_STATE_RUN, .i_ref.q = 0.5f};
	run(&x, 0.6f, 0.0, 0.0f);
	report("stop and restart, limit +35 K / 10 K", &x);
	zassert_true(x.got > got + 400U, "%u after the restart", x.got - got);

	double want = (double)(T_REF + 35.0f) - est_tw(est_temp_thermal(&x.t));

	zassert_true(fabs(est_temp_derate(&x.t) - want / 10.0) < 0.01, "derate %.3f, want %.3f",
		     est_temp_derate(&x.t), want / 10.0);
	zassert_true(est_temp_derate(&x.t) > 0.25 && est_temp_derate(&x.t) < 0.75);
}

ZTEST_SUITE(sim_temp, NULL, NULL, NULL, NULL, NULL);
