/*
 * SPDX-License-Identifier: MIT
 *
 * What a wrong resistance costs the drive (docs/PLAN.md, W2.2): the winding
 * 40 K above the controller's value, against a controller with the right
 * value, with and without dead time. The cases of "Sensorless benefit".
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
#define T_RISE 40.0f
/* Resistance the controller should have at T_RISE. */
#define RS_HOT (FIT1036_RW * (1.0f + FIT1036_ALPHA * T_RISE) + FIT1036_R_BRIDGE)

struct variant {
	const char *name;
	bool r_hot;  /* Controller with the hot resistance (R estimate on). */
	bool t_dead; /* Plant with dead time. */
};

static const struct variant variants[] = {
	{"cold R, ideal", false, false},
	{"hot R,  ideal", true, false},
	{"cold R, dead time", false, true},
	{"hot R,  dead time", true, true},
};

/*
 * Winding T_RISE above the temperature of rs, bridge apart. The dead time
 * is scaled by 1 / DRIVE_SPLIT: the split cycle runs the PWM that much
 * faster, which would scale the dead-time voltage vbus t_dead / T_PWM with
 * it; so every scenario sees the 20 kHz one the W2.2 numbers are about.
 */
static struct plant_params hot(struct plant_params p, const struct variant *v)
{
	p.rs = FIT1036_RW;
	p.r_bridge = FIT1036_R_BRIDGE;
	p.alpha = FIT1036_ALPHA;
	p.t_ref = 20.0f;
	p.t_amb = 20.0f + T_RISE;
	p.t_dead = v->t_dead ? FIT1036_T_DEAD / (float)DRIVE_SPLIT : 0.0f;
	return p;
}

static struct foc_cycle_cfg ctrl(struct foc_cycle_cfg c, const struct variant *v)
{
	c.rs = v->r_hot ? RS_HOT : FIT1036_RS;
	return c;
}

/* HFI drive locked at standstill, then torque mode with the rotor speed imposed. */
static void start(struct drive *d, const struct variant *v)
{
	struct plant_params prm = hot(hfi_salient(), v);
	struct foc_cycle_cfg cc = ctrl(hfi_cycle_cfg(), v);

	cc.hfi_k_cross = 9.25f * (float)DEG;
	prm.j = 1e6f;
	drive_init(d, &prm, &cc, &drive_seq_cfg);
	d->manual = true;
	d->i_noise = 2e-3f;
	d->p.theta_e = 0.4;
	d->cmd = (struct foc_cmd){.state = FOC_STATE_RUN};
	drive_run(d, 0.05f);
}

/* Imposed speed from the present one to wm in time t. */
static double ramp(struct drive *d, double wm, float t)
{
	unsigned int n = (unsigned int)((double)t / d->p.ts + 0.5);
	double w0 = d->p.wm, m = 0.0;

	for (unsigned int k = 1; k <= n; k++) {
		d->p.wm = w0 + (wm - w0) * (double)k / (double)n;
		drive_cycle(d);
		m = fmax(m, fabs(drive_angle_err(d)));
	}
	return m;
}

struct mean {
	double err, e_mag, w;
};

static struct mean average(struct drive *d, float t)
{
	unsigned int n = (unsigned int)((double)t / d->p.ts + 0.5);
	struct mean m = {0};

	for (unsigned int k = 0; k < n; k++) {
		drive_cycle(d);
		m.err += drive_angle_err(d) / n;
		m.e_mag += (double)d->st.e_mag / n;
		m.w += (double)d->st.omega_f / n;
	}
	return m;
}

/* Case 1: the false EMF at standstill, and a stop by hand from speed, at 1 A. */
ZTEST(sim_hot_motor, test_schedule_under_load)
{
	for (size_t k = 0; k < ARRAY_SIZE(variants); k++) {
		struct drive d;

		start(&d, &variants[k]);
		d.cmd.i_ref.q = 1.0f;
		drive_run(&d, 0.1f);

		struct mean m = average(&d, 0.1f);
		double w_false = m.e_mag / (double)FIT1036_PSI;
		float w_hold = d.c.hfi_w;

		ramp(&d, 300.0 * RPM, 0.3f);
		drive_run(&d, 0.1f);
		zassert_equal(d.c.hfi_w, 0.0f);

		double stop = ramp(&d, 0.0, 0.01f);

		stop = fmax(stop, ramp(&d, 0.0, 0.1f));
		printf("%-18s hold 1 A: |e|/psi %5.1f rad/s el, hf_w %.2f; stop from 300 rpm in "
		       "10 ms: max err %.2f deg, hf_w %.2f\n",
		       variants[k].name, w_false, (double)w_hold, stop / DEG, (double)d.c.hfi_w);
		/* The false EMF stays far below the blend: the angle source does not change. */
		zassert_equal(w_hold, 1.0f);
		zassert_equal(d.c.hfi_w, 1.0f);
		zassert_true(w_false < 0.5 * (double)d.c.hfi_w_lo, "false speed %f", w_false);
		zassert_true(stop < 10.0 * DEG, "stop err %f deg", stop / DEG);
	}
}

/* Case 2 and the i_d = 0 reference: steady angle error on the EMF. */
ZTEST(sim_hot_motor, test_emf_angle)
{
	static const struct foc_dq i[] = {{0.0f, 0.3f}, {0.0f, 1.0f}, {0.5f, 0.3f}, {-0.5f, 0.3f}};

	for (size_t n = 0; n < ARRAY_SIZE(i); n++) {
		for (size_t k = 0; k < ARRAY_SIZE(variants); k++) {
			struct drive d;

			start(&d, &variants[k]);
			ramp(&d, 300.0 * RPM, 0.3f);
			d.cmd.i_ref = i[n];
			drive_run(&d, 0.2f);

			struct mean m = average(&d, 0.2f);

			printf("%-18s 300 rpm, id %+.1f iq %.1f A: err %+.2f deg, omega %+.2f %%, "
			       "|e|/psi %+.2f %%\n",
			       variants[k].name, (double)i[n].d, (double)i[n].q, m.err / DEG,
			       (m.w / (d.p.wm * d.p.pp) - 1.0) * 100.0,
			       (m.e_mag / (double)FIT1036_PSI / (d.p.wm * d.p.pp) - 1.0) * 100.0);
			/* R never shifts the PLL speed; with i_d = 0 not the angle either. */
			zassert_within(m.w / (d.p.wm * d.p.pp), 1.0, 1e-3);
			zassert_true(fabs(m.err) < (i[n].d == 0.0f ? 1.5 : 6.0) * DEG, "err %f deg",
				     m.err / DEG);
		}
	}
}

/* Case 3: I/f start without injection, over friction and start angle. */
ZTEST(sim_hot_motor, test_if_handover)
{
	static const double fric[] = {0.002, 0.03, 0.06};

	for (size_t f = 0; f < ARRAY_SIZE(fric); f++) {
		for (size_t k = 0; k < ARRAY_SIZE(variants); k++) {
			struct plant_params prm = hot(sim_motor, &variants[k]);
			struct foc_cycle_cfg cc = ctrl(drive_cycle_cfg, &variants[k]);
			double err = 0.0, t_max = 0.0;
			int ok = 0;

			for (int a = 0; a < 8; a++) {
				struct drive d;

				drive_init(&d, &prm, &cc, &drive_seq_cfg);
				d.i_noise = 2e-3f;
				d.p.theta_e = (a - 3.9) * PLANT_PI / 4.0;
				d.p.t_fric = fric[f];
				foc_seq_start(&d.s, 60.0f);

				double t = drive_until(&d, FOC_STATE_RUN, 1.0f);

				if (t < 0.0) {
					continue;
				}
				t_max = fmax(t_max, t);
				for (int c = 0; c < 10000; c++) {
					drive_cycle(&d);
					err = fmax(err, fabs(drive_angle_err(&d)));
				}
				ok += (fabs(d.p.wm - 60.0) < 3.0) ? 1 : 0;
			}
			printf("%-18s I/f start, friction %.0f mNm: %d/8 ok, RUN after %.0f ms, "
			       "max err after handover %.1f deg\n",
			       variants[k].name, fric[f] * 1e3, ok, t_max * 1e3, err / DEG);
			zassert_equal(ok, 8);
			zassert_true(err < 20.0 * DEG, "err %f deg", err / DEG);
		}
	}
}

/* Case 4: current step 0 to 0.8 A at standstill, clamped. */
ZTEST(sim_hot_motor, test_current_step)
{
	for (size_t k = 0; k < ARRAY_SIZE(variants); k++) {
		struct drive d;
		double t90 = -1.0, peak = 0.0;

		start(&d, &variants[k]);
		d.i_noise = 0.0f;
		d.cmd.i_ref.q = 0.8f;
		for (int c = 0; c < 400; c++) {
			drive_cycle(&d);
			double iq = (double)d.st.i.q;

			if (t90 < 0.0 && iq >= 0.72) {
				t90 = c * d.p.ts;
			}
			peak = fmax(peak, iq);
		}
		printf("%-18s 0.8 A step: t90 %.2f ms, overshoot %.1f %%\n", variants[k].name,
		       t90 * 1e3, (peak / 0.8 - 1.0) * 100.0);
		zassert_true(t90 > 0.0 && t90 < 1e-3, "t90 %f ms", t90 * 1e3);
		zassert_true(peak < 1.02 * 0.8, "peak %f A", peak);
	}
}

ZTEST_SUITE(sim_hot_motor, NULL, NULL, NULL, NULL, NULL);
