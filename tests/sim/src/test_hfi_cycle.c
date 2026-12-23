/*
 * SPDX-License-Identifier: MIT
 *
 * foc_cycle with HF injection on the salient, noisy FIT1036 plant: lock at
 * standstill, angle under load (cross-saturation), torque mode through the
 * blend region and through zero, and the v1 start with injection configured.
 * The commands are written directly (no sequencer) except in the v1 start.
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"
#include "hfi_cfg.h"

#define DEG HFI_DEG

/* Salient plant with sense noise, rotor at th0 (el), command RUN with i_ref. */
static void start(struct drive *d, const struct plant_params *prm, double th0, float id, float iq)
{
	drive_cc_t cc = hfi_cycle_cfg();

	drive_init(d, prm, &cc, &drive_seq_cfg);
	d->manual = true;
	d->i_noise = 2e-3f;
	d->p.theta_e = th0;
	d->cmd = (drive_cmd_t){.state = FOC_STATE_RUN, .i_ref = {.d = id, .q = iq}};
}

/* Mean angle error over \p t: a single sample carries the HF noise (+-2 deg). */
static double mean_err(struct drive *d, float t)
{
	unsigned int n = (unsigned int)(t / (float)d->p.ts + 0.5f);
	double m = 0.0;

	for (unsigned int k = 0; k < n; k++) {
		drive_cycle(d);
		m += drive_angle_err(d);
	}
	return m / n;
}

static double max_err(struct drive *d, float t)
{
	unsigned int n = (unsigned int)(t / (float)d->p.ts + 0.5f);
	double m = 0.0;

	for (unsigned int k = 0; k < n; k++) {
		drive_cycle(d);
		m = fmax(m, fabs(drive_angle_err(d)));
	}
	return m;
}

ZTEST(sim_hfi, test_lock_at_standstill)
{
	const double th0[] = {0.7, -1.2, 2.5, -2.9};
	struct plant_params prm = hfi_salient();

	for (size_t k = 0; k < ARRAY_SIZE(th0); k++) {
		struct drive d;
		/* Within +-90 deg of the PLL start (0) the lock is on d, else on -d. */
		double want = (fabs(th0[k]) < PLANT_PI / 2.0) ? 0.0 : PLANT_PI;

		start(&d, &prm, th0[k], 0.0f, 0.0f);
		d.p.t_fric = 0.005;
		drive_run(&d, 0.1f);

		double e = fabs(drive_angle_err(&d));
		double tail = max_err(&d, 0.05f);

		printf("lock th0 %+.0f deg: err %.2f deg, tail max %.2f deg, rotor moved %.2f deg, "
		       "level %.2f w %.2f\n",
		       th0[k] / DEG, e / DEG, fmin(tail, fabs(tail - PLANT_PI)) / DEG,
		       fabs(d.p.theta_e - th0[k]) / DEG, (double)d.c.hfi_level, (double)d.c.hfi_w);
		zassert_within(e, want, 2.0 * DEG, "th0 %f: err %f deg", th0[k], e / DEG);
		zassert_equal(d.c.hfi_level, 1.0f);
		zassert_equal(d.c.hfi_w, 1.0f);
		zassert_true(fabs(d.p.theta_e - th0[k]) < 2.0 * DEG);
	}
}

/* Rotor clamped (huge inertia): the HF axis moves with i_q by cross-saturation. */
ZTEST(sim_hfi, test_angle_under_load)
{
	struct plant_params prm = hfi_salient();
	const float iq[] = {0.4f, 0.8f, -0.8f};

	prm.j = 1.0f;
	for (size_t k = 0; k < ARRAY_SIZE(iq); k++) {
		struct drive d;

		start(&d, &prm, 0.4, 0.0f, 0.0f);
		drive_run(&d, 0.05f);
		d.cmd.i_ref.q = iq[k];
		drive_run(&d, 0.1f);

		double e = drive_angle_err(&d);

		printf("clamped, iq %+.1f A: angle err %+.2f deg, iq meas %+.3f A\n", (double)iq[k],
		       e / DEG, (double)d.st.i.q);
		zassert_true(fabs(e) < 10.0 * DEG, "iq %f: err %f deg", (double)iq[k], e / DEG);
		zassert_within((double)d.st.i.q, (double)iq[k], 0.05);
	}
}

/* As above with the cross-saturation correction (9.25 deg el per A, LOG.md, HFI improvement). */
ZTEST(sim_hfi, test_angle_under_load_corrected)
{
	struct plant_params prm = hfi_salient();
	const float iq[] = {0.4f, 0.8f, -0.8f};
	drive_cc_t cc = hfi_cycle_cfg();

	cc.hfi_k_cross = 9.25f * (float)DEG;
	prm.j = 1.0f;
	for (size_t k = 0; k < ARRAY_SIZE(iq); k++) {
		struct drive d;

		drive_init(&d, &prm, &cc, &drive_seq_cfg);
		d.manual = true;
		d.i_noise = 2e-3f;
		d.p.theta_e = 0.4;
		d.cmd = (drive_cmd_t){.state = FOC_STATE_RUN};
		drive_run(&d, 0.05f);
		d.cmd.i_ref.q = iq[k];
		drive_run(&d, 0.1f);

		double e = drive_angle_err(&d);

		printf("clamped, corrected, iq %+.1f A: angle err %+.2f deg\n", (double)iq[k],
		       e / DEG);
		zassert_true(fabs(e) < 1.5 * DEG, "iq %f: err %f deg", (double)iq[k], e / DEG);
	}
}

/*
 * HF angle map: on a plant without any axis offset, a map term shifts the
 * lock by minus the map at the rotor angle (the map is subtracted).
 */
ZTEST(sim_hfi, test_angle_map_shifts_lock)
{
	struct plant_params prm = hfi_salient();
	const double th0[] = {0.4, -1.0, 1.3};
	drive_cc_t cc = hfi_cycle_cfg();

	cc.hfi_offset = 2.0f * (float)DEG;
	cc.hfi_map[0] = (drive_harm_t){.n = 2U, .a = 0.1f, .b = -0.05f};
	prm.j = 1.0f;
	for (size_t k = 0; k < ARRAY_SIZE(th0); k++) {
		struct drive d;

		drive_init(&d, &prm, &cc, &drive_seq_cfg);
		d.manual = true;
		d.i_noise = 2e-3f;
		d.p.theta_e = th0[k];
		d.cmd = (drive_cmd_t){.state = FOC_STATE_RUN};
		drive_run(&d, 0.08f);

		double e = mean_err(&d, 0.02f);
		/* The map is read at the injection axis, i.e. the estimate th0 + e. */
		double th = th0[k] + e;
		double want = -(2.0 * DEG + 0.1 * cos(2.0 * th) - 0.05 * sin(2.0 * th));

		printf("map, th0 %+.2f: angle err %+.2f deg, want %+.2f deg\n", th0[k], e / DEG,
		       want / DEG);
		zassert_within(e, want, DRIVE_HF_TOL(0.7 * DEG), "th0 %f: err %f deg", th0[k],
			       e / DEG);
	}
}

/*
 * Torque mode: a small i_q accelerates the free rotor from standstill through
 * the blend region to well above hfi_w_off, then the opposite i_q brings it
 * back through zero to the same speed in reverse.
 */
ZTEST(sim_hfi, test_torque_through_blend_and_zero)
{
	struct plant_params prm = hfi_salient();
	struct drive d;
	const double w_turn = 600.0; /* rad/s el */
	const float iq = 0.03f;
	double err_max = 0.0, err_hf = 0.0, err_blend = 0.0, err_emf = 0.0;
	bool saw_off = false, saw_reverse = false;
	int phase = 0;

	start(&d, &prm, 0.3, 0.0f, 0.0f);
	d.p.t_fric = 0.001;
	drive_run(&d, 0.05f);
	d.cmd.i_ref.q = iq;
	for (int k = 0; k < DRIVE_CYCLES(40000) && phase < 3; k++) {
		drive_cycle(&d);

		double w = d.p.wm * (double)prm.pole_pairs;
		double e = fabs(drive_angle_err(&d));
		float hw = d.c.hfi_w;

		err_max = fmax(err_max, e);
		if (hw >= 1.0f) {
			err_hf = fmax(err_hf, e);
		} else if (hw > 0.0f) {
			err_blend = fmax(err_blend, e);
		} else {
			err_emf = fmax(err_emf, e);
		}
		if (d.c.hfi_level == 0.0f) {
			saw_off = true;
		}
		if (phase == 0 && w > w_turn) {
			d.cmd.i_ref.q = -iq;
			phase = 1;
		} else if (phase == 1 && w < 0.0) {
			saw_reverse = true;
			phase = 2;
		} else if (phase == 2 && w < -w_turn) {
			phase = 3;
		}
	}
	printf("torque mode: phase %d, max angle err %.2f deg (HF %.2f, blend %.2f, EMF %.2f), "
	       "level %.2f\n",
	       phase, err_max / DEG, err_hf / DEG, err_blend / DEG, err_emf / DEG,
	       (double)d.c.hfi_level);
	zassert_equal(phase, 3, "did not reach -w_turn");
	zassert_true(saw_off && saw_reverse);
	zassert_true(err_max < 10.0 * DEG, "max err %f deg", err_max / DEG);
}

/* Injection configured, v1 start: ALIGN, IF, handover above hfi_w_off, no injection. */
ZTEST(sim_hfi, test_v1_start_with_hfi_configured)
{
	struct plant_params prm = hfi_salient();
	drive_cc_t cc = hfi_cycle_cfg();
	struct drive d;

	drive_init(&d, &prm, &cc, &drive_seq_cfg);
	d.p.t_fric = 0.002;
	drive_start(&d, 60.0f);
	zassert_true(drive_until(&d, FOC_STATE_RUN, 1.0f) > 0.0);
	drive_run(&d, 0.5f);
	zassert_within(d.p.wm, 60.0, 3.0, "wm %f", d.p.wm);
	zassert_true(fabs(drive_angle_err(&d)) < 10.0 * DEG);
	zassert_equal(d.c.hfi_level, 0.0f);
}

ZTEST_SUITE(sim_hfi, NULL, NULL, NULL, NULL, NULL);
