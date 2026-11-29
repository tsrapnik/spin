/*
 * SPDX-License-Identifier: MIT
 *
 * Speed feedback under current-sense noise (hardware, M5.4: motor status
 * snapshots of the PLL speed spread by about +-10 % at 400 rpm while the EMF
 * stayed steady). The PLL output carries Kp times the angle-error noise every
 * cycle; the 1 kHz speed loop samples one cycle in twenty and aliases it into
 * its current reference. foc_status.omega_f averages it per cycle over 60
 * degrees electrical, which also cancels the 6 x f_e ripple from back-EMF
 * harmonics (the larger part on hardware, see test_emf_harmonics).
 */

#include <math.h>
#include <zephyr/ztest.h>

#include "drive.h"
#include "sim.h"

#define W_RUN   42.0f /* rad/s mechanical, 400 rpm */
#define I_NOISE 0.01f /* A rms per phase */
#define T_SET   1.0f  /* s to settle in RUN */
#define T_MEAS  0.5f  /* s measured */

struct spread {
	double pll, filt, true_w, iq; /* Standard deviations at the 1 kHz steps. */
};

static double sd(double sum, double sum2, unsigned int n)
{
	double m = sum / n;

	return sqrt(fmax(sum2 / n - m * m, 0.0));
}

static struct spread run_on(const struct plant_params *prm, float bw_omega_hz, float avg_angle,
			    float i_noise)
{
	struct foc_cycle_cfg cc = drive_cycle_cfg;
	struct drive d;
	double s[4] = {0}, s2[4] = {0};
	unsigned int n = 0;

	cc.bw_omega_hz = bw_omega_hz;
	cc.omega_avg_angle = avg_angle;
	drive_init(&d, prm, &cc, &drive_seq_cfg);
	d.i_noise = i_noise;
	foc_seq_start(&d.s, W_RUN);
	zassert_true(drive_until(&d, FOC_STATE_RUN, 1.0f) > 0.0);
	drive_run(&d, T_SET);

	unsigned int cycles = (unsigned int)(T_MEAS / (float)d.p.ts + 0.5f);

	for (unsigned int k = 0; k < cycles; k++) {
		drive_cycle(&d);
		zassert_true(d.pwm, "faults %x", d.st.faults);
		if (d.k % d.div != 0U) {
			continue;
		}
		/* What the sequencer sees at its next step. */
		double x[4] = {d.st.omega / sim_motor.pole_pairs,
			       d.st.omega_f / sim_motor.pole_pairs, d.p.wm, d.cmd.i_ref.q};

		for (int j = 0; j < 4; j++) {
			s[j] += x[j];
			s2[j] += x[j] * x[j];
		}
		n++;
	}
	return (struct spread){sd(s[0], s2[0], n), sd(s[1], s2[1], n), sd(s[2], s2[2], n),
			       sd(s[3], s2[3], n)};
}

ZTEST(sim_speed_noise, test_filtered_feedback)
{
	struct spread raw = run_on(&sim_motor, 0.0f, 0.0f, I_NOISE);
	struct spread filt = run_on(&sim_motor, drive_cycle_cfg.bw_omega_hz,
				    drive_cycle_cfg.omega_avg_angle, I_NOISE);

	TC_PRINT("sd at 400 rpm, %d mA noise: pll / filtered / true rad/s, iq ref A\n",
		 (int)(I_NOISE * 1000.0f));
	TC_PRINT("  no filter: %.3f / %.3f / %.3f, %.4f\n", raw.pll, raw.filt, raw.true_w, raw.iq);
	TC_PRINT("  default:   %.3f / %.3f / %.3f, %.4f\n", filt.pll, filt.filt, filt.true_w,
		 filt.iq);

	/* Default (60 deg average): 1.55 -> 0.14 rad/s fed back, 0.64 -> 0.08 true, 19 -> 1.7 mA.
	 */
	zassert_true(filt.filt < 0.25 * raw.pll, "feedback %f vs %f", filt.filt, raw.pll);
	zassert_true(filt.true_w < 0.3 * raw.true_w, "speed %f vs %f", filt.true_w, raw.true_w);
	zassert_true(filt.iq < 0.3 * raw.iq, "iq %f vs %f", filt.iq, raw.iq);
}

/*
 * Back-EMF 5th/7th harmonics, sized like the FIT1036 on hardware (M5.4
 * trace: PLL speed ripple at 6 x f_e of about 65 rpm amplitude at 400 rpm,
 * EMF magnitude ripple about 2 %). The observer assumes a sinusoidal EMF, so
 * the estimated angle wobbles at 6 x f_e; a 60 degree average cancels it.
 */
ZTEST(sim_speed_noise, test_emf_harmonics)
{
	struct plant_params m = sim_motor;

	m.psi5 = 0.002f * sim_motor.psi;
	m.psi7 = 0.003f * sim_motor.psi;

	struct spread lp = run_on(&m, 300.0f, 0.0f, 0.0f);
	struct spread avg =
		run_on(&m, drive_cycle_cfg.bw_omega_hz, drive_cycle_cfg.omega_avg_angle, 0.0f);

	TC_PRINT("sd at 400 rpm with EMF harmonics: pll / fed back / true rad/s, iq ref A\n");
	TC_PRINT("  300 Hz low-pass: %.3f / %.3f / %.3f, %.4f\n", lp.pll, lp.filt, lp.true_w,
		 lp.iq);
	TC_PRINT("  default:         %.3f / %.3f / %.3f, %.4f\n", avg.pll, avg.filt, avg.true_w,
		 avg.iq);

	/* Measured: 2.8 -> 0.002 rad/s fed back, 0.21 -> 0.08 true, 34 -> 0 mA. */
	zassert_true(avg.filt < 0.01 * lp.filt, "fed back %f vs %f", avg.filt, lp.filt);
	zassert_true(avg.true_w < 0.5 * lp.true_w, "speed %f vs %f", avg.true_w, lp.true_w);
	zassert_true(avg.iq < 0.01 * lp.iq, "iq %f vs %f", avg.iq, lp.iq);
}

ZTEST_SUITE(sim_speed_noise, NULL, NULL, NULL, NULL, NULL);
