/*
 * SPDX-License-Identifier: MIT
 *
 * Speed feedback under current-sense noise (hardware, M5.4: motor status
 * snapshots of the PLL speed spread by about +-10 % at 400 rpm while the EMF
 * stayed steady). The PLL output carries Kp times the angle-error noise every
 * cycle; the 1 kHz speed loop samples one cycle in twenty and aliases it into
 * its current reference. foc_status.omega_f low-passes it per cycle.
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

static struct spread run(float bw_omega_hz)
{
	struct foc_cycle_cfg cc = drive_cycle_cfg;
	struct drive d;
	double s[4] = {0}, s2[4] = {0};
	unsigned int n = 0;

	cc.bw_omega_hz = bw_omega_hz;
	drive_init(&d, &sim_motor, &cc, &drive_seq_cfg);
	d.i_noise = I_NOISE;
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
	struct spread raw = run(0.0f);
	struct spread filt = run(drive_cycle_cfg.bw_omega_hz);

	TC_PRINT("sd at 400 rpm, %d mA noise: pll / filtered / true rad/s, iq ref A\n",
		 (int)(I_NOISE * 1000.0f));
	TC_PRINT("  no filter: %.3f / %.3f / %.3f, %.4f\n", raw.pll, raw.filt, raw.true_w, raw.iq);
	TC_PRINT("  %d Hz:    %.3f / %.3f / %.3f, %.4f\n", (int)drive_cycle_cfg.bw_omega_hz,
		 filt.pll, filt.filt, filt.true_w, filt.iq);

	/* At 300 Hz: 1.55 -> 0.29 rad/s fed back, 0.64 -> 0.12 rad/s true, 19 -> 3.7 mA. */
	zassert_true(filt.filt < 0.25 * raw.pll, "feedback %f vs %f", filt.filt, raw.pll);
	zassert_true(filt.true_w < 0.3 * raw.true_w, "speed %f vs %f", filt.true_w, raw.true_w);
	zassert_true(filt.iq < 0.3 * raw.iq, "iq %f vs %f", filt.iq, raw.iq);
}

ZTEST_SUITE(sim_speed_noise, NULL, NULL, NULL, NULL, NULL);
