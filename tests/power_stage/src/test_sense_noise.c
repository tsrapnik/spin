/*
 * SPDX-License-Identifier: MIT
 *
 * Simulated current-sense noise and quantisation (Z2.2): the ps_noise node
 * of app.overlay has the IHM16M1 LSB and noise. With the outputs off the
 * samples are pure sense error: zero mean after offset calibration, the
 * configured spread, and every raw sample on the quantisation grid.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/power_stage.h>
#include <pmsm/power_stage_sim.h>
#include <pmsm/motors/fit1036.h>

#define N_SAMPLES 20000

static const struct device *const ps_noise = DEVICE_DT_GET(DT_NODELABEL(ps_noise));

struct stats {
	double sum, sum2, off_grid;
	float first;
	unsigned int n;
};

static void on_sample(const struct device *dev, const struct power_stage_sample *s, void *user)
{
	ARG_UNUSED(dev);

	struct stats *st = user;
	double lsb = IHM16M1_CURRENT_LSB_MICROAMPS * 1e-6;

	if (st->n == 0U) {
		st->first = s->ia;
	}
	/* Raw samples lie on the grid, so their differences are whole LSBs. */
	double d = ((double)s->ia - (double)st->first) / lsb;

	st->sum += (double)s->ia;
	st->sum2 += (double)s->ia * (double)s->ia;
	st->off_grid = fmax(st->off_grid, fabs(d - round(d)));
	st->n++;
}

ZTEST(sense_noise, test_noise_and_quantisation)
{
	static struct stats st;
	double lsb = IHM16M1_CURRENT_LSB_MICROAMPS * 1e-6;
	double sigma = IHM16M1_CURRENT_NOISE_MICROAMPS * 1e-6;
	double expect = sqrt(sigma * sigma + lsb * lsb / 12.0);

	zassert_true(device_is_ready(ps_noise));
	power_stage_disable(ps_noise);
	/* An offset as on the hardware, removed by the calibration. */
	power_stage_sim_set_offset(ps_noise, 0.05f, -0.03f, 0.01f);
	zassert_ok(power_stage_calibrate_offsets(ps_noise));
	zassert_ok(power_stage_register_cb(ps_noise, on_sample, &st));
	zassert_ok(power_stage_sim_run(ps_noise, N_SAMPLES));
	zassert_ok(power_stage_register_cb(ps_noise, NULL, NULL));

	double mean = st.sum / st.n;
	double sd = sqrt(st.sum2 / st.n - mean * mean);

	zassert_equal(st.n, N_SAMPLES);
	/* Calibration averages 1024 samples: offset error about sigma / 32. */
	zassert_within(mean, 0.0, 4.0 * expect / 32.0, "mean %g", mean);
	zassert_within(sd, expect, 0.03 * expect, "sd %g vs %g", sd, expect);
	/* float samples: a few ULP of 0.05 A, i.e. well below 1e-3 LSB. */
	zassert_true(st.off_grid < 1e-3, "off grid %g", st.off_grid);
}

ZTEST_SUITE(sense_noise, NULL, NULL, NULL, NULL, NULL);
