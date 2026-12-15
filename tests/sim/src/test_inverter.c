/*
 * SPDX-License-Identifier: MIT
 *
 * Plant with a non-ideal inverter and a warm winding: dead time per leg with
 * ripple, bridge resistance apart from the winding, R(T) and the thermal node.
 */

#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>
#include <pmsm/plant.h>
#include <pmsm/motors/fit1036.h>

#define VBUS    24.0f
#define TS      50e-6f
#define J_STIFF 1e6f

/* Locked rotor, winding and bridge apart, measured dead time. */
static const struct plant_params base = {
	.rs = FIT1036_RW,
	.r_bridge = FIT1036_R_BRIDGE,
	.ls = FIT1036_LS,
	.psi = FIT1036_PSI,
	.pole_pairs = FIT1036_PP,
	.j = J_STIFF,
	.vbus = VBUS,
	.t_dead = FIT1036_T_DEAD,
	.ts = TS,
	.duty_delay = 0U,
	.substeps = 8U,
};

static void init(struct plant *p, const struct plant_params *prm)
{
	zassert_equal(plant_init(p, prm), 0);
}

static struct plant_abc duty_for(float valpha, float vbeta)
{
	return PLANT_ABC(foc_svpwm((struct foc_ab){.alpha = valpha, .beta = vbeta}, VBUS, 1.0f));
}

ZTEST(inverter, test_init_rejects_bad_params)
{
	const float bad[] = {NAN, INFINITY, -1.0f};
	struct plant p;

	for (size_t k = 0; k < ARRAY_SIZE(bad); k++) {
		struct plant_params v[] = {base, base, base, base, base, base};

		v[0].r_bridge = bad[k];
		v[1].t_dead = bad[k];
		v[2].i_dead = bad[k];
		v[3].alpha = bad[k];
		v[4].c_th = bad[k];
		v[5].r_th = bad[k];
		for (size_t i = 0; i < ARRAY_SIZE(v); i++) {
			zassert_equal(plant_init(&p, &v[i]), -1, "value %zu field %zu", k, i);
		}
	}

	struct plant_params prm = base;

	prm.t_dead = 0.11f * TS;
	zassert_equal(plant_init(&p, &prm), -1);
	prm = base;
	prm.t_amb = NAN;
	zassert_equal(plant_init(&p, &prm), -1);
	prm = base;
	prm.t_ref = INFINITY;
	zassert_equal(plant_init(&p, &prm), -1);
}

/*
 * The bench measurement of M5.2 (docs/LOG.md): 12.1 V, duties 50/47/53 %.
 * Measured 0.13 A through V and W, nothing in U, 0.495 V from V to W at the
 * motor. A consistency check: the 0.6 ohm of the bridge came from the same
 * measurement, the dead time from the scope.
 */
ZTEST(inverter, test_bench_dead_time)
{
	struct plant_params prm = base;
	struct plant p;

	prm.vbus = 12.1f;
	init(&p, &prm);
	for (int k = 0; k < 400; k++) {
		plant_step(&p, (struct plant_abc){.a = 0.50f, .b = 0.47f, .c = 0.53f});
	}

	struct plant_sample s = plant_sample(&p);
	double v_wv = (double)(s.ic - s.ib) * plant_rw(&p);

	printf("M5.2: ia %.4f ib %.4f ic %.4f A, V-W %.3f V\n", (double)s.ia, (double)s.ib,
	       (double)s.ic, v_wv);
	zassert_within((double)s.ic, 0.13, 0.005);
	zassert_within((double)s.ib, -0.13, 0.005);
	zassert_within((double)s.ia, 0.0, 0.002);
	zassert_within(v_wv, 0.495, 0.01);
}

/* Every loaded leg loses sgn(i) vbus t_dead / ts: 4/3 of that along alpha. */
ZTEST(inverter, test_dead_time_voltage)
{
	const double v_dt = (double)VBUS * (double)FIT1036_T_DEAD / (double)TS;

	for (int sgn = -1; sgn <= 1; sgn += 2) {
		struct plant p;

		init(&p, &base);
		for (int k = 0; k < 400; k++) {
			plant_step(&p, duty_for(1.3f * (float)sgn, 0.0f));
		}

		double lost = 1.3 * sgn - (double)p.va.alpha;

		zassert_within(lost, sgn * 4.0 / 3.0 * v_dt, 1e-4, "lost %f V", lost);
		zassert_within((double)p.va.beta, 0.0, 1e-4);
		/* What is left drives the current through winding and bridge. */
		zassert_within(p.id, (double)p.va.alpha / (double)FIT1036_RS, 2e-3, "id %f", p.id);
	}
}

/* Without dead time to speak of, switching and averaging agree at the samples. */
ZTEST(inverter, test_switched_matches_averaged)
{
	struct plant_params prm = base;
	struct plant sw, av;

	prm.j = FIT1036_J;
	prm.t_dead = 1e-15f;
	init(&sw, &prm);
	prm.t_dead = 0.0f;
	init(&av, &prm);
	for (int k = 0; k < 2000; k++) {
		float a = 0.02f * (float)k;
		struct plant_abc d = duty_for(2.0f * cosf(a), 2.0f * sinf(a));

		plant_step(&sw, d);
		plant_step(&av, d);
		zassert_within(sw.id, av.id, 2e-3, "k %d id %f %f", k, sw.id, av.id);
		zassert_within(sw.iq, av.iq, 2e-3, "k %d iq %f %f", k, sw.iq, av.iq);
	}
	zassert_within(sw.wm, av.wm, 0.01 * fabs(av.wm) + 1e-3, "wm %f %f", sw.wm, av.wm);
}

/*
 * Mean alpha voltage lost with a DC current i0 and a square-wave injection of
 * one sign per period, as the HFI. Locked rotor, the DC part is held by a
 * slow correction of the mean voltage.
 */
static double lost_with_hf(double i0, float vh)
{
	struct plant p;
	double v = i0 * (double)FIT1036_RS;
	double lost = 0.0;

	init(&p, &base);
	p.id = i0;
	for (int k = 0; k < 4000; k++) {
		double i1 = p.id;
		double cmd[2] = {v + (double)vh, v - (double)vh};

		for (int n = 0; n < 2; n++) {
			plant_step(&p, duty_for((float)cmd[n], 0.0f));
			if (k >= 3000) {
				lost += (cmd[n] - (double)p.va.alpha) / 2000.0;
			}
		}
		/* Start and middle of the pair: the mean current. */
		v += 0.2 *
		     (i0 - 0.5 * (i1 + p.id) - 0.5 * (double)vh * (double)TS / (double)FIT1036_LS);
	}
	return lost;
}

/*
 * HF ripple: near zero current the two edges of a leg see opposite signs and
 * the error cancels; past the ripple it is the full dead-time voltage.
 */
ZTEST(inverter, test_ripple_linearises_dead_time)
{
	const double full = 4.0 / 3.0 * (double)VBUS * (double)FIT1036_T_DEAD / (double)TS;
	double none = lost_with_hf(0.02, 0.0f);
	double small = lost_with_hf(0.005, 1.5f);
	double large = lost_with_hf(0.5, 1.5f);

	printf("dead-time voltage: full %.4f, 20 mA no ripple %.4f, 5 mA with HF %.4f, "
	       "0.5 A with HF %.4f V\n",
	       full, none, small, large);
	zassert_within(none, full, 0.02 * full);
	zassert_true(fabs(small) < 0.3 * full);
	zassert_within(large, full, 0.02 * full);
}

/* A pulse shorter than the dead time vanishes; saturated and NaN duties stay finite. */
ZTEST(inverter, test_extreme_duties)
{
	struct plant_params prm = base;
	struct plant p;

	init(&p, &prm);
	p.id = 0.5; /* out of leg a at theta = 0 */
	plant_step(&p, (struct plant_abc){.a = 0.002f, .b = 0.0f, .c = 0.0f});
	zassert_within((double)p.va.alpha, 0.0, 1e-9, "the 100 ns pulse is eaten");

	init(&p, &prm);
	plant_step(&p, (struct plant_abc){.a = 7.0f, .b = -1.0f, .c = NAN});
	zassert_within((double)p.va.alpha, 2.0 / 3.0 * (double)VBUS, 1e-5);
	plant_step(&p, (struct plant_abc){.a = 1.0f, .b = 1.0f, .c = 1.0f});
	zassert_within((double)p.va.alpha, 0.0, 1e-6);
	zassert_true(isfinite(p.id) && isfinite(p.iq) && isfinite(p.wm));
}

/* Only the winding follows the temperature, the bridge does not. */
ZTEST(inverter, test_resistance_of_temperature)
{
	struct plant_params prm = base;
	struct plant p;

	prm.t_dead = 0.0f;
	prm.alpha = FIT1036_ALPHA;
	prm.t_ref = 20.0f;
	prm.t_amb = 20.0f;
	init(&p, &prm);
	zassert_within(plant_rw(&p), (double)FIT1036_RW, 1e-12);

	p.tw = 60.0;

	double rw = (double)FIT1036_RW * (1.0 + 40.0 * (double)FIT1036_ALPHA);

	zassert_within(plant_rw(&p), rw, 1e-9);
	for (int k = 0; k < 400; k++) {
		plant_step(&p, duty_for(1.0f, 0.0f));
	}
	zassert_within(p.id, (double)p.va.alpha / (rw + (double)FIT1036_R_BRIDGE), 1e-6);
	zassert_equal(p.tw, 60.0, "c_th = 0: the temperature stays as set");
}

/*
 * Thermal node at constant voltage (time constant shortened to 50 ms): settles
 * where the copper loss at that temperature flows out through r_th, then cools
 * with r_th c_th when the bridge is off.
 */
ZTEST(inverter, test_thermal_node)
{
	struct plant_params prm = base;
	struct plant p;

	prm.t_dead = 0.0f;
	prm.alpha = FIT1036_ALPHA;
	prm.t_ref = 20.0f;
	prm.t_amb = 25.0f;
	prm.r_th = 10.0f;
	prm.c_th = 5e-3f;
	init(&p, &prm);
	zassert_equal(p.tw, 25.0);
	for (int k = 0; k < 20000; k++) {
		plant_step(&p, duty_for(2.5f, 0.0f));
	}

	double rise = 10.0 * 1.5 * plant_rw(&p) * (p.id * p.id + p.iq * p.iq);

	printf("thermal node: %.2f K above ambient at %.3f A\n", p.tw - 25.0, p.id);
	zassert_true(rise > 20.0);
	zassert_within(p.tw - 25.0, rise, 1e-3 * rise);

	double t0 = p.tw - 25.0;

	for (int k = 0; k < 1000; k++) { /* 50 ms: one time constant */
		plant_coast(&p);
	}
	zassert_within(p.tw - 25.0, t0 * exp(-1.0), 2e-3 * t0);
}

ZTEST_SUITE(inverter, NULL, NULL, NULL, NULL, NULL);
