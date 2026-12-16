/*
 * SPDX-License-Identifier: MIT
 *
 * Plant with saturation saliency (Z2.1): flux/current inversion, incremental
 * vs apparent inductance against the FIT1036 measurement, the square-wave HF
 * response against the analytic small-signal model, polarity contrast,
 * cross-saturation axis shift, and a conservative torque.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>
#include <pmsm/plant.h>
#include <pmsm/motors/fit1036.h>

#define VBUS    24.0f
#define TS      50e-6f
#define VH      2.0f
#define J_STIFF 1e6f
#define HF_N    40
#define DEG     (PLANT_PI / 180.0)

static const struct plant_params salient = {
	.rs = FIT1036_RS,
	.ls = FIT1036_LS,
	.ld = FIT1036_LD,
	.lq = FIT1036_LQ,
	.dsat = FIT1036_DSAT,
	.cross = FIT1036_CROSS,
	.psi = FIT1036_PSI,
	.pole_pairs = FIT1036_PP,
	.j = J_STIFF,
	.vbus = VBUS,
	.ts = TS,
	/* The voltage of a step acts in that step: sample pairs need no shift. */
	.duty_delay = 0U,
	.substeps = 8U,
};

static void init(struct plant *p, const struct plant_params *prm)
{
	zassert_equal(plant_init(p, prm), 0);
}

static struct foc_ab sample_ab(const struct plant *p)
{
	struct plant_sample s = plant_sample(p);

	return foc_clarke((struct foc_abc){.a = s.ia, .b = s.ib, .c = s.ic});
}

/*
 * Mean HF step along and across the axis th_h (stationary frame) for a
 * square wave +-VH, rotor locked at th_r, DC bias (id0, iq0) held by R i.
 */
static void hf_step(double th_r, double th_h, double id0, double iq0, double *par, double *perp)
{
	struct plant p;
	double r = (double)FIT1036_RS;
	double c = cos(th_r);
	double s = sin(th_r);
	double va = r * (id0 * c - iq0 * s);
	double vb = r * (id0 * s + iq0 * c);
	double sa = 0.0;
	double sb = 0.0;

	init(&p, &salient);
	p.theta_e = th_r;
	p.id = id0;
	p.iq = iq0;

	struct foc_ab prev = sample_ab(&p);

	for (int k = 0; k < HF_N + 2; k++) {
		double sg = (k & 1) ? -1.0 : 1.0;
		/* Half amplitude first, so the ripple is centred on the bias. */
		double u = (k == 0) ? 0.5 * (double)VH : (double)VH;
		struct foc_ab v = {
			.alpha = (float)(va + sg * u * cos(th_h)),
			.beta = (float)(vb + sg * u * sin(th_h)),
		};

		plant_step(&p, PLANT_ABC(foc_svpwm(v, VBUS, 1.0f)));

		struct foc_ab i = sample_ab(&p);

		if (k >= 2) {
			sa += sg * (double)(i.alpha - prev.alpha);
			sb += sg * (double)(i.beta - prev.beta);
		}
		prev = i;
	}
	sa /= HF_N;
	sb /= HF_N;
	*par = sa * cos(th_h) + sb * sin(th_h);
	*perp = -sa * sin(th_h) + sb * cos(th_h);
}

/* Small-signal reference: dI = Ts L_inc^-1 v, L_inc at the bias, in the rotor frame. */
static void hf_ref(double phi, double id0, double iq0, double *par, double *perp)
{
	double ldd = (double)FIT1036_LD * exp(-(double)FIT1036_DSAT * id0);
	double ldq = -(double)FIT1036_CROSS * iq0;
	double lqq = (double)FIT1036_LQ - (double)FIT1036_CROSS * id0;
	double det = ldd * lqq - ldq * ldq;
	double vd = (double)VH * cos(phi);
	double vq = (double)VH * sin(phi);
	double dd = (double)TS * (lqq * vd - ldq * vq) / det;
	double dq = (double)TS * (-ldq * vd + ldd * vq) / det;

	*par = dd * cos(phi) + dq * sin(phi);
	*perp = -dd * sin(phi) + dq * cos(phi);
}

ZTEST(saliency, test_flux_current_roundtrip)
{
	struct plant p;

	init(&p, &salient);
	for (double id = -3.0; id <= 3.0; id += 0.25) {
		for (double iq = -3.0; iq <= 3.0; iq += 0.25) {
			double md, mq;
			double xd = 0.0;
			double xq = 0.0;

			plant_flux(&p, id, iq, &md, &mq);
			plant_current(&p, md, mq, &xd, &xq);
			zassert_within(xd, id, 1e-9, "id %f iq %f", id, iq);
			zassert_within(xq, iq, 1e-9, "id %f iq %f", id, iq);
		}
	}
}

/* Round parameters give the linear flux L i, so the v1 model is unchanged. */
ZTEST(saliency, test_round_is_linear)
{
	struct plant_params prm = salient;
	struct plant p;
	double md, mq;

	prm.ld = 0.0f;
	prm.lq = 0.0f;
	prm.dsat = 0.0f;
	prm.cross = 0.0f;
	init(&p, &prm);
	plant_flux(&p, 0.7, -1.3, &md, &mq);
	zassert_within(md, 0.7 * (double)FIT1036_LS, 1e-15);
	zassert_within(mq, -1.3 * (double)FIT1036_LS, 1e-15);
	p.id = 0.7;
	p.iq = -1.3;
	zassert_within(plant_torque(&p), 1.5 * FIT1036_PP * (double)FIT1036_PSI * -1.3, 1e-12);
}

/* Incremental L_d against the bench (hfi pol 2000, LOG.md Z1.2); apparent differs. */
ZTEST(saliency, test_incremental_inductance_matches_bench)
{
	static const double i[] = {-0.8, -0.5, -0.25, 0.0, 0.25, 0.5, 0.8};
	static const double l_uh[] = {550.7, 519.0, 493.4, 471.8, 451.5, 432.6, 414.4};
	struct plant p;

	init(&p, &salient);
	for (size_t k = 0; k < ARRAY_SIZE(i); k++) {
		double h = 1e-6;
		double m1, m2, mq;

		plant_flux(&p, i[k] + h, 0.0, &m1, &mq);
		plant_flux(&p, i[k] - h, 0.0, &m2, &mq);

		double inc = (m1 - m2) / (2.0 * h);

		zassert_within(inc * 1e6, l_uh[k], 0.015 * l_uh[k], "i %f: %f uH", i[k], inc * 1e6);
		if (i[k] != 0.0) {
			double app;

			plant_flux(&p, i[k], 0.0, &app, &mq);
			app /= i[k];
			/* Apparent L lies between L_d0 and the incremental value. */
			zassert_true((app - inc) * (app - (double)FIT1036_LD) < 0.0, "i %f", i[k]);
		}
	}
}

ZTEST(saliency, test_hf_response_vs_angle)
{
	double scale = (double)VH * (double)TS / (double)FIT1036_LD;

	for (int k = 0; k < 12; k++) {
		double th_r = 0.3 + 0.5 * k;
		double phi = 15.0 * DEG * k;
		double par, perp, rp, rq;

		hf_step(th_r, th_r + phi, 0.0, 0.0, &par, &perp);
		hf_ref(phi, 0.0, 0.0, &rp, &rq);
		zassert_within(par, rp, 0.01 * scale, "phi %d: %f vs %f", 15 * k, par, rp);
		zassert_within(perp, rq, 0.01 * scale, "phi %d: %f vs %f", 15 * k, perp, rq);
	}
}

ZTEST(saliency, test_hf_response_with_bias)
{
	static const double bias[][2] = {
		{0.5, 0.0}, {-0.5, 0.0}, {0.0, 0.8}, {0.0, -0.8}, {0.4, 0.6}};
	double scale = (double)VH * (double)TS / (double)FIT1036_LD;

	for (size_t b = 0; b < ARRAY_SIZE(bias); b++) {
		for (int k = 0; k < 6; k++) {
			double phi = 30.0 * DEG * k;
			double par, perp, rp, rq;

			hf_step(1.0, 1.0 + phi, bias[b][0], bias[b][1], &par, &perp);
			hf_ref(phi, bias[b][0], bias[b][1], &rp, &rq);
			zassert_within(par, rp, 0.01 * scale, "bias %zu phi %d", b, 30 * k);
			zassert_within(perp, rq, 0.01 * scale, "bias %zu phi %d", b, 30 * k);
		}
	}
}

/* Step along d at +-I_p: ratio exp(2 c I_p) (bench 1.1997 at 0.5 A). */
ZTEST(saliency, test_polarity_contrast)
{
	double pp, pn, x;

	hf_step(0.7, 0.7, 0.5, 0.0, &pp, &x);
	hf_step(0.7, 0.7, -0.5, 0.0, &pn, &x);
	zassert_within(pp / pn, exp(2.0 * (double)FIT1036_DSAT * 0.5), 0.01, "%f", pp / pn);
	zassert_within(pp / pn, 1.1997, 0.02, "%f", pp / pn);
}

/* Low-L axis from a 36-axis sweep at i_q = 0.8 A: atan(2 k i_q / (L_q - L_d)) / 2. */
ZTEST(saliency, test_cross_saturation_axis)
{
	double iq = 0.8;
	double c2 = 0.0;
	double s2 = 0.0;

	for (int k = 0; k < 36; k++) {
		double phi = 10.0 * DEG * k;
		double par, perp;

		hf_step(0.0, phi, 0.0, iq, &par, &perp);
		c2 += par * cos(2.0 * phi);
		s2 += par * sin(2.0 * phi);
	}

	double delta = 0.5 * atan2(s2, c2);
	double ref = 0.5 * atan2(2.0 * (double)FIT1036_CROSS * iq,
				 (double)FIT1036_LQ - (double)FIT1036_LD);

	zassert_within(delta / DEG, ref / DEG, 0.3, "%f vs %f deg", delta / DEG, ref / DEG);
	/* Bench: +7.4 deg from i_q = 0 to 0.8 A (LOG.md, Z1.2). */
	zassert_within(delta / DEG, 7.4, 1.0, "%f deg", delta / DEG);
}

/* Co-energy W'(i) = integral of lambda . di along a straight path (s from 0 to 1). */
static double coenergy(const struct plant *p, const struct plant_params *prm, double id, double iq,
		       double th)
{
	const int n = 64;
	double pd = (double)prm->psi + (double)(prm->psi5 + prm->psi7) * cos(6.0 * th);
	double pq = (double)(prm->psi7 - prm->psi5) * sin(6.0 * th);
	double w = 0.0;

	for (int k = 0; k <= n; k++) {
		double s = (double)k / n;
		double md, mq;

		plant_flux(p, s * id, s * iq, &md, &mq);

		double f = (pd + md) * id + (pq + mq) * iq;
		double wk = (k == 0 || k == n) ? 1.0 : ((k & 1) ? 4.0 : 2.0);

		w += wk * f;
	}
	return w / (3.0 * n);
}

/*
 * The torque must be the rotor-angle derivative of the co-energy at fixed
 * stator currents: 1.5 p dW'/dtheta_e. A mutual term that is not
 * symmetric would make the integral path-dependent and fail this.
 */
ZTEST(saliency, test_torque_is_conservative)
{
	struct plant_params prm = salient;
	struct plant p;

	prm.psi5 = 0.02f * FIT1036_PSI;
	prm.psi7 = 0.01f * FIT1036_PSI;
	init(&p, &prm);

	static const double pts[][3] = {{0.6, -0.9, 0.3}, {-1.2, 0.4, 2.0}, {0.0, 1.5, -1.1}};

	for (size_t k = 0; k < ARRAY_SIZE(pts); k++) {
		double id = pts[k][0], iq = pts[k][1], th = pts[k][2];
		double ia = id * cos(th) - iq * sin(th);
		double ib = id * sin(th) + iq * cos(th);
		double h = 1e-5;
		double w[2];

		for (int j = 0; j < 2; j++) {
			double t = th + (j ? h : -h);

			w[j] = coenergy(&p, &prm, ia * cos(t) + ib * sin(t),
					-ia * sin(t) + ib * cos(t), t);
		}

		double ref = 1.5 * FIT1036_PP * (w[1] - w[0]) / (2.0 * h);

		p.id = id;
		p.iq = iq;
		p.theta_e = th;
		zassert_within(plant_torque(&p), ref, 1e-6 * (1.0 + fabs(ref)), "%zu: %g vs %g", k,
			       plant_torque(&p), ref);
	}
}

ZTEST_SUITE(saliency, NULL, NULL, NULL, NULL, NULL);
