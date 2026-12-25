/*
 * SPDX-License-Identifier: MIT
 *
 * Bridge model (v5, W3.1) against the switched plant: the dead-time voltage
 * bdt() predicts for each PWM period against what the plant
 * applied, at 24 V and 36 kHz, holding and turning, with and without the HF
 * injection; and the on-resistance drop.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <zephyr/ztest.h>
#include <pmsm/plant.h>
#include <pmsm/motors/fit1036.h>

#include "est.h"

#define VBUS    24.0f
#define TS      (1.0f / 36000.0f)
#define J_STIFF 1e6f
#define VH      2.59f /* HF amplitude at 36 kHz on the bench (LOG.md, eddy saliency). */

/* SI helpers of the test (no core types: the model runs on either core through est.h). */
struct ab {
	float alpha, beta;
};

struct abc {
	float a, b, c;
};

struct dq {
	float d, q;
};

struct sc {
	float sin, cos;
};

struct period_in {
	struct abc duty;
	struct ab i0, i1;
	float theta;
	float vbus;
};

#define TWO_PI_F 6.28318531f

static struct sc sc_of(float x)
{
	return (struct sc){.sin = sinf(x), .cos = cosf(x)};
}

static struct ab clarke(struct abc x)
{
	return (struct ab){(2.0f * x.a - x.b - x.c) / 3.0f, (x.b - x.c) * 0.57735027f};
}

static struct abc inv_clarke(struct ab x)
{
	return (struct abc){x.alpha, -0.5f * x.alpha + 0.8660254f * x.beta,
			    -0.5f * x.alpha - 0.8660254f * x.beta};
}

static struct ab inv_park(struct dq x, struct sc s)
{
	return (struct ab){x.d * s.cos - x.q * s.sin, x.d * s.sin + x.q * s.cos};
}

/* Min/max injection, centred on 0.5, then rounded as the core takes duties. */
static struct abc svpwm(struct ab v, float vbus)
{
	struct abc u = inv_clarke(v);
	float hi = fmaxf(u.a, fmaxf(u.b, u.c)), lo = fminf(u.a, fminf(u.b, u.c));
	float z = 0.5f * (hi + lo);
	float d[3] = {0.5f + (u.a - z) / vbus, 0.5f + (u.b - z) / vbus, 0.5f + (u.c - z) / vbus};

	for (int x = 0; x < 3; x++) {
		d[x] = fminf(fmaxf(d[x], 0.0f), 1.0f);
	}
	est_duty(d);
	return (struct abc){d[0], d[1], d[2]};
}

static struct abc qd(struct abc d)
{
	float v[3] = {d.a, d.b, d.c};

	est_duty(v);
	return (struct abc){v[0], v[1], v[2]};
}

static struct ab duty_to_ab(struct abc d, float vbus)
{
	return clarke((struct abc){d.a * vbus, d.b * vbus, d.c * vbus});
}

static struct ab bdt(const est_bridge_t *b, const struct period_in *in)
{
	struct est_period_si p = {
		.duty = {in->duty.a, in->duty.b, in->duty.c},
		.i0 = {in->i0.alpha, in->i0.beta},
		.i1 = {in->i1.alpha, in->i1.beta},
		.theta = in->theta,
		.vbus = in->vbus,
	};
	float v[2];

	est_bridge_dead_time(b, &p, v);
	return (struct ab){v[0], v[1]};
}

static struct ab bdrop(const est_bridge_t *b, struct ab i, struct abc d, float t)
{
	float iv[2] = {i.alpha, i.beta}, dv[3] = {d.a, d.b, d.c}, v[2];

	est_bridge_drop(b, iv, dv, t, v);
	return (struct ab){v[0], v[1]};
}

/* Full dead-time voltage of one loaded leg, V. */
#define V_DT ((double)VBUS * (double)FIT1036_T_DEAD / (double)TS)

/* Salient plant with linear inductances, so the model's L_d, L_q are exact. */
static const struct plant_params base = {
	.rs = FIT1036_RW,
	.r_bridge = FIT1036_R_BRIDGE,
	.ls = FIT1036_LS,
	.ld = FIT1036_LD,
	.lq = FIT1036_LQ,
	.psi = FIT1036_PSI,
	.pole_pairs = FIT1036_PP,
	.j = J_STIFF,
	.vbus = VBUS,
	.t_dead = FIT1036_T_DEAD,
	.ts = TS,
	.duty_delay = 0U,
	.substeps = 8U,
};

static struct est_bridge_si model_params(void)
{
	struct est_bridge_si m = {
		.t_dead = {FIT1036_T_DEAD, FIT1036_T_DEAD, FIT1036_T_DEAD},
		.r_hs = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
		.r_ls = {FIT1036_R_BRIDGE, FIT1036_R_BRIDGE, FIT1036_R_BRIDGE},
		.t_ref = 25.0f,
		.ld = FIT1036_LD,
		.lq = FIT1036_LQ,
		.rs = FIT1036_RW + FIT1036_R_BRIDGE,
		.ts = TS,
	};

	return m;
}

static est_bridge_t model(void)
{
	struct est_bridge_si m = model_params();
	est_bridge_t b;

	zassert_true(est_bridge_init(&b, &m));
	return b;
}

/*
 * Residuals of one run, V: per period, and of the means over blocks of
 * BLOCK periods (what a low-passed estimate sees). "Naive": the full
 * dead-time voltage with the sign of each leg's mean current.
 */
#define BLOCK 72U

/*
 * Tolerances, fractions of V_DT. Soft edges (i_dead > 0): per period, block
 * means, mean along the current. With a hard sign the leg with the lowest
 * duty sees the flat current of the all-high zero vector at both edges, and
 * near zero a fraction of a mA decides its sign, in the plant as in the
 * model: only the mean is checked there.
 */
#define PER_TOL  0.04
#define BLK_TOL  0.02
#define MEAN_TOL 0.005
#define HARD_TOL 0.03

/* Sample noise added to the model's i0 and i1, A (0: exact samples). */
static float noise_a;
static uint32_t noise_seed = 1U;

/* Roughly normal, unit variance: sum of four uniforms. */
static float noise(void)
{
	float sum = 0.0f;

	for (int k = 0; k < 4; k++) {
		noise_seed = noise_seed * 1664525U + 1013904223U;
		sum += (float)(noise_seed >> 8) * (1.0f / 16777216.0f) - 0.5f;
	}
	return sum * 1.7320508f;
}

struct fit {
	double max, sum2;              /* Per period. */
	double blk_max, naive_max;     /* Block means. */
	double mean_plant, mean_model; /* Sums along the current. */
	double ba, bb, ma, mb, na, nb; /* Running block sums: plant, model, naive. */
	unsigned int n, k;
};

/* Current of the plant in alpha/beta. */
static struct ab plant_ab(const struct plant *p)
{
	double c = cos(p->theta_e), s = sin(p->theta_e);

	return (struct ab){.alpha = (float)(p->id * c - p->iq * s),
			   .beta = (float)(p->id * s + p->iq * c)};
}

/* One period: apply v + vhf through SVPWM and score the model against the plant. */
static void period(struct plant *p, const est_bridge_t *b, struct ab v, struct ab vhf, bool score,
		   struct fit *f)
{
	struct ab cmd = {v.alpha + vhf.alpha, v.beta + vhf.beta};
	struct abc d = svpwm(cmd, VBUS);
	struct period_in in = {
		.duty = d,
		.i0 = plant_ab(p),
		.theta = (float)p->theta_e,
		.vbus = VBUS,
	};
	struct ab ideal = duty_to_ab(d, VBUS);

	plant_step(p, PLANT_ABC(d));
	if (!score) {
		return;
	}

	struct ab i1 = plant_ab(p);

	in.i1 = i1;
	if (noise_a > 0.0f) {
		in.i0.alpha += noise_a * noise();
		in.i0.beta += noise_a * noise();
		in.i1.alpha += noise_a * noise();
		in.i1.beta += noise_a * noise();
	}

	struct ab m = bdt(b, &in);
	struct ab im = {0.5f * (in.i0.alpha + i1.alpha), 0.5f * (in.i0.beta + i1.beta)};
	struct abc il = inv_clarke(im);
	struct ab naive =
		clarke((struct abc){il.a > 0.0f ? -1.0f : 1.0f, il.b > 0.0f ? -1.0f : 1.0f,
				    il.c > 0.0f ? -1.0f : 1.0f});
	double ea = (double)p->va.alpha - (double)ideal.alpha;
	double eb = (double)p->va.beta - (double)ideal.beta;
	double r = hypot(ea - (double)m.alpha, eb - (double)m.beta);

	f->max = fmax(f->max, r);
	f->sum2 += r * r;
	f->ba += ea;
	f->bb += eb;
	f->ma += (double)m.alpha;
	f->mb += (double)m.beta;
	f->na += V_DT * (double)naive.alpha;
	f->nb += V_DT * (double)naive.beta;
	if (++f->k == BLOCK) {
		f->blk_max = fmax(f->blk_max, hypot(f->ba - f->ma, f->bb - f->mb) / BLOCK);
		f->naive_max = fmax(f->naive_max, hypot(f->ba - f->na, f->bb - f->nb) / BLOCK);
		f->ba = f->bb = f->ma = f->mb = f->na = f->nb = 0.0;
		f->k = 0U;
	}

	/* Along the current: what the resistance estimate sees. */
	double ia = (double)im.alpha, ib = (double)im.beta, n = hypot(ia, ib);

	if (n > 1e-6) {
		f->mean_plant += (ea * ia + eb * ib) / n;
		f->mean_model += ((double)m.alpha * ia + (double)m.beta * ib) / n;
	}
	f->n++;
}

static void report(const char *name, const struct fit *f)
{
	printf("%s: per period max %.1f rms %.2f mV; %u-period means max %.2f mV (naive %.1f mV); "
	       "mean along i plant %.2f model %.2f mV (%u periods)\n",
	       name, 1e3 * f->max, 1e3 * sqrt(f->sum2 / (double)f->n), BLOCK, 1e3 * f->blk_max,
	       1e3 * f->naive_max, 1e3 * f->mean_plant / (double)f->n,
	       1e3 * f->mean_model / (double)f->n, f->n);
}

/* Node-capacitance widths the scenarios run with, A: hard sign, and soft. */
static const float i_dead[] = {0.0f, 0.02f};

static void setup(float idead, struct plant *p, est_bridge_t *b)
{
	struct plant_params prm = base;
	struct est_bridge_si m = model_params();

	prm.i_dead = idead;
	m.i_dead = idead;
	zassert_equal(plant_init(p, &prm), 0);
	zassert_true(est_bridge_init(b, &m));
}

static void check(const char *name, float idead, const struct fit *f)
{
	char s[48];

	snprintf(s, sizeof(s), "%s, i_dead %.0f mA", name, 1e3 * (double)idead);
	report(s, f);
	if (idead == 0.0f) {
		zassert_within(f->mean_model, f->mean_plant, HARD_TOL * V_DT * (double)f->n, "%s",
			       s);
		return;
	}
	if (noise_a == 0.0f) {
		zassert_true(f->max < PER_TOL * V_DT, "%s: period max %f V", s, f->max);
	}
	zassert_true(f->blk_max < BLK_TOL * V_DT, "%s: block max %f V", s, f->blk_max);
	zassert_within(f->mean_model, f->mean_plant, MEAN_TOL * V_DT * (double)f->n, "%s", s);
}

/*
 * Locked rotor, DC current of 0.5 A at 48 angles: no HF, only the PWM ripple.
 * Passes through the angles where one leg carries (almost) nothing.
 */
ZTEST(bridge, test_hold_dc)
{
	for (size_t j = 0; j < ARRAY_SIZE(i_dead); j++) {
		struct fit f = {0};

		for (int k = 0; k < 48; k++) {
			float a = (float)k * TWO_PI_F / 48.0f + 0.01f;
			float v = 0.5f * (FIT1036_RW + FIT1036_R_BRIDGE);
			est_bridge_t b;
			struct plant p;

			setup(i_dead[j], &p, &b);
			for (int n = 0; n < 400 + (int)BLOCK * 4; n++) {
				struct ab va = {v * cosf(a), v * sinf(a)};

				period(&p, &b, va, (struct ab){0}, n >= 400, &f);
			}
		}
		check("hold dc", i_dead[j], &f);
	}
}

/*
 * Locked rotor, square-wave HF along the rotor d axis (rotor at 0.3 rad),
 * DC current swept slowly through zero along several axes: the two edges of
 * a leg see opposite signs within the ripple.
 */
ZTEST(bridge, test_hold_hf_through_zero)
{
	const float th = 0.3f;

	for (size_t j = 0; j < ARRAY_SIZE(i_dead); j++) {
		struct fit f = {0};

		for (int k = 0; k < 12; k++) {
			float a = (float)k * TWO_PI_F / 12.0f + 0.05f;
			est_bridge_t b;
			struct plant p;

			setup(i_dead[j], &p, &b);
			p.theta_e = th;
			for (int n = 0; n < 216 + 4032; n++) {
				/* -0.3 A .. +0.3 A along a in 4032 periods (112 ms). */
				float i = -0.3f + 0.6f * (float)(n - 216) / 4032.0f;
				float v = i * (FIT1036_RW + FIT1036_R_BRIDGE);
				float u = (n & 1) ? -VH : VH;
				struct ab vhf = {u * cosf(th), u * sinf(th)};

				period(&p, &b, (struct ab){v * cosf(a), v * sinf(a)}, vhf, n >= 216,
				       &f);
			}
		}
		check("hold hf", i_dead[j], &f);
	}
}

/*
 * Turning with 0.5 A on q, voltage from the plant model (feedforward on the
 * true angle), with and without HF along d.
 */
static void turning(float rpm, bool hf, float idead, struct fit *f)
{
	const float rs = FIT1036_RW + FIT1036_R_BRIDGE;
	const float iq = 0.5f;
	est_bridge_t b;
	struct plant p;

	setup(idead, &p, &b);
	p.wm = (double)rpm * 2.0 * PLANT_PI / 60.0;

	float we = (float)p.wm * (float)FIT1036_PP;

	for (int n = 0; n < 2016 + 18000; n++) {
		struct sc sc = sc_of((float)p.theta_e);
		struct dq vdq = {-we * FIT1036_LQ * iq, rs * iq + we * FIT1036_PSI};
		float u = hf ? ((n & 1) ? -VH : VH) : 0.0f;
		struct ab vhf = {u * sc.cos, u * sc.sin};

		period(&p, &b, inv_park(vdq, sc), vhf, n >= 2016, f);
	}
}

ZTEST(bridge, test_turning)
{
	const float rpm[] = {100.0f, 300.0f};

	for (size_t j = 0; j < ARRAY_SIZE(i_dead); j++) {
		for (size_t k = 0; k < ARRAY_SIZE(rpm); k++) {
			for (int hf = 0; hf <= 1; hf++) {
				struct fit f = {0};
				char name[32];

				turning(rpm[k], hf != 0, i_dead[j], &f);
				snprintf(name, sizeof(name), "%.0f rpm%s", (double)rpm[k],
					 hf ? " hf" : "");
				check(name, i_dead[j], &f);
			}
		}
	}
}

/*
 * Samples with noise (3 mA rms each, a few ADC counts): the error per period
 * grows, the block means and the mean along the current hardly move.
 */
ZTEST(bridge, test_sample_noise)
{
	noise_a = 0.003f;

	struct fit f = {0};

	turning(300.0f, true, 0.02f, &f);
	check("300 rpm hf, 3 mA noise", 0.02f, &f);

	struct fit g = {0};

	turning(100.0f, false, 0.02f, &g);
	check("100 rpm, 3 mA noise", 0.02f, &g);
	noise_a = 0.0f;
}

/* Plain cases: no edges, no dead time, the eaten pulse, the full value. */
ZTEST(bridge, test_cases)
{
	est_bridge_t b = model();
	struct period_in in = {
		.duty = {0.6f, 0.45f, 0.45f},
		.i0 = {2.0f, 0.0f},
		.i1 = {2.0f, 0.0f},
		.theta = 0.0f,
		.vbus = VBUS,
	};
	struct ab e = bdt(&b, &in);

	/* 2 A out of a, 1 A into b and c, far past the ripple: 4/3 V_DT along -alpha. */
	zassert_within((double)e.alpha, -4.0 / 3.0 * V_DT, 1e-5);
	zassert_within((double)e.beta, 0.0, 1e-5);

	in.i0.alpha = -2.0f;
	in.i1.alpha = -2.0f;
	e = bdt(&b, &in);
	zassert_within((double)e.alpha, 4.0 / 3.0 * V_DT, 1e-5);

	/* Clamped legs switch nothing (Q16 duties cannot say 1: there only 0). */
	in.duty = (struct abc){EST_FIXED ? 0.0f : 1.0f, 0.0f, 0.0f};
	e = bdt(&b, &in);
	zassert_equal(e.alpha, 0.0f);
	zassert_equal(e.beta, 0.0f);

	/* A pulse of 100 ns with the current out of the leg (rise delayed 160 ns) is lost. */
	in.duty = qd((struct abc){100e-9f / TS, 0.0f, 0.0f});
	in.i0.alpha = 2.0f;
	in.i1.alpha = 2.0f;
	e = bdt(&b, &in);
	zassert_within((double)e.alpha, -2.0 / 3.0 * (double)in.duty.a * (double)VBUS, 1e-6);

	/* No dead time: nothing. */
	struct est_bridge_si m = model_params();

	m.t_dead[0] = m.t_dead[1] = m.t_dead[2] = 0.0f;
	zassert_true(est_bridge_init(&b, &m));
	in.duty = (struct abc){0.6f, 0.45f, 0.45f};
	e = bdt(&b, &in);
	zassert_equal(e.alpha, 0.0f);
	zassert_equal(e.beta, 0.0f);
}

/* Per-leg dead times: only the leg that has one loses. */
ZTEST(bridge, test_per_leg)
{
	struct est_bridge_si m = model_params();
	est_bridge_t b;

	m.t_dead[0] = 0.0f;
	m.t_dead[2] = 0.0f;
	zassert_true(est_bridge_init(&b, &m));

	struct period_in in = {
		.duty = {0.5f, 0.55f, 0.45f},
		.i0 = {0.0f, 2.0f}, /* 1.73 A out of b, 1.73 A into c */
		.i1 = {0.0f, 2.0f},
		.theta = 0.0f,
		.vbus = VBUS,
	};
	struct ab e = bdt(&b, &in);
	struct ab want = clarke((struct abc){0.0f, (float)-V_DT, 0.0f});

	zassert_within((double)e.alpha, (double)want.alpha, 1e-5);
	zassert_within((double)e.beta, (double)want.beta, 1e-5);
}

/* On-resistance drop: equal legs give -r i at any duty; the duty splits high and low side. */
ZTEST(bridge, test_drop)
{
	est_bridge_t b = model();
	struct ab i = {0.3f, -0.4f};
	struct ab e = bdrop(&b, i, (struct abc){0.9f, 0.2f, 0.5f}, 25.0f);

	zassert_within((double)e.alpha, -(double)FIT1036_R_BRIDGE * 0.3, EST_TOL(1e-6, 5e-6));
	zassert_within((double)e.beta, (double)FIT1036_R_BRIDGE * 0.4, EST_TOL(1e-6, 5e-6));

	struct est_bridge_si m = model_params();

	m.r_hs[0] = m.r_hs[1] = m.r_hs[2] = 0.2f;
	m.r_ls[0] = m.r_ls[1] = m.r_ls[2] = 0.1f;
	m.r_shunt[0] = m.r_shunt[1] = m.r_shunt[2] = 0.33f;
	m.alpha = 0.005f;
	zassert_true(est_bridge_init(&b, &m));

	/* All duties 0.5: r = 0.5 (0.2 k) + 0.5 (0.1 k + 0.33), k = 1 + 0.005 * 40. */
	e = bdrop(&b, i, (struct abc){0.5f, 0.5f, 0.5f}, 65.0f);

	double r = 0.5 * 0.2 * 1.2 + 0.5 * (0.1 * 1.2 + 0.33);

	zassert_within((double)e.alpha, -r * 0.3, EST_TOL(1e-6, 5e-6));
	zassert_within((double)e.beta, r * 0.4, EST_TOL(1e-6, 5e-6));

	/* One leg high all the time: the current of leg a through 0.2 ohm only. */
	struct ab ia = {1.0f, 0.0f};

	e = bdrop(&b, ia, (struct abc){1.0f, 0.0f, 0.0f}, 25.0f);

	struct ab want = clarke((struct abc){-0.2f, 0.5f * 0.43f, 0.5f * 0.43f});

	/* Fixed: the duty 1 is 65535 / 65536, 0.5 mohm of the low side remains. */
	zassert_within((double)e.alpha, (double)want.alpha, EST_TOL(1e-6, 2e-5));
	zassert_within((double)e.beta, (double)want.beta, EST_TOL(1e-6, 2e-5));
}

ZTEST(bridge, test_init_rejects_bad_params)
{
	const float bad[] = {NAN, INFINITY, -1.0f};
	est_bridge_t b;

	for (size_t k = 0; k < ARRAY_SIZE(bad); k++) {
		struct est_bridge_si v[9];

		for (size_t i = 0; i < ARRAY_SIZE(v); i++) {
			v[i] = model_params();
		}
		v[0].t_dead[1] = bad[k];
		v[1].i_dead = bad[k];
		v[2].r_hs[2] = bad[k];
		v[3].r_ls[0] = bad[k];
		v[4].r_shunt[1] = bad[k];
		v[5].alpha = bad[k];
		v[6].ld = bad[k];
		v[7].lq = bad[k];
		v[8].ts = bad[k];
		for (size_t i = 0; i < ARRAY_SIZE(v); i++) {
			zassert_false(est_bridge_init(&b, &v[i]), "value %zu field %zu", k, i);

			struct period_in in = {
				.duty = {0.6f, 0.45f, 0.45f},
				.i0 = {2.0f, 0.0f},
				.i1 = {2.0f, 0.0f},
				.theta = 0.0f,
				.vbus = VBUS,
			};
			struct ab e = bdt(&b, &in);
			struct ab r = bdrop(&b, in.i0, in.duty, 25.0f);

			zassert_true(e.alpha == 0.0f && e.beta == 0.0f && r.alpha == 0.0f &&
				     r.beta == 0.0f);
		}
	}

	struct est_bridge_si m = model_params();

	m.t_dead[0] = 0.11f * TS;
	zassert_false(est_bridge_init(&b, &m));
}

ZTEST_SUITE(bridge, NULL, NULL, NULL, NULL, NULL);
