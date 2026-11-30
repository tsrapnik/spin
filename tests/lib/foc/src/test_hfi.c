/*
 * SPDX-License-Identifier: MIT
 *
 * Square-wave HF injection (foc_hfi) on a small salient-motor model: the
 * rotor is held at a fixed electrical angle (or turns slowly), resistance
 * and EMF are left out, so the current changes by ts L^-1 v per period
 * with L = diag(L_d, L_q) in the rotor frame. The voltage written in cycle
 * k is applied during the period that ends at sample k + 1 + delay.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>

#define PI_D 3.14159265358979323846
#define TS   50e-6
#define LD   472e-6
#define LQ   807e-6

struct model {
	double ld, lq;
	double th;           /* rotor d axis, rad */
	double ia, ib;       /* current, A */
	double va[4], vb[4]; /* written voltages, va[0] = applied next */
	unsigned int delay;  /* plant delay, periods */
};

static void model_init(struct model *m, double ld, double lq, double th, unsigned int delay)
{
	*m = (struct model){.ld = ld, .lq = lq, .th = th, .delay = delay};
}

static struct foc_ab model_sample(const struct model *m)
{
	return (struct foc_ab){(float)m->ia, (float)m->ib};
}

/* Write this cycle's voltage, then run one period on the one written delay cycles ago. */
static void model_period(struct model *m, double va, double vb)
{
	m->va[m->delay] = va;
	m->vb[m->delay] = vb;

	double c = cos(m->th);
	double s = sin(m->th);
	double vd = c * m->va[0] + s * m->vb[0];
	double vq = -s * m->va[0] + c * m->vb[0];
	double did = TS * vd / m->ld;
	double diq = TS * vq / m->lq;

	m->ia += c * did - s * diq;
	m->ib += s * did + c * diq;
	for (unsigned int k = 0; k < 3U; k++) {
		m->va[k] = m->va[k + 1U];
		m->vb[k] = m->vb[k + 1U];
	}
}

static double ks_of(double ld, double lq)
{
	return (lq - ld) / (lq + ld);
}

/* Analytic error at x = rotor - axis. */
static double eps_ref(double ks, double x)
{
	return 0.5 * (1.0 + ks) * sin(2.0 * x) / (1.0 + ks * cos(2.0 * x));
}

static double wrap(double x)
{
	return x - 2.0 * PI_D * round(x / (2.0 * PI_D));
}

/*
 * Inject vh along the fixed axis phi for n cycles (plus a constant
 * fundamental voltage vf along beta); return the last valid split and
 * the error.
 */
static float run_fixed(struct foc_hfi *h, struct model *m, float phi, float vh, double vf, int n,
		       struct foc_hfi_split *last)
{
	float eps = 0.0f;

	for (int k = 0; k < n; k++) {
		struct foc_hfi_split r = foc_hfi_split(h, model_sample(m));

		if (r.hf_valid != 0U) {
			*last = r;
			eps = foc_hfi_error(h, r.hf);
		}
		struct foc_ab u = foc_hfi_inject(h, phi, foc_sincos(phi), vh);

		model_period(m, u.alpha, (double)u.beta + vf);
	}
	return eps;
}

ZTEST(foc_hfi, test_pairing_round_motor)
{
	const float phi = 0.7f;
	const float vh = 2.0f;
	const double a = (double)vh * TS / LD;

	for (unsigned int delay = 0; delay <= FOC_DUTY_DELAY_MAX; delay++) {
		struct foc_hfi h;
		struct model m;
		struct foc_hfi_split r = {0};

		foc_hfi_init(&h, 0.26f, delay, 0.0f);
		model_init(&m, LD, LD, 0.0, delay);
		(void)run_fixed(&h, &m, phi, vh, 0.0, 20, &r);

		struct foc_dq d = foc_park(r.hf, foc_sincos(phi));

		/* Round motor: the whole response is along the axis, +a every period. */
		zassert_within((double)d.d, a, 1e-6 * a, "delay %u: par %e vs %e", delay,
			       (double)d.d, a);
		zassert_within((double)d.q, 0.0, 1e-6 * a, "delay %u", delay);

		/* A plant delay one longer than configured flips the sign. */
		foc_hfi_init(&h, 0.26f, delay, 0.0f);
		model_init(&m, LD, LD, 0.0, delay + 1U);
		(void)run_fixed(&h, &m, phi, vh, 0.0, 20, &r);
		d = foc_park(r.hf, foc_sincos(phi));
		zassert_within((double)d.d, -a, 1e-6 * a, "delay %u + 1", delay);
	}
}

/* A fundamental ramp stays in the mean; in the difference it alternates and averages out. */
ZTEST(foc_hfi, test_split_fundamental)
{
	const float vh = 2.0f;
	const double vf = 0.5;
	const double ramp = vf * TS / LD;
	struct foc_hfi h;
	struct model m;
	float prev = 0.0f;
	double hf_sum = 0.0;

	foc_hfi_init(&h, 0.26f, 1U, 0.0f);
	model_init(&m, LD, LD, 0.0, 1U);
	for (int k = 0; k < 40; k++) {
		struct foc_hfi_split r = foc_hfi_split(&h, model_sample(&m));

		if (k >= 4) {
			/* Fundamental along beta grows by one ramp step per period, no HF ripple.
			 */
			zassert_within((double)(r.fund.beta - prev), ramp, 1e-3 * ramp, "k %d", k);
			zassert_true(r.hf_valid != 0U);
			hf_sum += (double)r.hf.beta;
		}
		prev = r.fund.beta;

		struct foc_ab u = foc_hfi_inject(&h, 0.0f, foc_sincos(0.0f), vh);

		model_period(&m, u.alpha, (double)u.beta + vf);
	}
	/* 36 valid samples, even count: the alternating fundamental part cancels. */
	zassert_within(hf_sum, 0.0, 1e-3 * ramp);
}

ZTEST(foc_hfi, test_hf_valid)
{
	struct foc_hfi h;
	const unsigned int delay = 1U;
	unsigned char valid[16];

	foc_hfi_init(&h, 0.26f, delay, 0.0f);
	/* Injection on in cycles 2..7 only. */
	for (int k = 0; k < 16; k++) {
		valid[k] = foc_hfi_split(&h, (struct foc_ab){0.0f, 0.0f}).hf_valid;
		(void)foc_hfi_inject(&h, 0.0f, foc_sincos(0.0f), (k >= 2 && k <= 7) ? 1.0f : 0.0f);
	}
	/* Written in cycle j, its period ends at sample j + 1 + delay. */
	for (int k = 0; k < 16; k++) {
		bool on = (k >= 2 + 1 + (int)delay) && (k <= 7 + 1 + (int)delay);

		zassert_equal(valid[k] != 0U, on, "k %d", k);
	}

	/* Reset: no previous sample, history cleared. */
	(void)foc_hfi_inject(&h, 0.0f, foc_sincos(0.0f), 1.0f);
	(void)foc_hfi_inject(&h, 0.0f, foc_sincos(0.0f), 1.0f);
	foc_hfi_reset(&h);
	zassert_equal(foc_hfi_split(&h, (struct foc_ab){0.0f, 0.0f}).hf_valid, 0U);
	zassert_equal(foc_hfi_split(&h, (struct foc_ab){0.0f, 0.0f}).hf_valid, 0U);
}

/* The sign alternates every call, also while the amplitude is 0 (fade). */
ZTEST(foc_hfi, test_inject_sign)
{
	struct foc_hfi h;
	const float vh[] = {1.0f, 1.0f, 0.0f, 0.5f, 0.5f, 2.0f};
	const float expect[] = {1.0f, -1.0f, 0.0f, -0.5f, 0.5f, -2.0f};

	foc_hfi_init(&h, 0.26f, 0U, 0.0f);
	for (size_t k = 0; k < ARRAY_SIZE(vh); k++) {
		struct foc_ab u =
			foc_hfi_inject(&h, FOC_PI_F / 2.0f, foc_sincos(FOC_PI_F / 2.0f), vh[k]);

		zassert_within((double)u.beta, (double)expect[k], 1e-6, "k %zu", k);
		zassert_within((double)u.alpha, 0.0, 1e-6, "k %zu", k);
	}
}

/* eps vs the analytic curve over a turn; slope 1 at lock; independent of vh. */
ZTEST(foc_hfi, test_error_curve)
{
	const double lq[] = {807e-6, 577e-6, 236e-6};
	const float vhs[] = {1.0f, 4.0f};

	for (size_t li = 0; li < ARRAY_SIZE(lq); li++) {
		double ks = ks_of(LD, lq[li]);

		for (size_t vi = 0; vi < ARRAY_SIZE(vhs); vi++) {
			for (int n = 0; n < 36; n++) {
				double x = (n - 18) * PI_D / 18.0;
				double th = 0.4;
				float phi = (float)wrap(th - x);
				struct foc_hfi h;
				struct model m;
				struct foc_hfi_split r;

				foc_hfi_init(&h, (float)ks, 1U, 0.0f);
				model_init(&m, LD, lq[li], th, 1U);

				float eps = run_fixed(&h, &m, phi, vhs[vi], 0.0, 8, &r);
				double ref = fmax(-1.0, fmin(1.0, eps_ref(ks, x)));

				zassert_within((double)eps, ref, 1e-4,
					       "ks %.3f vh %.0f x %.1f deg: %f vs %f", ks,
					       (double)vhs[vi], x * 180.0 / PI_D, (double)eps, ref);
			}

			/* Slope at lock. */
			struct foc_hfi h;
			struct model m;
			struct foc_hfi_split r;
			const double x = 0.01;

			foc_hfi_init(&h, (float)ks, 1U, 0.0f);
			model_init(&m, LD, lq[li], x, 1U);

			float eps = run_fixed(&h, &m, 0.0f, vhs[vi], 0.0, 8, &r);

			zassert_within((double)eps / x, 1.0, 0.02, "ks %.3f: slope %f", ks,
				       (double)eps / x);
		}
	}
}

ZTEST(foc_hfi, test_error_rejected)
{
	struct foc_hfi h;
	struct model m;
	struct foc_hfi_split r;
	const float bad_ks[] = {0.0f, 0.005f, -0.005f, 0.95f, -1.0f, 1.0f, NAN, INFINITY};

	/* Saliency outside the accepted range: always 0. */
	for (size_t k = 0; k < ARRAY_SIZE(bad_ks); k++) {
		foc_hfi_init(&h, bad_ks[k], 1U, 0.0f);
		model_init(&m, LD, LQ, 0.3, 1U);
		zassert_equal(run_fixed(&h, &m, 0.0f, 2.0f, 0.0, 8, &r), 0.0f, "ks %f",
			      (double)bad_ks[k]);
	}
	/* Along-axis response below di_min (1 A/V at 2 V; response ~0.15 A): 0. */
	foc_hfi_init(&h, 0.26f, 1U, 1.0f);
	model_init(&m, LD, LQ, 0.3, 1U);
	zassert_equal(run_fixed(&h, &m, 0.0f, 2.0f, 0.0, 8, &r), 0.0f);
	/* Response against the injection (wrong pairing): 0, not a wrong angle. */
	foc_hfi_init(&h, 0.26f, 1U, 0.0f);
	model_init(&m, LD, LQ, 0.3, 2U);
	zassert_equal(run_fixed(&h, &m, 0.0f, 2.0f, 0.0, 8, &r), 0.0f);
	/* Large error saturates at +-1 (history axis 0). */
	zassert_equal(foc_hfi_error(&h, (struct foc_ab){1e-6f, 1.0f}), 1.0f);
	zassert_equal(foc_hfi_error(&h, (struct foc_ab){1e-6f, -1.0f}), -1.0f);
}

/*
 * Closed loop: inject along the PLL angle, PLL on eps. Returns the angle
 * after n cycles; the rotor turns at w (rad/s electrical) from th0.
 */
static double run_lock(double th0, double w, float th_hat0, int n, double *err_max_tail)
{
	struct foc_hfi h;
	struct foc_pll p;
	struct model m;
	const float vh = 2.0f;

	foc_hfi_init(&h, (float)ks_of(LD, LQ), 1U, 0.25f * (float)(TS / LQ));
	foc_pll_init(&p, foc_gains_pll(50.0f), (float)TS, 3000.0f, 0.1f);
	foc_pll_reset(&p, th_hat0, 0.0f);
	model_init(&m, LD, LQ, th0, 1U);
	*err_max_tail = 0.0;
	for (int k = 0; k < n; k++) {
		struct foc_hfi_split r = foc_hfi_split(&h, model_sample(&m));

		if (r.hf_valid != 0U) {
			foc_pll_step_err(&p, foc_hfi_error(&h, r.hf), foc_hfi_axis(&h));
		} else {
			foc_pll_step_err(&p, 0.0f, p.theta + p.omega * p.ts);
		}
		struct foc_ab u = foc_hfi_inject(&h, p.theta, foc_sincos(p.theta), vh);

		model_period(&m, u.alpha, u.beta);
		m.th = wrap(m.th + w * TS);
		if (k >= n - 2000) {
			*err_max_tail = fmax(*err_max_tail, fabs(wrap((double)p.theta - m.th)));
		}
	}
	return wrap((double)p.theta - m.th);
}

ZTEST(foc_hfi, test_pll_lock)
{
	const double th0 = 1.0;
	const double deg = PI_D / 180.0;
	double tail;

	/* Within +-90 deg: locks on the rotor d axis. */
	zassert_within(run_lock(th0, 0.0, (float)(th0 - 80.0 * deg), 4000, &tail), 0.0, 0.2 * deg);
	zassert_within(run_lock(th0, 0.0, (float)(th0 + 80.0 * deg), 4000, &tail), 0.0, 0.2 * deg);
	/* Beyond 90 deg: locks on the opposite axis (the polarity ambiguity). */
	zassert_within(fabs(run_lock(th0, 0.0, (float)(th0 - 100.0 * deg), 4000, &tail)), PI_D,
		       0.2 * deg);
	/* Slow rotation (50 rad/s el, ~43 rpm on 11 pole pairs) is tracked without lag. */
	(void)run_lock(th0, 50.0, (float)th0, 8000, &tail);
	zassert_true(tail < 0.5 * deg, "tail %f deg", tail / deg);
	(void)run_lock(th0, -50.0, (float)th0, 8000, &tail);
	zassert_true(tail < 0.5 * deg, "tail %f deg", tail / deg);
}

ZTEST(foc_hfi, test_pll_step_err)
{
	struct foc_pll p;

	foc_pll_init(&p, foc_gains_pll(50.0f), (float)TS, 3000.0f, 0.1f);
	foc_pll_reset(&p, 0.5f, 100.0f);
	/* Reference axis 0.1 rad ahead of the advanced estimate, err 0: loop error 0.1. */
	foc_pll_step_err(&p, 0.0f, 0.5f + 100.0f * (float)TS + 0.1f);
	zassert_within((double)p.err, 0.1, 1e-5);
	zassert_true(p.omega > 100.0f);
	/* Wraps across +-pi. */
	foc_pll_reset(&p, 3.1f, 0.0f);
	foc_pll_step_err(&p, 0.0f, -3.1f);
	zassert_within((double)p.err, 2.0 * PI_D - 6.2, 1e-5);
	/* Saturates; does not flip with the direction. */
	foc_pll_reset(&p, 0.0f, -100.0f);
	foc_pll_step_err(&p, 5.0f, p.theta);
	zassert_equal(p.err, 1.0f);
	/* Non-finite: coast. */
	foc_pll_reset(&p, 0.5f, 100.0f);
	foc_pll_step_err(&p, NAN, 0.0f);
	zassert_equal(p.err, 0.0f);
	zassert_equal(p.omega, 100.0f);
	foc_pll_step_err(&p, 0.1f, INFINITY);
	zassert_equal(p.err, 0.0f);
	zassert_equal(p.omega, 100.0f);
	zassert_equal(p.f_err, 0.0f);
}

ZTEST_SUITE(foc_hfi, NULL, NULL, NULL, NULL, NULL);
