/*
 * SPDX-License-Identifier: MIT
 *
 * Startup, speed and position sequencer in fixed point (thread side), the
 * integer counterpart of lib/foc/seq.c: same states, rules and laws (see
 * struct foc_seq_cfg in pmsm/foc.h), units as in pmsm/foc_fixed.h
 * (electrical per-unit speeds, foc_pos positions, steps). Integers only;
 * the 64-bit divisions run at init and in the 1 kHz step, never per PWM
 * cycle.
 */

#include <stdbool.h>
#include <stddef.h>

#include <pmsm/foc_fixed.h>

/* Largest |obs_e|, speed x steps (Q3.28): far beyond any real error. */
#define OBS_E_MAX ((int64_t)1 << 50)
/* Largest result of g_mul64(), so sums of a few stay in int64_t. */
#define MUL64_MAX ((int64_t)1 << 62)

/*
 * ---- Gain arithmetic (init and the 1 kHz step) ----
 *
 * A gain is m 2^-sh. gnorm() brings an exact (m, sh) with a 64-bit mantissa
 * and any shift to the stored form, keeping as many mantissa bits as fit.
 */

static struct foc_q_gain gnorm(int64_t m, int sh)
{
	if (m == 0) {
		return FOC_Q_GAIN_ZERO;
	}
	/* At most 31 bits: shift right, rounding. */
	while (m >= ((int64_t)1 << 31) || m < -((int64_t)1 << 31) + 1) {
		m = (m + 1) >> 1;
		sh--;
	}
	/* Shift at least 1: the value is too large otherwise. */
	while (sh < 1) {
		if (m >= ((int64_t)1 << 30) || m <= -((int64_t)1 << 30)) {
			return (m > 0) ? FOC_Q_GAIN_MAX
				       : (struct foc_q_gain){.m = -INT32_MAX, .sh = 1};
		}
		m *= 2;
		sh++;
	}
	/* Use the bits: up to 31 of them, shift at most 62. */
	while (m < ((int64_t)1 << 30) && m > -((int64_t)1 << 30) && sh < 62) {
		m *= 2;
		sh++;
	}
	/* A tiny value: fewer bits, then 0. */
	while (sh > 62) {
		m = (m + 1) >> 1;
		sh--;
		if (m == 0) {
			return FOC_Q_GAIN_ZERO;
		}
	}
	return (struct foc_q_gain){.m = (int32_t)m, .sh = (uint8_t)sh};
}

/* The gain of value x (per unit). */
static struct foc_q_gain gq(foc_q x)
{
	return gnorm(x, FOC_Q_FRAC);
}

static struct foc_q_gain gmul(struct foc_q_gain a, struct foc_q_gain b)
{
	return gnorm((int64_t)a.m * b.m, (int)a.sh + (int)b.sh);
}

/* a / b; b = 0 saturates by the sign of a. */
static struct foc_q_gain gdiv(struct foc_q_gain a, struct foc_q_gain b)
{
	if (b.m == 0) {
		return (a.m == 0) ? FOC_Q_GAIN_ZERO
				  : ((a.m > 0) ? FOC_Q_GAIN_MAX
					       : (struct foc_q_gain){.m = -INT32_MAX, .sh = 1});
	}
	return gnorm(((int64_t)a.m * ((int64_t)1 << 31)) / b.m, (int)a.sh - (int)b.sh + 31);
}

/* g x for a 64-bit x, rounded, saturating at +-MUL64_MAX. */
static int64_t gmul64(struct foc_q_gain g, int64_t x)
{
	int sh = g.sh;

	x = (x > MUL64_MAX) ? MUL64_MAX : ((x < -MUL64_MAX) ? -MUL64_MAX : x);
	/* |x| < 2^32 keeps m x below 2^63. */
	while (x >= ((int64_t)1 << 32) || x <= -((int64_t)1 << 32)) {
		x /= 2;
		sh--;
	}

	int64_t p = (int64_t)g.m * x;

	if (sh > 0) {
		return (p + ((int64_t)1 << (sh - 1))) >> sh;
	}
	if (p > (MUL64_MAX >> -sh)) {
		return MUL64_MAX;
	}
	if (p < -(MUL64_MAX >> -sh)) {
		return -MUL64_MAX;
	}
	return p * ((int64_t)1 << -sh);
}

/* g x as foc_q, saturating. */
static foc_q gmulq(struct foc_q_gain g, int64_t x)
{
	return foc_q_sat(gmul64(g, x));
}

/* floor(sqrt(x)). */
static uint64_t isqrt64(uint64_t x)
{
	uint64_t r = 0U;
	uint64_t bit = (uint64_t)1 << 62;

	while (bit > x) {
		bit >>= 2;
	}
	while (bit != 0U) {
		if (x >= r + bit) {
			x -= r + bit;
			r = (r >> 1) + bit;
		} else {
			r >>= 1;
		}
		bit >>= 2;
	}
	return r;
}

/* exp(-x) for x >= 0, Q3.28 (init only). */
static foc_q exp_neg(foc_q x)
{
	const int64_t ln2 = FOC_Q(0.69314718055994531);

	if (x <= 0) {
		return FOC_Q_ONE;
	}

	int64_t k = x / ln2;

	if (k >= 30) {
		return 0;
	}

	/* Taylor series of exp(-r), r in [0, ln 2), in Q2.30. */
	int64_t r = ((int64_t)x - k * ln2) * 4;
	int64_t term = (int64_t)1 << 30;
	int64_t sum = term;

	for (int i = 1; i <= 14; i++) {
		term = -((term * r) >> 30) / i;
		sum += term;
	}
	return (foc_q)(((sum >> k) + 2) >> 2);
}

/*
 * 2 pi / 2^32 * 2^28: Q3.28 radians per angle unit (gains from angle units
 * to Q3.28 values carry the 2^28).
 */
static struct foc_q_gain rad_per_unit(void)
{
	return gnorm(1686629713, 60 - FOC_Q_FRAC);
}

/* Clamp a 64-bit value. */
static int64_t clamp64(int64_t x, int64_t lo, int64_t hi)
{
	return (x > hi) ? hi : ((x < lo) ? lo : x);
}

/* a + b of positions, modulo 2^64 as the turn counter wraps (no signed overflow). */
static foc_pos pos_add(foc_pos a, int64_t b)
{
	return (foc_pos)((uint64_t)a + (uint64_t)b);
}

static int64_t abs64(int64_t x)
{
	return (x < 0) ? -x : x;
}

static foc_q nonneg(foc_q x)
{
	return (x > 0) ? x : 0;
}

/* ---- Gains and settings ---- */

void foc_gains_speed(struct foc_q_gain k_acc, struct foc_q_gain ts, foc_q bw, struct foc_q_gain *kp,
		     struct foc_q_gain *ki_ts)
{
	if (k_acc.m <= 0 || ts.m <= 0 || bw <= 0) {
		*kp = FOC_Q_GAIN_ZERO;
		*ki_ts = FOC_Q_GAIN_ZERO;
		return;
	}

	/* Crossover in radians per step. */
	struct foc_q_gain th = gmul(gq(bw), ts);

	*kp = gdiv(th, k_acc);
	*ki_ts = gmul(gmul(*kp, th), gnorm(1, 2));
}

/* Angle per step of the crossover bw (bw ts), Q3.28, saturating. */
static foc_q step_angle(const struct foc_seq *s, foc_q bw)
{
	return gmulq(s->ts, nonneg(bw));
}

void foc_seq_set_speed_filter(struct foc_seq *s, foc_q bw)
{
	/* Exact discretisation of the first-order pole; 0: no filter. */
	foc_q a = FOC_Q_ONE - exp_neg(step_angle(s, bw));

	s->a_wfb = (a > 0 && a <= FOC_Q_ONE) ? a : FOC_Q_ONE;
}

/*
 * Observer gains for all three poles at bw: false (zero) when off. Exact
 * discrete pole placement, all three at p = exp(-bw ts), for the rotor
 * model per step (speed change k_acc (i + d)) predicted over the step and
 * corrected by the position error in speed x steps: g1 = 1 - p^3,
 * g2 = 3 (1 - p)^2 (1 + p) / 2, g3 = (1 - p)^3 / k_acc (lib/foc/seq.c with
 * ts as the time unit).
 */
static bool obs_gains(const struct foc_seq *s, foc_q bw, struct foc_q_gain *g)
{
	foc_q th = step_angle(s, bw);
	bool on = s->k_acc.m > 0 && th > 0 && th <= FOC_Q(1.2566370614359172);
	foc_q p = exp_neg(th);
	foc_q q = FOC_Q_ONE - p;
	foc_q p3 = foc_q_mul(foc_q_mul(p, p), p);
	foc_q q2 = foc_q_mul(q, q);

	g[0] = gq(FOC_Q_ONE - p3);
	g[1] = gq(foc_q_mul(foc_q_mul(FOC_Q(1.5), q2), FOC_Q_ONE + p));
	g[2] = gdiv(gq(foc_q_mul(q2, q)), s->k_acc);
	/* Underflow (tiny bw): off. */
	on = on && g[0].m > 0 && g[1].m > 0 && g[2].m > 0;
	if (!on) {
		g[0] = FOC_Q_GAIN_ZERO;
		g[1] = FOC_Q_GAIN_ZERO;
		g[2] = FOC_Q_GAIN_ZERO;
	}
	return on;
}

void foc_seq_set_observer(struct foc_seq *s, foc_q bw)
{
	s->obs_on = obs_gains(s, bw, s->obs_g) ? 1U : 0U;
}

void foc_seq_set_observer_feedback(struct foc_seq *s, foc_q bw)
{
	s->obs_fb = obs_gains(s, bw, s->obs_gl) ? 1U : 0U;
}

void foc_seq_set_gains(struct foc_seq *s, foc_q bw_speed, foc_q bw_pos)
{
	struct foc_q_gain kp, ki;
	foc_q integ = s->speed.integ;

	foc_gains_speed(s->k_acc, s->ts, bw_speed, &kp, &ki);
	foc_pi_init(&s->speed, kp, ki);
	s->speed.integ = integ;
	if (s->hfi != 0U) {
		/* w = bw e_rad. */
		s->k_pos = (bw_pos > 0) ? gmul(gq(bw_pos), rad_per_unit()) : FOC_Q_GAIN_ZERO;
	}
}

void foc_seq_init(struct foc_seq *s, const struct foc_seq_cfg *cfg)
{
	*s = (struct foc_seq){0};
	s->ts = (cfg->ts.m > 0) ? cfg->ts : FOC_Q_GAIN_ZERO;
	s->ts_us = cfg->ts_us;
	s->k_acc = (cfg->k_acc.m > 0) ? cfg->k_acc : FOC_Q_GAIN_ZERO;
	s->k_ff = (s->k_acc.m > 0) ? gdiv(gq(FOC_Q_ONE), s->k_acc) : FOC_Q_GAIN_ZERO;
	s->a2w = (s->ts.m > 0) ? gdiv(rad_per_unit(), s->ts) : FOC_Q_GAIN_ZERO;
	s->w2a = (s->ts.m > 0) ? gdiv(s->ts, rad_per_unit()) : FOC_Q_GAIN_ZERO;
	/* 1..2^16: pp 2^32 (the mechanical period) stays below 2^48. */
	s->pp = (cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U;
	s->pp = (s->pp < 65536U) ? s->pp : 65535U;
	s->i_max = nonneg(cfg->i_max);
	s->i_max_cfg = s->i_max;
	s->i_start = nonneg(cfg->i_start);
	s->t_align = cfg->t_align;
	s->accel_start = nonneg(cfg->accel_start);
	s->w_max = nonneg(cfg->w_max);
	/* At most the top speed, so the clamps below stay ordered. */
	s->w_handover = foc_q_min(nonneg(cfg->w_handover), s->w_max);
	s->accel = nonneg(cfg->accel);
	s->hfi = (cfg->hfi != 0U) ? 1U : 0U;
	s->t_lock = cfg->t_lock;
	s->i_pol = nonneg(cfg->i_pol);
	s->t_pol_ramp = cfg->t_pol_ramp;
	s->t_pol_meas = cfg->t_pol_meas;
	s->dir = 1;
	s->state = FOC_STATE_STOP;
	s->cmd.state = FOC_STATE_STOP;
	s->k_pos = FOC_Q_GAIN_ZERO;
	foc_seq_set_gains(s, cfg->bw_speed, cfg->bw_pos);
	s->lag = clamp64(cfg->lag, 0, FOC_SEQ_POS_MAX);
	s->mode = FOC_SEQ_SPEED;
	s->w_move = s->w_max;
	foc_seq_set_detent(s, cfg->detent);
	foc_seq_set_detent_mech(s, cfg->detent_m);
	foc_seq_set_speed_filter(s, cfg->bw_wfb);
	foc_seq_set_observer(s, cfg->bw_obs);
	foc_seq_set_observer_feedback(s, cfg->bw_obs_loop);
}

/* ---- Observer ---- */

/*
 * One observer step after measure(): predict over the step with what the
 * rotor was given (i_acc), then correct with the measured position. The
 * position is kept as its difference from pos, in speed x steps.
 */
static void observe(struct foc_seq *s)
{
	bool loop = s->obs_fb != 0U && s->mode != FOC_SEQ_CURRENT;
	const struct foc_q_gain *g = loop ? s->obs_gl : s->obs_g;

	if (g[0].m <= 0) {
		/* Off: start again from the measured speed when switched on. */
		s->w_obs = s->w_fb;
		s->obs_e = 0;
		s->d_obs = 0;
		return;
	}

	foc_q acc = gmulq(s->k_acc, (int64_t)s->i_acc + s->d_obs);

	s->obs_e += (int64_t)s->w_obs - s->w_meas + acc / 2;
	s->w_obs = foc_q_add(s->w_obs, acc);

	int64_t e = -s->obs_e;
	foc_q w_lim = foc_q_add(s->w_max, s->w_max);
	foc_q d_lim = foc_q_mul_int(s->i_max, 4);

	s->obs_e = clamp64(s->obs_e + gmul64(g[0], e), -OBS_E_MAX, OBS_E_MAX);
	s->w_obs = foc_q_clamp(foc_q_sat((int64_t)s->w_obs + gmul64(g[1], e)), -w_lim, w_lim);
	s->d_obs = foc_q_clamp(foc_q_sat((int64_t)s->d_obs + gmul64(g[2], e)), -d_lim, d_lim);
}

/* ---- Detent tables and fits ---- */

static void set_table(struct foc_seq *s, struct foc_harm *dst, const struct foc_harm *h,
		      unsigned int count, unsigned int n_max)
{
	for (unsigned int k = 0; k < count; k++) {
		bool ok = h[k].n > 0U && h[k].n <= n_max;

		dst[k] = ok ? (struct foc_harm){.n = h[k].n,
						.a = foc_q_clamp(h[k].a, -s->i_max, s->i_max),
						.b = foc_q_clamp(h[k].b, -s->i_max, s->i_max)}
			    : (struct foc_harm){0};
	}
}

void foc_seq_set_detent(struct foc_seq *s, const struct foc_harm *h)
{
	set_table(s, s->detent, h, FOC_HARM_MAX, FOC_HARM_ORDER_MAX);
}

static void fit_start(struct foc_harm_fit *f, const unsigned int *n, unsigned int n_max)
{
	unsigned int o[FOC_HARM_MAX];

	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		o[k] = (n[k] <= n_max) ? n[k] : 0U;
	}
	foc_harm_fit_init(f, o);
}

void foc_seq_fit_start(struct foc_seq *s, const unsigned int *n)
{
	fit_start(&s->fit, n, FOC_HARM_ORDER_MAX);
	s->fit_on = 1U;
}

void foc_seq_fit_stop(struct foc_seq *s, struct foc_harm *h, unsigned int *count)
{
	s->fit_on = 0U;
	foc_harm_fit_get(&s->fit, h);
	if (count != NULL) {
		*count = s->fit.count;
	}
}

void foc_seq_set_detent_mech(struct foc_seq *s, const struct foc_harm *h)
{
	set_table(s, s->detent_m, h, FOC_SEQ_MECH_MAX, FOC_SEQ_MECH_ORDER_MAX);
	/* Set in a frame: taken to be in it; before the first RUN: to be placed. */
	s->mech_placed = s->mech_ok;
}

void foc_seq_fit_start_mech(struct foc_seq *s, const unsigned int *n)
{
	fit_start(&s->fit_m, n, FOC_SEQ_MECH_ORDER_MAX);
	s->fit_m_on = 1U;
}

void foc_seq_fit_stop_mech(struct foc_seq *s, struct foc_harm *h, unsigned int *count)
{
	s->fit_m_on = 0U;
	foc_harm_fit_get(&s->fit_m, h);
	if (count != NULL) {
		*count = s->fit_m.count;
	}
}

/* The candidates in use: one per electrical period of a turn. */
static unsigned int align_n(const struct foc_seq *s)
{
	return (s->pp < FOC_SEQ_ALIGN_MAX) ? s->pp : FOC_SEQ_ALIGN_MAX;
}

void foc_seq_mech_align_start(struct foc_seq *s, const struct foc_harm *h)
{
	unsigned char placed = s->mech_placed;

	foc_seq_set_detent_mech(s, h);
	s->mech_placed = placed;
	for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
		s->align_h[k] = s->detent_m[k];
		s->detent_m[k] = (struct foc_harm){0};
	}

	unsigned int nc = align_n(s);

	for (unsigned int k = 0; k < FOC_SEQ_ALIGN_MAX; k++) {
		/* k / nc of a turn. */
		s->align_rot[k] = foc_q_sincos((foc_ang)(((uint64_t)(k % nc) << 32) / nc));
		s->align_c[k] = 0;
		s->align_p[k] = 0;
		s->align_ps[k] = 0;
		s->align_pf[k] = 0;
	}
	s->align_xf = 0;
	s->align_x = 0;
	s->align_xs = 0;
	s->align_n = 0U;
	s->align_wait = 0U;
	s->align_on = 1U;
}

/* Q3.28 product in 64 bits. */
static int64_t mul64(foc_q a, foc_q b)
{
	return ((int64_t)a * b) >> FOC_Q_FRAC;
}

/* Correlate x at the mechanical angle th with the terms placed at each candidate. */
static void align_add(struct foc_seq *s, foc_ang th, foc_q x)
{
	unsigned int nc = align_n(s);
	/* min(ts / tau, 1) */
	uint64_t gu = ((uint64_t)s->ts_us << FOC_Q_FRAC) / FOC_SEQ_ALIGN_TAU_US;
	foc_q g = (gu < (uint64_t)FOC_Q_ONE) ? (foc_q)gu : FOC_Q_ONE;
	/* The first 4 time constants only settle the filters. */
	bool use = s->align_on >= 2U;

	s->align_xf = foc_q_add(s->align_xf, foc_q_mul(g, foc_q_sub(x, s->align_xf)));
	x = s->align_xf;

	/*
	 * Each order once at th; candidate c shifts its phase by n c / nc of a
	 * turn, a rotation from the table: a cos(u + d) + b sin(u + d) = A cos d
	 * + B sin d.
	 */
	foc_q ca[FOC_SEQ_MECH_MAX], cb[FOC_SEQ_MECH_MAX];
	unsigned int cn[FOC_SEQ_MECH_MAX];

	for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
		const struct foc_harm *h = &s->align_h[k];
		struct foc_q_sincos sc = (h->n != 0U) ? foc_q_sincos((foc_ang)(h->n * th))
						      : (struct foc_q_sincos){0};

		ca[k] = foc_q_sat(mul64(h->a, sc.cos) + mul64(h->b, sc.sin));
		cb[k] = foc_q_sat(mul64(h->b, sc.cos) - mul64(h->a, sc.sin));
		cn[k] = h->n % nc;
	}
	for (unsigned int c = 0; c < nc; c++) {
		int64_t p = 0;

		for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
			const struct foc_q_sincos r = s->align_rot[(cn[k] * c) % nc];

			p += mul64(ca[k], r.cos) + mul64(cb[k], r.sin);
		}
		s->align_pf[c] = foc_q_add(s->align_pf[c],
					   foc_q_mul(g, foc_q_sub(foc_q_sat(p), s->align_pf[c])));
		p = s->align_pf[c];
		if (use) {
			s->align_c[c] += mul64(x, (foc_q)p);
			s->align_p[c] += mul64((foc_q)p, (foc_q)p);
			s->align_ps[c] += p;
		}
	}
	if (use) {
		if (s->align_n < INT32_MAX) {
			s->align_x += mul64(x, x);
			s->align_xs += x;
			s->align_n++;
		}
	} else {
		s->align_wait++;
		if ((uint64_t)s->align_wait * s->ts_us >= 4U * FOC_SEQ_ALIGN_TAU_US) {
			s->align_on = 2U;
		}
	}
}

/*
 * Correlation cv / sqrt(vp vx) of per-sample (co)variances, Q3.28; -2 when
 * a variance is not positive.
 */
static foc_q correlation(int64_t cv, int64_t vp, int64_t vx)
{
	if (vp <= 0 || vx <= 0) {
		return FOC_Q(-2.0);
	}

	/* sqrt of each in Q3.28 (each variance is below 64 per unit squared). */
	int64_t sp = (vp < ((int64_t)1 << 34)) ? (int64_t)isqrt64((uint64_t)vp << FOC_Q_FRAC)
					       : ((int64_t)1 << 31);
	int64_t sx = (vx < ((int64_t)1 << 34)) ? (int64_t)isqrt64((uint64_t)vx << FOC_Q_FRAC)
					       : ((int64_t)1 << 31);
	int64_t den = (sp * sx) >> FOC_Q_FRAC;

	if (den <= 0) {
		return FOC_Q(-2.0);
	}
	cv = clamp64(cv, -((int64_t)1 << 34), (int64_t)1 << 34);
	return foc_q_sat((cv * FOC_Q_ONE) / den);
}

int foc_seq_mech_align_stop(struct foc_seq *s, foc_q *corr)
{
	unsigned int nc = align_n(s);
	int best = -1;
	foc_q r1 = FOC_Q(-2.0);

	if (s->align_on == 0U) {
		return -1;
	}
	s->align_on = 0U;

	/*
	 * Correlation without the means: a short sweep holds few periods, the
	 * friction (a step at the reversal) must not pass for a term. Means
	 * first, so nothing is squared beyond the per-unit range.
	 */
	int64_t n = (s->align_n > 0U) ? (int64_t)s->align_n : 1;
	int64_t mx = s->align_xs / n;
	int64_t vx = s->align_x / n - ((mx * mx) >> FOC_Q_FRAC);

	for (unsigned int c = 0; c < nc; c++) {
		int64_t mp = s->align_ps[c] / n;
		int64_t vp = s->align_p[c] / n - ((mp * mp) >> FOC_Q_FRAC);
		int64_t cv = s->align_c[c] / n - ((mx * mp) >> FOC_Q_FRAC);
		foc_q r = correlation(cv, vp, vx);

		if (r > r1) {
			r1 = r;
			best = (int)c;
		}
	}
	if (r1 <= FOC_Q(-2.0)) {
		best = -1;
	}
	if (best >= 0) {
		/* Frame position (old) = frame position (new) + best electrical turns. */
		uint64_t period = (uint64_t)s->pp << 32;

		int64_t m = (int64_t)((s->mech_off + foc_pos_make((uint32_t)best, 0U)) %
				      (int64_t)period);

		s->mech_off = (m < 0) ? m + (int64_t)period : m;
		s->mech_last = pos_add(s->pos, s->mech_off);
		s->mech_placed = 1U;
	}
	for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
		s->detent_m[k] = s->align_h[k];
	}
	if (corr != NULL) {
		*corr = (best >= 0) ? r1 : 0;
	}
	return best;
}

/* ---- Detent feedforward ---- */

/*
 * Sum of the faded orders of tab at the angle theta, advancing adv angle
 * units per step: each order fades from full weight at 1/16 of its period
 * per step to none at 1/8, so the step never aliases it.
 */
static int64_t harm_faded(const struct foc_harm *tab, unsigned int count, foc_ang theta,
			  uint64_t adv)
{
	int64_t x = 0;

	for (unsigned int k = 0; k < count; k++) {
		const struct foc_harm *h = &tab[k];

		if (h->n == 0U) {
			continue;
		}

		/* g = (2^29 - n adv) / 2^28, clamped to [0, 1], in Q3.28. */
		uint64_t na = (adv < ((uint64_t)1 << 32)) ? (uint64_t)h->n * adv : UINT64_MAX;

		if (na >= ((uint64_t)1 << 29)) {
			continue;
		}

		int64_t g = (int64_t)(((uint64_t)1 << 29) - na);

		g = (g > FOC_Q_ONE) ? FOC_Q_ONE : g;

		struct foc_q_sincos sc = foc_q_sincos((foc_ang)(h->n * theta));
		int64_t v = mul64(h->a, sc.cos) + mul64(h->b, sc.sin);

		x += (g * v) >> FOC_Q_FRAC;
	}
	return x;
}

/* Mechanical angle (2^32 a mechanical turn) of the frame position m (electrical units). */
static foc_ang mech_angle(const struct foc_seq *s, foc_pos m)
{
	uint64_t period = (uint64_t)s->pp << 32;
	int64_t r = m % (int64_t)period;

	if (r < 0) {
		r += (int64_t)period;
	}
	return (foc_ang)((uint64_t)r / s->pp);
}

/* Angle units per step of the speed w (signed). */
static int64_t step_of(const struct foc_seq *s, foc_q w)
{
	return gmul64(s->w2a, w);
}

/*
 * Detent feedforward at the electrical angle theta with the electrical speed
 * w_e, plus the mechanical orders at the mechanical angle half a step ahead.
 */
static foc_q detent_eval(struct foc_seq *s, foc_ang theta, foc_q w_e)
{
	int64_t adv = step_of(s, w_e);
	uint64_t aadv = (uint64_t)abs64(adv);
	int64_t x = harm_faded(s->detent, FOC_HARM_MAX, theta, aadv);
	int64_t xm = 0;

	if (s->mech_ok != 0U && s->mech_placed != 0U) {
		foc_ang th_m = mech_angle(s, pos_add(s->pos, s->mech_off + adv / 2));

		xm = harm_faded(s->detent_m, FOC_SEQ_MECH_MAX, th_m, aadv / s->pp);
		xm = clamp64(xm, -(int64_t)s->i_max, s->i_max);
	}
	/* The mechanical part on its own: the fits subtract the electrical rest. */
	s->i_det_m = (foc_q)xm;
	return foc_q_clamp(foc_q_sat(x + xm), -s->i_max, s->i_max);
}

/* Keep the mechanical frame: the position at this RUN step and its electrical angle. */
static void mech_track(struct foc_seq *s, foc_pos fb)
{
	s->mech_last = pos_add(s->pos, s->mech_off);
	s->th_last = (foc_ang)fb;
}

/* ---- Commands ---- */

/* v1: target in the start direction, in [w_handover, w_max]; HFI: [-w_max, w_max]. */
static foc_q clamp_target(const struct foc_seq *s, foc_q w)
{
	if (s->hfi != 0U) {
		return foc_q_clamp(w, -s->w_max, s->w_max);
	}

	foc_q m = foc_q_clamp((s->dir > 0) ? w : foc_q_neg(w), s->w_handover, s->w_max);

	return (s->dir > 0) ? m : -m;
}

void foc_seq_start(struct foc_seq *s, foc_q w)
{
	if (s->state != FOC_STATE_STOP) {
		return;
	}
	s->dir = (w < 0) ? -1 : 1;
	s->target = clamp_target(s, w);
	s->run = 1U;
	s->mode = FOC_SEQ_SPEED;
	s->origin_set = 0U;
}

void foc_seq_set_speed(struct foc_seq *s, foc_q w)
{
	s->target = clamp_target(s, w);
	s->mode = FOC_SEQ_SPEED;
}

bool foc_seq_set_position(struct foc_seq *s, foc_pos pos, foc_q w)
{
	if (!foc_seq_has_position(s)) {
		return false;
	}
	s->pos_target = clamp64(pos, -FOC_SEQ_POS_MAX, FOC_SEQ_POS_MAX);
	s->w_move = (w > 0) ? foc_q_min(w, s->w_max) : s->w_max;
	s->mode = FOC_SEQ_POSITION;
	return true;
}

void foc_seq_derate(struct foc_seq *s, foc_q k)
{
	/* Exact at 1 (foc_q_mul() keeps 24 bits under FOC_Q_FAST). */
	s->i_max = (k >= FOC_Q_ONE) ? s->i_max_cfg
				    : foc_q_mul(s->i_max_cfg, foc_q_clamp(k, 0, FOC_Q_ONE));
}

bool foc_seq_set_current(struct foc_seq *s, foc_q iq)
{
	if (!foc_seq_has_position(s)) {
		return false;
	}
	s->iq_target = foc_q_clamp(iq, -s->i_max, s->i_max);
	s->mode = FOC_SEQ_CURRENT;
	return true;
}

/* ---- RUN with the position loop ---- */

/*
 * Fastest speed that can still stop within |d| (angle units): with d_w =
 * |d| as a speed covered in one step and the speed change a per step, the
 * positive root of v^2 + a v - 2 a d_w = 0 (braking curve for discrete
 * steps, as lib/foc/seq.c; not discrete: h = 0, the continuous curve
 * sqrt(2 a d_w)). Saturates beyond the range.
 */
static foc_q brake_speed(const struct foc_seq *s, int64_t ad, foc_q a, bool discrete)
{
	int64_t dw = gmul64(s->a2w, ad);
	uint64_t h = discrete ? (uint64_t)a / 2U : 0U;

	if (a <= 0 || dw <= 0) {
		return 0;
	}
	if (dw > INT32_MAX) {
		return FOC_Q_MAX;
	}

	/* Q56 (exact): h^2 < 2^60, 2 a d_w < 2^63; the root is Q3.28. */
	uint64_t x = h * h + 2U * (uint64_t)a * (uint64_t)dw;

	return foc_q_sat((int64_t)isqrt64(x) - (int64_t)h);
}

/*
 * Next profile speed towards a stop at distance d (angle units), from speed
 * v; land is set when this step reaches the target exactly. Within eps of
 * the target and slow enough to stop: stop.
 */
static foc_q profile(const struct foc_seq *s, foc_q v, int64_t d, foc_q v_max, foc_q a, int64_t eps,
		     bool *land)
{
	foc_q vb = brake_speed(s, abs64(d), a, true);
	foc_q lim = foc_q_min(v_max, vb);
	foc_q vn = foc_q_clamp((d < 0) ? -lim : lim, foc_q_sub(v, a), foc_q_add(v, a));

	*land = false;
	if (abs64(d) <= eps && foc_q_abs(v) <= a) {
		return 0;
	}
	if (((vn > 0 && d > 0) || (vn < 0 && d < 0)) && abs64(step_of(s, vn)) >= abs64(d)) {
		*land = true;
		vn = gmulq(s->a2w, d);
	}
	return vn;
}

/*
 * Mean speed over the last step from the angle difference (exact average,
 * half a step of delay), its low-pass, the position, and the observer.
 */
static void measure(struct foc_seq *s, foc_pos fb)
{
	s->w_meas = gmulq(s->a2w, foc_pos_sub(fb, s->fb_prev));
	s->fb_prev = fb;
	s->w_fb = foc_q_add(s->w_fb, foc_q_mul(s->a_wfb, foc_q_sub(s->w_meas, s->w_fb)));
	s->pos = foc_pos_sub(fb, s->origin);
	observe(s);
}

/*
 * Current mode: i_q as set (none in the direction of motion beyond w_max)
 * plus the detent feedforward; the loops track the rotor for a bumpless
 * return.
 */
static void run_current(struct foc_seq *s, foc_pos fb, foc_q *iq)
{
	measure(s, fb);
	s->ref = fb;
	s->w_ref = foc_q_clamp(s->w_fb, -s->w_max, s->w_max);
	s->w_cmd = s->w_ref;
	s->i_ff = 0;
	s->pos_ref = s->pos;

	bool beyond = ((int64_t)s->iq_target * s->w_meas > 0) && foc_q_abs(s->w_meas) > s->w_max;
	foc_q i = beyond ? 0 : s->iq_target;

	s->i_det = detent_eval(s, (foc_ang)fb + (foc_ang)(step_of(s, s->w_meas) / 2), s->w_meas);
	mech_track(s, fb);
	s->speed.integ = i;
	*iq = foc_q_clamp(foc_q_add(i, s->i_det), -s->i_max, s->i_max);
	s->i_acc = foc_q_sub(*iq, s->i_det);
}

/* Resolution of the reference in angle units: two LSBs of speed per step, plus one. */
static int64_t pos_eps(const struct foc_seq *s)
{
	return gmul64(s->w2a, 2) + 1;
}

/* First RUN step with the controller in RUN: origin, frames, observer. */
static void origin_set(struct foc_seq *s, foc_pos fb)
{
	s->origin = fb;
	s->ref = fb;
	s->fb_prev = fb;
	s->w_fb = 0;
	s->origin_set = 1U;
	/*
	 * Mechanical frame, tied to the electrical angle: new after init (the
	 * electrical angle as frame position), on a restart carried over from
	 * the last RUN step (the rotor moved less than half an electrical
	 * period while stopped).
	 */
	s->mech_off = (s->mech_ok != 0U) ? s->mech_last + foc_ang_diff((foc_ang)fb, s->th_last)
					 : (foc_pos)foc_ang_diff((foc_ang)fb, 0U);
	s->pos = 0;
	s->obs_e = 0;
	s->w_obs = 0;
	s->d_obs = 0;
	s->i_acc = 0;
	s->mech_ok = 1U;
	mech_track(s, fb);
}

/*
 * RUN with the position loop: profile -> reference position -> square-root
 * position controller + profile speed -> speed PI + acceleration
 * feedforward -> i_q.
 */
static void run_position(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;
	foc_pos fb = foc_pos_make(st->turns, st->theta);

	c->i_ref.d = 0;
	if (s->origin_set == 0U) {
		/* Wait for the controller in RUN: a flip sent at RUN entry is then applied. */
		if (st->state != FOC_STATE_RUN) {
			c->i_ref.q = 0;
			return;
		}
		origin_set(s, fb);
	}

	foc_q w_old = s->w_ref;

	if (s->mode == FOC_SEQ_CURRENT) {
		run_current(s, fb, &c->i_ref.q);
		return;
	}

	bool land = false;

	if (s->mode == FOC_SEQ_POSITION) {
		int64_t d = s->pos_target - foc_pos_sub(s->ref, s->origin);

		s->w_ref = profile(s, s->w_ref, d, s->w_move, s->accel, pos_eps(s), &land);
	} else {
		s->w_ref = foc_q_add(
			s->w_ref, foc_q_clamp(foc_q_sub(s->target, s->w_ref), -s->accel, s->accel));
	}
	s->w_ref = foc_q_clamp(s->w_ref, -s->w_max, s->w_max);
	s->ref = land ? pos_add(s->origin, s->pos_target) : pos_add(s->ref, step_of(s, s->w_ref));

	int64_t e = clamp64(foc_pos_sub(s->ref, fb), -FOC_SEQ_POS_MAX, FOC_SEQ_POS_MAX);
	bool hold = s->mode == FOC_SEQ_POSITION || (s->target == 0 && s->w_ref == 0);

	if (!hold && abs64(e) > s->lag) {
		/* Drag the reference: a stalled rotor gets no catch-up move later. */
		e = (e < 0) ? -s->lag : s->lag;
		s->ref = pos_add(fb, e);
	}

	foc_q v_lim = (s->mode == FOC_SEQ_POSITION) ? s->w_move : s->w_max;
	int64_t ae = abs64(e);
	foc_q corr = foc_q_min(foc_q_min(gmulq(s->k_pos, ae), brake_speed(s, ae, s->accel, false)),
			       v_lim);
	foc_q v = foc_q_clamp(foc_q_add(s->w_ref, (e < 0) ? -corr : corr), -s->w_max, s->w_max);

	s->w_cmd = v;
	s->i_ff = foc_q_clamp(gmulq(s->k_ff, (int64_t)s->w_ref - w_old), -s->i_max, s->i_max);
	/* Speed feedback: the mean speed over the last step. */
	measure(s, fb);

	/*
	 * Detent feedforward at the angle half a step ahead (the command acts
	 * over the coming step), added to the current reference only.
	 */
	foc_ang th_ff = (foc_ang)fb + (foc_ang)(step_of(s, s->w_fb) / 2);

	s->i_det = detent_eval(s, th_ff, s->w_fb);

	foc_q i_add = foc_q_clamp(foc_q_add(s->i_ff, s->i_det), -s->i_max, s->i_max);
	foc_q fbw = (s->obs_fb != 0U) ? s->w_obs : s->w_fb;
	foc_q i_pi = foc_pi_step(&s->speed, foc_q_sub(v, fbw),
				 foc_q_sub(foc_q_neg(s->i_max), i_add), foc_q_sub(s->i_max, i_add));

	c->i_ref.q = foc_q_clamp(foc_q_add(i_pi, i_add), -s->i_max, s->i_max);
	if (s->fit_on != 0U) {
		/* What the rotor needs at this angle: all of i_q but the acceleration part. */
		foc_harm_fit_add(&s->fit, th_ff, foc_q_sub(c->i_ref.q, s->i_ff));
	}
	if (s->fit_m_on != 0U || s->align_on != 0U) {
		/* What the rotor needs beyond the electrical-order feedforward. */
		foc_ang th_m =
			mech_angle(s, pos_add(s->pos, s->mech_off + step_of(s, s->w_fb) / 2));
		foc_q x =
			foc_q_sub(foc_q_sub(c->i_ref.q, s->i_ff), foc_q_sub(s->i_det, s->i_det_m));

		if (s->fit_m_on != 0U) {
			foc_harm_fit_add(&s->fit_m, th_m, x);
		}
		if (s->align_on != 0U) {
			align_add(s, th_m, x);
		}
	}
	mech_track(s, fb);
	s->i_acc = foc_q_sub(c->i_ref.q, s->i_det);
	s->pos_ref = foc_pos_sub(s->ref, s->origin);
}

/* ---- States ---- */

static void enter(struct foc_seq *s, enum foc_state st)
{
	s->state = st;
	s->t = 0U;
}

/* Result of HF window id from the status: positive, else 0. */
static foc_q window(const struct foc_status *st, unsigned char id)
{
	bool ok = st->hf_meas == id && st->hf_n > 0U && st->hf_par > 0;

	return ok ? st->hf_par : 0;
}

static void fail(struct foc_seq *s, unsigned int bits)
{
	s->faults = bits;
	enter(s, FOC_STATE_FAULT);
	s->cmd = (struct foc_cmd){.state = FOC_STATE_FAULT};
}

/* x * num / den for 0 <= num <= den, den > 0. */
static foc_q frac(foc_q x, uint32_t num, uint32_t den)
{
	return (foc_q)(((int64_t)x * num) / den);
}

/* Polarity result: window 2 over window 1, or 0. */
static void pol_result(struct foc_seq *s, const struct foc_status *st)
{
	foc_q par = window(st, 2U);

	s->pol_ratio = (s->par_ref > 0 && par > 0) ? foc_q_div(par, s->par_ref) : 0;
}

/*
 * Polarity test, one-sided: window 1 at i_d = 0, ramp up, window 2 at
 * +i_pol, ramp down, decide, flip if the bias raised the incremental
 * inductance (the PLL sits on -d), then RUN from 0. A window's result is
 * read at the step that ends it: the status still holds that window.
 */
static void polarity_step(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;
	/* 64 bits: the sums of durations cannot wrap. */
	uint64_t m = s->t_pol_meas;
	uint64_t r = s->t_pol_ramp;
	uint32_t rr = (r > 0U) ? (uint32_t)r : 1U;
	uint64_t t = s->t;

	if (t < m) {
		c->hf_meas = 1U;
		c->i_ref.d = 0;
	} else if (t < m + r) {
		if (c->hf_meas == 1U) {
			s->par_ref = window(st, 1U);
		}
		c->hf_meas = 0U;
		c->i_ref.d = frac(s->i_pol, (uint32_t)(t - m), rr);
	} else if (t < 2U * m + r) {
		if (c->hf_meas == 1U) {
			/* No ramp: window 1 ends here. */
			s->par_ref = window(st, 1U);
		}
		c->hf_meas = 2U;
		c->i_ref.d = s->i_pol;
	} else if (t < 2U * m + 2U * r) {
		if (c->hf_meas == 2U) {
			pol_result(s, st);
		}
		c->hf_meas = 0U;
		c->i_ref.d = frac(s->i_pol, rr - (uint32_t)(t - 2U * m - r), rr);
	} else {
		if (c->hf_meas == 2U) {
			/* No ramp: window 2 ends here. */
			pol_result(s, st);
		}
		if (!(foc_q_abs(s->pol_ratio - FOC_Q_ONE) >= FOC_POL_MIN_CONTRAST &&
		      s->pol_ratio > 0)) {
			fail(s, FOC_FAULT_HFI);
			return;
		}
		/* Bias with the magnet flux saturates d further: larger response. */
		s->pol_flipped = (s->pol_ratio < FOC_Q_ONE) ? 1U : 0U;
		if (s->pol_flipped != 0U) {
			s->flip++;
		}
		foc_pi_reset(&s->speed, 0);
		s->w_ref = 0;
		s->origin_set = 0U;
		enter(s, FOC_STATE_RUN);
		*c = (struct foc_cmd){.state = FOC_STATE_RUN, .flip = s->flip};
	}
}

static void align_step(struct foc_seq *s)
{
	struct foc_cmd *c = &s->cmd;
	uint32_t ta = (s->t_align > 0U) ? s->t_align : 1U;
	uint64_t t = s->t;

	/* Ramp over the first half: no current step to kick the rotor. */
	c->i_ref.d = frac(s->i_start, (uint32_t)((2U * t < ta) ? 2U * t : ta), ta);
	/*
	 * Third quarter: turn the vector by 90 degrees in the start direction
	 * (a quarter turn over ta / 4 steps). A rotor at the dead point of the
	 * first half (180 degrees off) now sees full torque.
	 */
	if (2U * t > ta && 4U * t <= 3U * (uint64_t)ta) {
		foc_q w = gmulq(s->a2w, (int64_t)(((uint64_t)1 << 32) / ta));

		c->w_forced = (s->dir > 0) ? w : -w;
	} else {
		c->w_forced = 0;
	}
	if (s->t >= s->t_align) {
		enter(s, FOC_STATE_IF);
		c->state = FOC_STATE_IF;
		c->i_ref.d = s->i_start;
		c->w_forced = 0;
	}
}

static void if_step(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;
	foc_q w = foc_q_min(foc_q_add((s->dir > 0) ? s->w_forced : -s->w_forced, s->accel_start),
			    s->w_handover);

	s->w_forced = (s->dir > 0) ? w : -w;
	c->w_forced = s->w_forced;
	c->pll_hold = (w < s->w_handover / 2) ? 1U : 0U;
	if (w >= s->w_handover) {
		/* Torque-producing part of the I/f current, in the PLL frame. */
		foc_pi_reset(&s->speed,
			     foc_q_mul(s->i_start, foc_q_sincos((foc_ang)st->delta).sin));
		s->w_ref = s->w_forced;
		enter(s, FOC_STATE_RUN);
		*c = (struct foc_cmd){.state = FOC_STATE_RUN,
				      .i_ref.q = foc_q_clamp(s->speed.integ, -s->i_max, s->i_max)};
	}
}

const struct foc_cmd *foc_seq_step(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;

	if (st->state == FOC_STATE_FAULT && s->state != FOC_STATE_STOP) {
		/* Also catches a fault the controller raised before it saw our command. */
		if (s->state != FOC_STATE_FAULT) {
			s->faults = st->faults;
		}
		enter(s, FOC_STATE_FAULT);
	}
	if (s->run == 0U && s->state != FOC_STATE_STOP) {
		enter(s, FOC_STATE_STOP);
	}

	if (s->t < UINT32_MAX) {
		s->t++;
	}
	switch (s->state) {
	case FOC_STATE_STOP:
		*c = (struct foc_cmd){.state = FOC_STATE_STOP};
		/* Wait for the controller to be off too (it leaves FAULT on STOP). */
		if (s->run != 0U && st->state == FOC_STATE_STOP) {
			s->faults = 0U;
			s->w_forced = 0;
			if (s->hfi != 0U) {
				s->pol_flipped = 0U;
				s->pol_ratio = 0;
				enter(s, FOC_STATE_HF_LOCK);
				*c = (struct foc_cmd){.state = FOC_STATE_HF_LOCK, .flip = s->flip};
			} else {
				enter(s, FOC_STATE_ALIGN);
				*c = (struct foc_cmd){.state = FOC_STATE_ALIGN, .pll_hold = 1U};
			}
		}
		break;
	case FOC_STATE_HF_LOCK:
		if (s->t >= s->t_lock) {
			enter(s, FOC_STATE_POLARITY);
			*c = (struct foc_cmd){
				.state = FOC_STATE_POLARITY, .hf_meas = 1U, .flip = s->flip};
		}
		break;
	case FOC_STATE_POLARITY:
		polarity_step(s, st);
		break;
	case FOC_STATE_ALIGN:
		align_step(s);
		break;
	case FOC_STATE_IF:
		if_step(s, st);
		break;
	case FOC_STATE_RUN:
		if (foc_seq_has_position(s)) {
			run_position(s, st);
			break;
		}
		s->w_ref = foc_q_add(
			s->w_ref, foc_q_clamp(foc_q_sub(s->target, s->w_ref), -s->accel, s->accel));
		c->i_ref.d = 0;
		c->i_ref.q = foc_pi_step(&s->speed, foc_q_sub(s->w_ref, st->omega_f), -s->i_max,
					 s->i_max);
		break;
	default:
		*c = (struct foc_cmd){.state = FOC_STATE_FAULT};
		break;
	}
	/* The thread's speed average, for the cycle's HF schedule (foc_cmd.omega_f). */
	c->omega_f = st->omega_f;
	return c;
}
