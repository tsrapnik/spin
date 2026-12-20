/*
 * SPDX-License-Identifier: MIT
 *
 * Back-EMF PLL, see struct foc_pll in pmsm/foc.h.
 */

#include <pmsm/foc.h>

static float nonneg_or_zero(float x)
{
	return (x >= 0.0f && x <= FLT_MAX) ? x : 0.0f;
}

/* Shared PI part: err in [-1, 1], f_err the frequency-aid speed error. */
static void close_loop(struct foc_pll *p, float err, float f_err)
{
	p->err = err;
	p->f_err = foc_sanitizef(f_err, 2.0f * p->w_max);
	/* Frequency aid: pull the integrator by the measured speed error. */
	foc_pi_reset(&p->pi, p->pi.integ + p->k_f_ts * p->f_err);
	p->omega = foc_pi_step(&p->pi, err, -p->w_max, p->w_max);
}

void foc_pll_init(struct foc_pll *p, struct foc_pi_gains g, float ts, float w_max, float e_min)
{
	*p = (struct foc_pll){.sc = {.sin = 0.0f, .cos = 1.0f}};
	p->ts = nonneg_or_zero(ts);
	foc_pi_init(&p->pi, g, p->ts);
	p->w_max = nonneg_or_zero(w_max);
	/* Floor at FLT_MIN so the normalisation never divides by 0. */
	p->e_min = fmaxf(nonneg_or_zero(e_min), FLT_MIN);
	p->k_f_ts = foc_sanitizef(FOC_PLL_FLL_RATIO * p->pi.kp * p->ts, FLT_MAX);
	p->inv_ts = (p->ts > 0.0f) ? foc_sanitizef(1.0f / p->ts, FLT_MAX) : 0.0f;
}

void foc_pll_reset(struct foc_pll *p, float theta, float omega)
{
	p->theta = foc_wrap_pi(theta);
	p->omega = foc_sanitizef(omega, p->w_max);
	foc_pi_reset(&p->pi, p->omega);
	p->err = 0.0f;
	p->e_prev = (struct foc_dq){0};
}

static void advance(struct foc_pll *p)
{
	p->theta = foc_wrap_pi(p->theta + p->omega * p->ts);
}

/* EMF angle error in [-1, 1] and frequency-aid error; updates e_prev. */
static float emf_error(struct foc_pll *p, struct foc_ab e, float *f_err)
{
	/* EMF in the estimated rotor frame: e_d ~ -|e| sin(theta - theta_hat) sign(omega). */
	struct foc_sincos sc = foc_sincos(p->theta);
	struct foc_dq e_dq = foc_park(e, sc);
	float mag = sqrtf(e.alpha * e.alpha + e.beta * e.beta);
	float inv = 1.0f / fmaxf(mag, p->e_min);
	float err = -e_dq.d * inv;
	/*
	 * Rotation of e in this frame since the last step, which already
	 * advanced by omega * ts: |e|^2 sin(dphi - omega ts) / ts ~ the speed
	 * error, whatever the angle error. Falls off with |e|^2 below e_min.
	 */
	*f_err = (p->e_prev.d * e_dq.q - p->e_prev.q * e_dq.d) * (inv * inv * p->inv_ts);

	/*
	 * Direction from the integrator, not omega: Kp * err can flip the sign
	 * of omega every step, which otherwise locks into a period-2 cycle.
	 * Non-finite e (or |e| overflowing when squared) -> NaN -> 0.
	 */
	p->e_prev = (struct foc_dq){.d = foc_sanitizef(e_dq.d, FLT_MAX),
				    .q = foc_sanitizef(e_dq.q, FLT_MAX)};
	p->sc = sc;
	p->sc_theta = p->theta;
	p->e_mag = mag;
	return foc_sanitizef((p->pi.integ < 0.0f) ? -err : err, 1.0f);
}

/*
 * External error against theta_ref, after the advance; NaN if not finite.
 * The offset is taken modulo pi (to +-pi/2): an HF error has a period of
 * pi, so an axis pi away (e.g. just before a polarity flip) is no error.
 */
static float ext_error(const struct foc_pll *p, float err, float theta_ref)
{
	if (!isfinite(err) || !isfinite(theta_ref)) {
		return NAN;
	}
	/* One wrap: 2 (theta_ref - theta) and 2 wrap(theta_ref - theta) differ by turns. */
	return err + 0.5f * foc_wrap_pi(2.0f * (theta_ref - p->theta));
}

void foc_pll_step(struct foc_pll *p, struct foc_ab e)
{
	float f_err;

	advance(p);

	float err = emf_error(p, e, &f_err);

	close_loop(p, err, f_err);
}

void foc_pll_step_err(struct foc_pll *p, float err, float theta_ref)
{
	advance(p);

	/* NaN or Inf in either input -> 0 (coast). */
	float x = foc_sanitizef(ext_error(p, err, theta_ref), 1.0f);

	/* No EMF history for the frequency aid of the next foc_pll_step(). */
	p->e_prev = (struct foc_dq){0};
	close_loop(p, x, 0.0f);
}

void foc_pll_step_mix(struct foc_pll *p, struct foc_ab e, float err, float theta_ref, float w)
{
	float f_err;

	advance(p);

	float e_err = emf_error(p, e, &f_err);
	float x = ext_error(p, err, theta_ref);
	/* NaN w -> 0; a non-finite external error -> EMF only. */
	float k = (x == x) ? foc_clampf(foc_sanitizef(w, 1.0f), 0.0f, 1.0f) : 0.0f;

	x = (k > 0.0f) ? foc_sanitizef(x, 1.0f) : 0.0f;
	close_loop(p, foc_sanitizef(k * x + (1.0f - k) * e_err, 1.0f), (1.0f - k) * f_err);
}
