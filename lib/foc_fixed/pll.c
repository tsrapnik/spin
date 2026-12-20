/*
 * SPDX-License-Identifier: MIT
 *
 * Back-EMF PLL, see struct foc_pll in pmsm/foc_fixed.h and lib/foc/pll.c.
 *
 * The frequency aid: the float core adds k_f ts * f_err with
 * f_err = |e|^2 sin(dphi) / (|e|^2 ts), k_f = 0.25 Kp. ts cancels, so here
 * the integrator moves by 0.25 Kp times the cross product of the
 * normalised EMF vectors of two steps (no division by ts).
 */

#include <pmsm/foc_fixed.h>

void foc_pll_init(struct foc_pll *p, struct foc_pi_gains g, foc_q ts, foc_q w_max, foc_q e_min)
{
	*p = (struct foc_pll){.sc = {.sin = 0, .cos = FOC_Q_ONE}};
	foc_pi_init(&p->pi, g.kp, g.ki_ts);
	p->k_w = foc_q_gain_ang(ts);
	p->w_max = (w_max > 0) ? w_max : 0;
	p->e_min = (e_min > 0) ? e_min : 1;
	p->inv_e_min = foc_q_gain_ratio(FOC_Q_ONE, p->e_min);
	p->k_f = p->pi.kp;
	if (p->k_f.m != 0 && p->k_f.sh <= 60U) {
		p->k_f.sh += 2U; /* x 0.25 = FOC_PLL_FLL_RATIO_Q */
	} else {
		p->k_f = FOC_Q_GAIN_ZERO;
	}
	/* The float core limits the speed error to 2 w_max: here 2 w_max ts. */
	p->f_lim = foc_q_mul(foc_q_add(p->w_max, p->w_max), (ts > 0) ? ts : 0);
}

void foc_pll_reset(struct foc_pll *p, foc_ang theta, foc_q omega)
{
	p->theta = theta;
	p->omega = foc_q_clamp(omega, -p->w_max, p->w_max);
	foc_pi_reset(&p->pi, p->omega);
	p->err = 0;
	p->e_prev = (struct foc_dq){0};
}

static void advance(struct foc_pll *p)
{
	p->theta += (uint32_t)foc_q_gmul(p->k_w, p->omega);
}

static void close_loop(struct foc_pll *p, foc_q err, foc_q f)
{
	p->err = err;
	p->f_err = foc_q_clamp(f, -p->f_lim, p->f_lim);
	foc_pi_reset(&p->pi, foc_q_add(p->pi.integ, foc_q_gmul(p->k_f, p->f_err)));
	p->omega = foc_pi_step(&p->pi, err, -p->w_max, p->w_max);
}

/* EMF angle error in [-1, 1]; *f the EMF rotation since the last step; updates e_prev. */
static foc_q emf_error(struct foc_pll *p, struct foc_ab e, foc_q *f)
{
	struct foc_q_sincos sc = foc_q_sincos(p->theta);
	struct foc_dq e_dq = foc_park(e, sc);
	foc_q mag;
	struct foc_q_gain inv = foc_q_inv_mag(e.alpha, e.beta, &mag);

	/* Below e_min the fixed gain 1 / e_min: the normalised EMF falls off. */
	inv = (mag >= p->e_min) ? inv : p->inv_e_min;
	/* Normalised: magnitude <= 1 (falls off below e_min). */
	struct foc_dq n = {.d = foc_q_gmul_big(inv, e_dq.d), .q = foc_q_gmul_big(inv, e_dq.q)};

	p->e_mag = mag;
	p->sc = sc;
	p->sc_theta = p->theta;
	*f = foc_q_sat(
		((int64_t)p->e_prev.d * n.q - (int64_t)p->e_prev.q * n.d + ((int64_t)1 << 27)) >>
		FOC_Q_FRAC);
	p->e_prev = n;

	foc_q err = foc_q_clamp(-n.d, -FOC_Q_ONE, FOC_Q_ONE);

	/* Direction from the integrator, not omega (see the float core). */
	return (p->pi.integ < 0) ? -err : err;
}

/* External error against theta_ref, modulo half a turn (an HF error has period pi). */
static foc_q ext_error(const struct foc_pll *p, foc_q err, foc_ang theta_ref)
{
	foc_ang d2 = (theta_ref - p->theta) * 2U;

	return foc_q_add(err, foc_ang_to_rad(d2) / 2);
}

void foc_pll_step(struct foc_pll *p, struct foc_ab e)
{
	foc_q f;

	advance(p);

	foc_q err = emf_error(p, e, &f);

	close_loop(p, err, f);
}

void foc_pll_step_err(struct foc_pll *p, foc_q err, foc_ang theta_ref)
{
	advance(p);

	foc_q x = foc_q_clamp(ext_error(p, err, theta_ref), -FOC_Q_ONE, FOC_Q_ONE);

	p->e_prev = (struct foc_dq){0};
	close_loop(p, x, 0);
}

void foc_pll_step_mix(struct foc_pll *p, struct foc_ab e, foc_q err, foc_ang theta_ref, foc_q w)
{
	foc_q f;

	advance(p);

	foc_q e_err = emf_error(p, e, &f);
	foc_q k = foc_q_clamp(w, 0, FOC_Q_ONE);
	foc_q x = (k > 0) ? foc_q_clamp(ext_error(p, err, theta_ref), -FOC_Q_ONE, FOC_Q_ONE) : 0;
	foc_q k1 = FOC_Q_ONE - k;
	foc_q mix = foc_q_add(foc_q_mul(k, x), foc_q_mul(k1, e_err));

	close_loop(p, foc_q_clamp(mix, -FOC_Q_ONE, FOC_Q_ONE), foc_q_mul(k1, f));
}
