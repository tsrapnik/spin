/*
 * SPDX-License-Identifier: MIT
 *
 * Luenberger current/back-EMF observer, see struct foc_obs in pmsm/foc_fixed.h
 * and the float core (lib/foc/observer.c) for the model.
 */

#include <pmsm/foc_fixed.h>

FOC_INLINE foc_q clamp_sym(foc_q x, foc_q lim)
{
	return foc_q_clamp(x, -lim, lim);
}

FOC_INLINE struct foc_ab clamp_ab(struct foc_ab x, foc_q lim)
{
	return (struct foc_ab){.alpha = clamp_sym(x.alpha, lim), .beta = clamp_sym(x.beta, lim)};
}

/* Rotate x by the angle with sine/cosine sc. */
FOC_INLINE struct foc_ab rot(struct foc_ab x, struct foc_q_sincos sc)
{
	return foc_inv_park((struct foc_dq){.d = x.alpha, .q = x.beta}, sc);
}

void foc_obs_init(struct foc_obs *o, foc_q rs, foc_q ls, foc_q ts, foc_q bw, foc_q i_lim,
		  foc_q v_lim)
{
	*o = (struct foc_obs){
		.a = FOC_Q_GAIN_ZERO,
		.b = FOC_Q_GAIN_ZERO,
		.g_i = FOC_Q_GAIN_ZERO,
		.g_e = FOC_Q_GAIN_ZERO,
		.k_half = FOC_Q_GAIN_ZERO,
	};

	if (rs < 0 || ls <= 0 || ts <= 0 || bw <= 0 || i_lim <= 0 || v_lim <= 0) {
		return;
	}

	foc_q x = foc_q_div(foc_q_mul(rs, ts), ls);
	foc_q a = foc_q_exp_neg(x);
	/* (1 - a) / x, 1 for x = 0: b = (1 - a) / R = ts / L (1 - a) / x. */
	foc_q q1 = (x > 0) ? foc_q_div(FOC_Q_ONE - a, x) : FOC_Q_ONE;
	foc_q z = foc_q_exp_neg(foc_q_mul(bw, ts));
	foc_q g_i = FOC_Q_ONE - foc_q_div(foc_q_mul(z, z), a);
	foc_q omz = FOC_Q_ONE - z;

	if (a <= 0 || q1 <= 0) {
		return;
	}
	o->a = foc_q_gain_ratio(a, FOC_Q_ONE);
	o->b = foc_q_gain_ratio((int64_t)q1 * ts, (int64_t)ls << FOC_Q_FRAC);
	o->g_i = foc_q_gain_ratio(g_i, FOC_Q_ONE);
	o->g_e = foc_q_gain_ratio((int64_t)foc_q_mul(omz, omz) * ls, (int64_t)q1 * ts);
	o->k_half = foc_q_gain_ang(ts >> 1);
	o->i_lim = i_lim;
	o->v_lim = v_lim;
}

struct foc_ab foc_obs_step(struct foc_obs *o, struct foc_ab i, struct foc_ab v, foc_q omega)
{
	/* Half the rotation per period (saturates just below half a turn). */
	struct foc_q_sincos sc = foc_q_sincos((foc_ang)foc_q_gmul(o->k_half, omega));
	struct foc_ab e_mid = rot(o->e, sc);
	struct foc_ab e_pred = rot(e_mid, sc);

	v = clamp_ab(v, o->v_lim);

	struct foc_ab i_pred = {
		.alpha = foc_q_add(foc_q_gmul(o->a, o->i.alpha),
				   foc_q_gmul(o->b, foc_q_sub(v.alpha, e_mid.alpha))),
		.beta = foc_q_add(foc_q_gmul(o->a, o->i.beta),
				  foc_q_gmul(o->b, foc_q_sub(v.beta, e_mid.beta))),
	};
	foc_q r_lim = foc_q_add(o->i_lim, o->i_lim);
	struct foc_ab r = {
		.alpha = clamp_sym(foc_q_sub(i.alpha, i_pred.alpha), r_lim),
		.beta = clamp_sym(foc_q_sub(i.beta, i_pred.beta), r_lim),
	};

	o->err = r;
	o->i = clamp_ab(
		(struct foc_ab){.alpha = foc_q_add(i_pred.alpha, foc_q_gmul(o->g_i, r.alpha)),
				.beta = foc_q_add(i_pred.beta, foc_q_gmul(o->g_i, r.beta))},
		o->i_lim);
	o->e = clamp_ab(
		(struct foc_ab){.alpha = foc_q_sub(e_pred.alpha, foc_q_gmul(o->g_e, r.alpha)),
				.beta = foc_q_sub(e_pred.beta, foc_q_gmul(o->g_e, r.beta))},
		o->v_lim);
	return o->e;
}

void foc_duty_hist_init(struct foc_duty_hist *h, unsigned int delay)
{
	h->delay = (delay < FOC_DUTY_DELAY_MAX) ? delay : FOC_DUTY_DELAY_MAX;
	for (unsigned int k = 0; k <= FOC_DUTY_DELAY_MAX; k++) {
		h->d[k] = (struct foc_duty_q16){32768U, 32768U, 32768U};
	}
}
