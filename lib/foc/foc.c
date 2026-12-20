/*
 * SPDX-License-Identifier: MIT
 */

#include <pmsm/foc.h>

void foc_current_init(struct foc_current *c, struct foc_pi_gains g, float ts, float max_duty,
		      float t_adv)
{
	foc_pi_init(&c->d, g, ts);
	foc_pi_init(&c->q, g, ts);
	/* NaN -> 0.5 (fmaxf returns the non-NaN operand). */
	c->max_duty = foc_clampf(max_duty, 0.5f, 1.0f);
	c->t_adv = (t_adv >= 0.0f && t_adv <= FLT_MAX) ? t_adv : 0.0f;
	c->i = (struct foc_dq){0};
	c->v = (struct foc_dq){0};
	c->theta_v = 0.0f;
	c->sc_v = (struct foc_sincos){.sin = 0.0f, .cos = 1.0f};
}

struct foc_ab foc_current_step_ab(struct foc_current *c, struct foc_ab i_ab, float vmax,
				  float theta, float omega, struct foc_dq ref)
{
	return foc_current_step_sc(c, i_ab, vmax, theta, foc_sincos(theta), omega, ref);
}

struct foc_ab foc_current_step_sc(struct foc_current *c, struct foc_ab i_ab, float vmax,
				  float theta, struct foc_sincos sc, float omega, struct foc_dq ref)
{
	struct foc_dq i = foc_park(i_ab, sc);

	/* NaN -> 0 (fmaxf returns the non-NaN operand). */
	vmax = foc_clampf(vmax, 0.0f, FLT_MAX);

	float vd = foc_pi_step(&c->d, ref.d - i.d, -vmax, vmax);
	float qlim = foc_q_limit(vd, vmax);
	float vq = foc_pi_step(&c->q, ref.q - i.q, -qlim, qlim);
	/*
	 * NaN advance (NaN omega, or Inf * 0) -> 0, so a bad speed only drops
	 * the advance. More than half a turn per PWM period is meaningless.
	 */
	float adv = foc_sanitizef(omega * c->t_adv, FOC_PI_F);

	/* Non-finite theta: foc_sincos() treats the sum as 0. */
	c->theta_v = theta + adv;
	c->sc_v = foc_sincos(c->theta_v);
	c->i = i;
	c->v = (struct foc_dq){.d = vd, .q = vq};

	return foc_inv_park(c->v, c->sc_v);
}

struct foc_abc foc_current_step(struct foc_current *c, struct foc_abc i_abc, float vbus,
				float theta, float omega, struct foc_dq ref)
{
	struct foc_ab v = foc_current_step_ab(c, foc_clarke(i_abc),
					      foc_svpwm_vmax(vbus, c->max_duty), theta, omega, ref);

	return foc_svpwm(v, vbus, c->max_duty);
}
