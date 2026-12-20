/*
 * SPDX-License-Identifier: MIT
 */

#include <pmsm/foc_fixed.h>

void foc_current_init(struct foc_current *c, struct foc_pi_gains g, uint16_t max_duty, foc_q t_adv)
{
	foc_pi_init(&c->d, g.kp, g.ki_ts);
	foc_pi_init(&c->q, g.kp, g.ki_ts);
	c->max_duty = (max_duty < 32768U) ? 32768U : max_duty;
	c->k_adv = foc_q_gain_ang(t_adv);
	c->i = (struct foc_dq){0};
	c->v = (struct foc_dq){0};
	c->theta_v = 0U;
	c->sc_v = (struct foc_q_sincos){.sin = 0, .cos = FOC_Q_ONE};
}

struct foc_ab foc_current_step_ab(struct foc_current *c, struct foc_ab i_ab, foc_q vmax,
				  foc_ang theta, foc_q omega, struct foc_dq ref)
{
	return foc_current_step_sc(c, i_ab, vmax, theta, foc_q_sincos(theta), omega, ref);
}

struct foc_ab foc_current_step_sc(struct foc_current *c, struct foc_ab i_ab, foc_q vmax,
				  foc_ang theta, struct foc_q_sincos sc, foc_q omega,
				  struct foc_dq ref)
{
	struct foc_dq i = foc_park(i_ab, sc);

	vmax = (vmax > 0) ? vmax : 0;

	foc_q vd = foc_pi_step(&c->d, foc_q_sub(ref.d, i.d), -vmax, vmax);
	foc_q qlim = foc_q_limit(vd, vmax);
	foc_q vq = foc_pi_step(&c->q, foc_q_sub(ref.q, i.q), -qlim, qlim);
	/* Saturates at +-2^31 - 1, i.e. just under half a turn. */
	int32_t adv = foc_q_gmul(c->k_adv, omega);

	c->theta_v = theta + (uint32_t)adv;
	c->sc_v = foc_q_sincos(c->theta_v);
	c->i = i;
	c->v = (struct foc_dq){.d = vd, .q = vq};

	return foc_inv_park(c->v, c->sc_v);
}

struct foc_duty_q16 foc_current_step(struct foc_current *c, struct foc_abc i_abc, foc_q vbus,
				     foc_ang theta, foc_q omega, struct foc_dq ref)
{
	struct foc_ab v = foc_current_step_ab(c, foc_clarke(i_abc),
					      foc_svpwm_vmax(vbus, c->max_duty), theta, omega, ref);

	return foc_svpwm(v, vbus, c->max_duty);
}
