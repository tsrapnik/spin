/*
 * SPDX-License-Identifier: MIT
 *
 * Minimal salient PMSM for the closed-loop tests of the fixed cycle:
 * rotor-frame model, ideal inverter with the Q16 duties, constant speed,
 * Euler in substeps (double precision, SI units).
 */

#ifndef PMSM_TEST_FX_PLANT_H_
#define PMSM_TEST_FX_PLANT_H_

#include <math.h>
#include "foc_test_core.h"

struct fx_plant {
	double rs, ld, lq, psi; /* ohm, H, Vs */
	double w, th;           /* rad/s, rad electrical */
	double id, iq;          /* A, rotor frame */
	double vbus, ts;
};

/* Phase currents (A) as core values. */
static inline struct foc_abc fx_plant_i(const struct fx_plant *p)
{
	double c = cos(p->th), s = sin(p->th);
	double ia = p->id * c - p->iq * s, ib = p->id * s + p->iq * c;
	double b = -0.5 * ia + 0.86602540378443865 * ib, cc = -0.5 * ia - 0.86602540378443865 * ib;

	return (struct foc_abc){ft_i((float)ia), ft_i((float)b), ft_i((float)cc)};
}

/* One PWM period with the duties \p d. */
static inline void fx_plant_step(struct fx_plant *p, struct foc_duty_q16 d)
{
	const int n = 20;
	const double h = p->ts / n;
	double da = d.a / 65536.0, db = d.b / 65536.0, dc = d.c / 65536.0;
	double va = (2.0 * da - db - dc) / 3.0 * p->vbus;
	double vb = (db - dc) * 0.57735026918962576 * p->vbus;

	for (int k = 0; k < n; k++) {
		double c = cos(p->th), s = sin(p->th);
		double vd = va * c + vb * s, vq = -va * s + vb * c;
		double did = (vd - p->rs * p->id + p->w * p->lq * p->iq) / p->ld;
		double diq = (vq - p->rs * p->iq - p->w * p->ld * p->id - p->w * p->psi) / p->lq;

		p->id += h * did;
		p->iq += h * diq;
		p->th += h * p->w;
	}
}

#endif /* PMSM_TEST_FX_PLANT_H_ */
