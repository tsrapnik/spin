/*
 * SPDX-License-Identifier: MIT
 */

#include <pmsm/foc_fixed.h>

/* Negative gains, and shifts outside 1..62 (not from foc_q_gain_ratio()), count as 0. */
static struct foc_q_gain nonneg(struct foc_q_gain g)
{
	return (g.m >= 0 && g.sh >= 1U && g.sh <= 62U) ? g : FOC_Q_GAIN_ZERO;
}

void foc_pi_init(struct foc_pi *pi, struct foc_q_gain kp, struct foc_q_gain ki_ts)
{
	pi->kp = nonneg(kp);
	pi->ki_ts = nonneg(ki_ts);
	pi->integ = 0;
}

foc_q foc_pi_step(struct foc_pi *pi, foc_q err, foc_q lo, foc_q hi)
{
	foc_q p = foc_q_gmul(pi->kp, err);
	foc_q integ = foc_q_add(pi->integ, foc_q_gmul(pi->ki_ts, err));

	/* Anti-windup as in the float core: towards a limit only until the output reaches it. */
	integ = foc_q_min(integ, foc_q_max(pi->integ, foc_q_sub(hi, p)));
	integ = foc_q_max(integ, foc_q_min(pi->integ, foc_q_sub(lo, p)));
	pi->integ = foc_q_clamp(integ, lo, hi);

	return foc_q_clamp(foc_q_add(p, pi->integ), lo, hi);
}
