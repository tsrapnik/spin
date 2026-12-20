/*
 * SPDX-License-Identifier: MIT
 */

#include <pmsm/foc.h>

/* Negative, NaN or +-Inf -> 0. */
static float nonneg_finite(float x)
{
	return (x >= 0.0f && x <= FLT_MAX) ? x : 0.0f;
}

void foc_pi_init(struct foc_pi *pi, struct foc_pi_gains g, float ts)
{
	pi->kp = nonneg_finite(g.kp);
	pi->ki_ts = nonneg_finite(nonneg_finite(g.ki) * nonneg_finite(ts));
	pi->integ = 0.0f;
}
