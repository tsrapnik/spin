/*
 * SPDX-License-Identifier: MIT
 */

#include <pmsm/foc_fixed.h>

foc_q foc_q_limit(foc_q d, foc_q vmax)
{
	if (vmax <= 0) {
		return 0;
	}

	foc_q ad = foc_q_abs(d);

	if (ad >= vmax) {
		return 0;
	}
	/* vmax^2 - d^2 = (vmax - d)(vmax + d), both factors in (0, 2 vmax]: no overflow. */
	int64_t p = (int64_t)(vmax - ad) * ((int64_t)vmax + ad);

	/* sqrt(p 2^-56) 2^28 = sqrt(p): p < 2^64 / 4. */
	return foc_q_sqrt_approx(foc_q_sat((p + ((int64_t)1 << 27)) >> FOC_Q_FRAC));
}

struct foc_dq foc_limit_circle(struct foc_dq v, foc_q vmax)
{
	foc_q lim = (vmax > 0) ? vmax : 0;
	foc_q d = foc_q_clamp(v.d, -lim, lim);
	foc_q qmax = foc_q_limit(d, lim);

	return (struct foc_dq){.d = d, .q = foc_q_clamp(v.q, -qmax, qmax)};
}
