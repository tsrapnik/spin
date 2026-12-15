/*
 * SPDX-License-Identifier: MIT
 *
 * Square-wave HF injection along the estimated d axis, see struct foc_hfi
 * in pmsm/foc_fixed.h. The per-cycle parts are inline in the header.
 */

#include <pmsm/foc_fixed.h>

void foc_hfi_init(struct foc_hfi *h, foc_q ks, unsigned int delay, struct foc_q_gain di_min)
{
	*h = (struct foc_hfi){0};
	h->delay = (delay < FOC_DUTY_DELAY_MAX) ? delay : FOC_DUTY_DELAY_MAX;
	h->di_min =
		(di_min.m >= 0 && di_min.sh >= 1U && di_min.sh <= 62U) ? di_min : FOC_Q_GAIN_ZERO;

	foc_q a = foc_q_abs(ks);

	h->k_eps = (a >= FOC_HFI_KS_MIN_Q && a <= FOC_HFI_KS_MAX_Q)
			   ? foc_q_gain_ratio((int64_t)FOC_Q_ONE + ks, 2 * (int64_t)ks)
			   : FOC_Q_GAIN_ZERO;
	foc_hfi_reset(h);
}

void foc_hfi_reset(struct foc_hfi *h)
{
	for (unsigned int k = 0U; k <= FOC_DUTY_DELAY_MAX; k++) {
		h->h[k].u = 0;
		h->h[k].theta = 0U;
		h->h[k].sc = (struct foc_q_sincos){.sin = 0, .cos = FOC_Q_ONE};
	}
	h->u_prev = 0;
	h->i_prev = (struct foc_ab){0, 0};
	h->have_prev = 0U;
	h->pos = 1U;
}
