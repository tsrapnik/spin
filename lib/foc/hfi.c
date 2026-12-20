/*
 * SPDX-License-Identifier: MIT
 *
 * Square-wave HF injection along the estimated d axis, see struct foc_hfi
 * in pmsm/foc.h. The per-cycle parts are inline in the header.
 */

#include <pmsm/foc.h>

void foc_hfi_init(struct foc_hfi *h, float ks, unsigned int delay, float di_min)
{
	*h = (struct foc_hfi){0};
	h->delay = (delay < FOC_DUTY_DELAY_MAX) ? delay : FOC_DUTY_DELAY_MAX;
	h->di_min = (di_min >= 0.0f && di_min <= FLT_MAX) ? di_min : 0.0f;

	float a = fabsf(ks);

	/* NaN fails the range check: error disabled. */
	h->k_eps = (a >= FOC_HFI_KS_MIN && a <= FOC_HFI_KS_MAX) ? (1.0f + ks) / (2.0f * ks) : 0.0f;
	foc_hfi_reset(h);
}

void foc_hfi_reset(struct foc_hfi *h)
{
	h->w = 0U;
	for (unsigned int k = 0U; k < FOC_DUTY_RING; k++) {
		h->h[k].u = 0.0f;
		h->h[k].theta = 0.0f;
		h->h[k].sc = (struct foc_sincos){.sin = 0.0f, .cos = 1.0f};
	}
	h->u_prev = 0.0f;
	h->i_prev = (struct foc_ab){0.0f, 0.0f};
	h->have_prev = 0U;
	h->pos = 1U;
}
