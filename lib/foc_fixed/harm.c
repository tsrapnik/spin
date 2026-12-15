/*
 * SPDX-License-Identifier: MIT
 *
 * Harmonics of an angle in fixed point: evaluation and a textbook Fourier
 * fit (detent feedforward), as lib/foc/harm.c.
 */

#include <pmsm/foc_fixed.h>

/* a cos(n theta) + b sin(n theta), 64-bit Q3.28. */
static int64_t term(const struct foc_harm *h, foc_ang theta)
{
	struct foc_q_sincos sc = foc_q_sincos((foc_ang)(h->n * theta));

	return ((int64_t)h->a * sc.cos + (int64_t)h->b * sc.sin + ((int64_t)1 << 27)) >> 28;
}

foc_q foc_harm_eval_n(const struct foc_harm *h, unsigned int count, foc_ang theta)
{
	int64_t x = 0;

	for (unsigned int k = 0; k < count; k++) {
		if (h[k].n != 0U) {
			x += term(&h[k], theta);
		}
	}
	return foc_q_sat(x);
}

foc_q foc_harm_eval(const struct foc_harm *h, foc_ang theta)
{
	return foc_harm_eval_n(h, FOC_HARM_MAX, theta);
}

void foc_harm_fit_init(struct foc_harm_fit *f, const unsigned int *n)
{
	*f = (struct foc_harm_fit){0};
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		f->n[k] = n[k];
	}
}

void foc_harm_fit_add(struct foc_harm_fit *f, foc_ang theta, foc_q x)
{
	/* 2^31 samples of at most 2^31 each stay within int64_t. */
	if (f->count >= INT32_MAX) {
		return;
	}
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		if (f->n[k] == 0U) {
			continue;
		}

		struct foc_q_sincos sc = foc_q_sincos((foc_ang)(f->n[k] * theta));

		f->sc[k] += ((int64_t)x * sc.cos) >> 28;
		f->ss[k] += ((int64_t)x * sc.sin) >> 28;
	}
	f->count++;
}

/* 2 sum / count, rounded, saturating. */
static foc_q coef(int64_t sum, uint32_t count)
{
	if (count == 0U) {
		return 0;
	}

	int64_t n = (int64_t)count;
	int64_t s2 = 2 * sum;

	return foc_q_sat((s2 + ((s2 >= 0) ? n / 2 : -n / 2)) / n);
}

void foc_harm_fit_get(const struct foc_harm_fit *f, struct foc_harm *h)
{
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		h[k] = (struct foc_harm){
			.n = f->n[k],
			.a = coef(f->sc[k], f->count),
			.b = coef(f->ss[k], f->count),
		};
	}
}
