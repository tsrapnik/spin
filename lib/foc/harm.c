/*
 * SPDX-License-Identifier: MIT
 *
 * Harmonics of the electrical angle: evaluation and a textbook Fourier fit
 * (detent feedforward, docs/PLAN.md v3, P4.3).
 */

#include <pmsm/foc.h>

float foc_harm_eval(const struct foc_harm *h, float theta)
{
	return foc_harm_eval_n(h, FOC_HARM_MAX, theta);
}

float foc_harm_eval_n(const struct foc_harm *h, unsigned int count, float theta)
{
	float x = 0.0f;

	if (!isfinite(theta)) {
		return 0.0f;
	}
	for (unsigned int k = 0; k < count; k++) {
		if (h[k].n == 0U || !isfinite(h[k].a) || !isfinite(h[k].b)) {
			continue;
		}

		struct foc_sincos sc = foc_sincos(foc_wrap_pi((float)h[k].n * theta));

		x += h[k].a * sc.cos + h[k].b * sc.sin;
	}
	return foc_sanitizef(x, FLT_MAX);
}

void foc_harm_fit_init(struct foc_harm_fit *f, const unsigned int *n)
{
	*f = (struct foc_harm_fit){0};
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		f->n[k] = n[k];
	}
}

void foc_harm_fit_add(struct foc_harm_fit *f, float theta, float x)
{
	if (!isfinite(theta) || !isfinite(x)) {
		return;
	}
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		if (f->n[k] == 0U) {
			continue;
		}

		struct foc_sincos sc = foc_sincos(foc_wrap_pi((float)f->n[k] * theta));

		f->sc[k] += x * sc.cos;
		f->ss[k] += x * sc.sin;
	}
	f->count++;
}

void foc_harm_fit_get(const struct foc_harm_fit *f, struct foc_harm *h)
{
	float k2 = (f->count > 0U) ? 2.0f / (float)f->count : 0.0f;

	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		h[k] = (struct foc_harm){
			.n = f->n[k],
			.a = foc_sanitizef(k2 * f->sc[k], FLT_MAX),
			.b = foc_sanitizef(k2 * f->ss[k], FLT_MAX),
		};
	}
}
