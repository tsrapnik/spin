/*
 * SPDX-License-Identifier: MIT
 *
 * Winding temperature: one-node thermal model with a Kalman update from the
 * winding resistance (v5, W3.3); see struct foc_thermal_params in
 * pmsm/foc.h. Runs in the thread.
 */

#include <pmsm/foc.h>

/* Finite and within [lo, hi], NaN-aware. */
static bool in_range(float x, float lo, float hi)
{
	return x >= lo && x <= hi;
}

static bool finite(float x)
{
	return in_range(x, -FLT_MAX, FLT_MAX);
}

bool foc_thermal_init(struct foc_thermal *t, const struct foc_thermal_params *p)
{
	bool ok = in_range(p->r_ref, FLT_MIN, FOC_RESIST_R_MAX) &&
		  in_range(p->alpha, FLT_MIN, 0.1f) && in_range(p->c_th, FLT_MIN, 1e9f) &&
		  in_range(p->r_th, FLT_MIN, 1e9f) && in_range(p->p_w1, 0.0f, 1e3f) &&
		  in_range(p->p_w2, 0.0f, 1e3f) &&
		  in_range(p->t_ref, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX) &&
		  in_range(p->t0, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX) &&
		  in_range(p->t_sigma0, FLT_MIN, 100.0f) && in_range(p->w_rate, 0.0f, 100.0f) &&
		  in_range(p->amb_rate, 0.0f, 100.0f);

	*t = (struct foc_thermal){0};
	if (!ok) {
		t->p_ww = t->p_aa = FOC_THERMAL_VAR_MAX;
		return false;
	}
	t->p = *p;
	t->tw = t->tamb = p->t0;
	t->p_ww = t->p_wa = t->p_aa = p->t_sigma0 * p->t_sigma0;
	return true;
}

/* Keep the state in range and the covariance positive semi-definite. */
static void bound(struct foc_thermal *t)
{
	float mid = 0.5f * (FOC_THERMAL_T_MIN + FOC_THERMAL_T_MAX);

	t->tw = (t->tw == t->tw) ? foc_clampf(t->tw, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX) : mid;
	t->tamb = (t->tamb == t->tamb) ? foc_clampf(t->tamb, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX)
				       : mid;
	t->p_ww = (t->p_ww == t->p_ww) ? foc_clampf(t->p_ww, 0.0f, FOC_THERMAL_VAR_MAX)
				       : FOC_THERMAL_VAR_MAX;
	t->p_aa = (t->p_aa == t->p_aa) ? foc_clampf(t->p_aa, 0.0f, FOC_THERMAL_VAR_MAX)
				       : FOC_THERMAL_VAR_MAX;

	float c = sqrtf(t->p_ww * t->p_aa);

	t->p_wa = (t->p_wa == t->p_wa) ? foc_clampf(t->p_wa, -c, c) : 0.0f;
}

void foc_thermal_predict(struct foc_thermal *t, float dt, float i2, float omega)
{
	const struct foc_thermal_params *p = &t->p;

	if (!(dt >= 0.0f && dt <= FLT_MAX) || p->c_th == 0.0f) {
		return;
	}
	/* NaN and +Inf take the high end (fminf picks the number), -Inf and negatives 0. */
	i2 = fmaxf(fminf(finite(i2) ? i2 : FLT_MAX, FOC_THERMAL_I_MAX * FOC_THERMAL_I_MAX), 0.0f);
	omega = fminf(finite(omega) ? fabsf(omega) : FLT_MAX, FOC_THERMAL_OMEGA_MAX);

	float r = fmaxf(p->r_ref * (1.0f + p->alpha * (t->tw - p->t_ref)), 0.0f);
	float loss = 1.5f * r * i2 + p->p_w1 * omega + p->p_w2 * omega * omega;

	/*
	 * Exact for P held over the step: T_w relaxes towards T_amb + P r_th
	 * with a = exp(-dt / tau); F = [a, 1 - a; 0, 1].
	 */
	float a = expf(-dt / (p->c_th * p->r_th));
	float b = 1.0f - a;
	float tw = t->tamb + loss * p->r_th + (t->tw - t->tamb - loss * p->r_th) * a;
	float p_ww = a * a * t->p_ww + 2.0f * a * b * t->p_wa + b * b * t->p_aa;
	float p_wa = a * t->p_wa + b * t->p_aa;

	t->tw = tw;
	t->p_ww = p_ww + p->w_rate * p->w_rate * dt;
	t->p_wa = p_wa;
	t->p_aa += p->amb_rate * p->amb_rate * dt;
	t->p_loss = loss;
	bound(t);
}

bool foc_thermal_update(struct foc_thermal *t, float r, float r_var)
{
	const struct foc_thermal_params *p = &t->p;

	if (!(p->r_ref > 0.0f && in_range(r, FLT_MIN, FOC_RESIST_R_MAX) &&
	      in_range(r_var, FLT_MIN, FLT_MAX))) {
		return false;
	}

	float g = 1.0f / (p->r_ref * p->alpha); /* K per ohm */
	float z = p->t_ref + (r / p->r_ref - 1.0f) / p->alpha;
	float s = t->p_ww + r_var * g * g;

	if (!(finite(z) && s > 0.0f && s <= FLT_MAX)) {
		return false;
	}

	float k_w = t->p_ww / s;
	float k_a = t->p_wa / s;
	float res = z - t->tw;

	t->tw += k_w * res;
	t->tamb += k_a * res;
	t->p_aa -= k_a * t->p_wa;
	t->p_wa -= k_a * t->p_ww;
	t->p_ww -= k_w * t->p_ww;
	t->updates++;
	bound(t);
	return true;
}
