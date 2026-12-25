/*
 * SPDX-License-Identifier: MIT
 *
 * Winding temperature while the drive runs (v5, W4.2): bridge model,
 * resistance estimator and thermal model, fed by the controller's records;
 * see struct foc_temp_params in pmsm/foc.h. Runs in the thread.
 */

#include <math.h>
#include <stddef.h>
#include <pmsm/foc.h>

static bool in_range(float x, float lo, float hi)
{
	return x >= lo && x <= hi;
}

bool foc_temp_init(struct foc_temp *t, const struct foc_temp_params *p)
{
	struct foc_bridge br;
	bool ok = foc_bridge_init(&br, &p->bridge);

	*t = (struct foc_temp){.derate = 1.0f};
	ok = foc_resist_init(&t->resist, &p->resist, &br) && ok;
	ok = foc_thermal_init(&t->thermal, &p->thermal) && ok;
	ok = ok && in_range(p->t_pcb, FOC_BRIDGE_T_MIN, FOC_BRIDGE_T_MAX) &&
	     in_range(p->t_limit, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX) &&
	     in_range(p->t_band, 0.0f, 100.0f);
	if (!ok) {
		return false;
	}
	t->t_pcb = p->t_pcb;
	t->t_limit = p->t_limit;
	t->inv_band = (p->t_band > 0.0f) ? 1.0f / p->t_band : 0.0f;
	t->ok = true;
	return true;
}

/* Mean |i|^2 over the record's samples. */
static float rec_i2(const struct foc_rec *r)
{
	float s = 0.0f;

	for (unsigned int k = 0U; k <= FOC_REC_N; k++) {
		s += r->i[k].alpha * r->i[k].alpha + r->i[k].beta * r->i[k].beta;
	}
	return s * (1.0f / (float)(FOC_REC_N + 1U));
}

void foc_temp_step(struct foc_temp *t, const struct foc_rec *r, float omega, float i2, float dt)
{
	if (!t->ok) {
		return;
	}

	foc_thermal_predict(&t->thermal, dt, (r != NULL) ? rec_i2(r) : i2, omega);

	if (r != NULL) {
		t->recs++;
		for (unsigned int k = 0U; k < FOC_REC_N; k++) {
			struct foc_resist_period in = {
				.b = {.duty = r->duty[k],
				      .i0 = r->i[k],
				      .i1 = r->i[k + 1U],
				      .sc = foc_sincos(r->theta[k]),
				      .vbus = r->vbus},
				.omega = omega,
				.t_pcb = t->t_pcb,
				.use = r->use[k],
			};

			if (foc_resist_period(&t->resist, &in) == FOC_RESIST_UPDATED) {
				(void)foc_thermal_update(&t->thermal, t->resist.r_meas,
							 t->resist.r_meas_var);
			}
		}
	}

	if (t->inv_band > 0.0f) {
		/* NaN-safe: the thermal model keeps tw finite. */
		t->derate = foc_clampf((t->t_limit - t->thermal.tw) * t->inv_band, 0.0f, 1.0f);
	}
}

bool foc_temp_reset(struct foc_temp *t, float ambient)
{
	if (!t->ok || !in_range(ambient, FOC_THERMAL_T_MIN, FOC_THERMAL_T_MAX)) {
		return false;
	}

	struct foc_thermal_params tp = t->thermal.p;
	struct foc_resist_params rp = t->resist.p;
	struct foc_bridge br = t->resist.br;
	float f = 1.0f + tp.alpha * (ambient - tp.t_ref);

	f = fminf(fmaxf(f, FOC_TEMP_R_FACTOR_MIN), FOC_TEMP_R_FACTOR_MAX);
	/* Scale relative to r0 so sigma and rate keep their share of it. */
	float k = tp.r_ref * f / rp.r0;

	rp.r0 *= k;
	rp.r_sigma0 *= k;
	rp.r_rate *= k;
	tp.t0 = ambient;

	struct foc_temp nt = *t;
	bool ok = foc_resist_init(&nt.resist, &rp, &br) && foc_thermal_init(&nt.thermal, &tp);

	if (ok) {
		t->resist = nt.resist;
		t->thermal = nt.thermal;
	}
	return ok;
}
