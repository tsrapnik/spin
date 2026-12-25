/*
 * SPDX-License-Identifier: MIT
 *
 * Winding temperature while the drive runs (v5, W4.2), fixed core: bridge
 * model, resistance estimator and thermal model, fed by the controller's
 * records; see pmsm/foc.h. Runs in the thread.
 */

#include <stddef.h>
#include <pmsm/foc_fixed.h>

static bool in_range(int32_t x, int32_t lo, int32_t hi)
{
	return x >= lo && x <= hi;
}

bool foc_temp_init(struct foc_temp *t, const struct foc_temp_params *p)
{
	struct foc_bridge br;
	bool ok = foc_bridge_init(&br, &p->bridge);

	*t = (struct foc_temp){.derate = FOC_Q_ONE};
	ok = foc_resist_init(&t->resist, &p->resist, &br) && ok;
	ok = foc_thermal_init(&t->thermal, &p->thermal) && ok;
	ok = ok && in_range(p->t_pcb_mc, FOC_BRIDGE_T_MIN_MC, FOC_BRIDGE_T_MAX_MC) &&
	     in_range(p->t_limit_mc, (int32_t)(FOC_THERMAL_T_MIN_UC / 1000),
		      (int32_t)(FOC_THERMAL_T_MAX_UC / 1000)) &&
	     in_range(p->t_band_mk, 0, 100000);
	if (!ok) {
		return false;
	}
	t->t_pcb_mc = p->t_pcb_mc;
	t->t_limit_uc = (int64_t)p->t_limit_mc * 1000;
	t->t_band_uc = (int64_t)p->t_band_mk * 1000;
	t->ok = true;
	return true;
}

/* Mean |i|^2 over the record's samples, per unit squared, saturated. */
static foc_q rec_i2(const struct foc_rec *r)
{
	int64_t s = 0;

	for (unsigned int k = 0U; k <= FOC_REC_N; k++) {
		/* Each square below 2^62, shifted below 2^34: the sum fits. */
		s += ((int64_t)r->i[k].alpha * r->i[k].alpha) >> FOC_Q_FRAC;
		s += ((int64_t)r->i[k].beta * r->i[k].beta) >> FOC_Q_FRAC;
	}
	return foc_q_sat(s / (int64_t)(FOC_REC_N + 1U));
}

void foc_temp_step(struct foc_temp *t, const struct foc_rec *r, foc_q omega, foc_q i2,
		   uint32_t dt_us)
{
	if (!t->ok) {
		return;
	}

	foc_thermal_predict(&t->thermal, dt_us, (r != NULL) ? rec_i2(r) : i2, omega);

	if (r != NULL) {
		t->recs++;
		for (unsigned int k = 0U; k < FOC_REC_N; k++) {
			struct foc_resist_period in = {
				.b = {.duty = r->duty[k],
				      .i0 = r->i[k],
				      .i1 = r->i[k + 1U],
				      .sc = foc_q_sincos(r->theta[k]),
				      .vbus = r->vbus},
				.omega = omega,
				.t_pcb_mc = t->t_pcb_mc,
				.use = r->use[k],
			};

			if (foc_resist_period(&t->resist, &in) == FOC_RESIST_UPDATED) {
				(void)foc_thermal_update(&t->thermal, t->resist.r_meas,
							 t->resist.r_meas_var);
			}
		}
	}

	if (t->t_band_uc > 0) {
		/* (limit - tw) / band in per unit, clamped to [0, 1]. */
		int64_t d = t->t_limit_uc - t->thermal.tw_uc;

		if (d <= 0) {
			t->derate = 0;
		} else if (d >= t->t_band_uc) {
			t->derate = FOC_Q_ONE;
		} else {
			t->derate = (foc_q)((d << FOC_Q_FRAC) / t->t_band_uc);
		}
	}
}

/* x k / d, saturated; d > 0. Thread context (64-bit division allowed). */
static foc_q scale(foc_q x, int64_t k, int64_t d)
{
	return foc_q_sat((int64_t)x * k / d);
}

bool foc_temp_reset(struct foc_temp *t, int32_t ambient_mc)
{
	if (!t->ok || !in_range(ambient_mc, (int32_t)(FOC_THERMAL_T_MIN_UC / 1000),
				(int32_t)(FOC_THERMAL_T_MAX_UC / 1000))) {
		return false;
	}

	struct foc_thermal_params tp = t->thermal.p;
	struct foc_resist_params rp = t->resist.p;
	struct foc_bridge br = t->resist.br;
	/* alpha (T - t_ref) in ppm: |.| <= 20000 * 310000 / 1000. */
	int64_t ppm = (int64_t)tp.alpha_ppm * ((int64_t)ambient_mc - tp.t_ref_mc) / 1000;
	int64_t f = FOC_Q_ONE + ppm * FOC_Q_ONE / 1000000;

	if (f > FOC_TEMP_R_FACTOR_MAX) {
		f = FOC_TEMP_R_FACTOR_MAX;
	} else if (f < FOC_TEMP_R_FACTOR_MIN) {
		f = FOC_TEMP_R_FACTOR_MIN;
	}
	/* New r0 = r_ref f; sigma and rate keep their share of r0. */
	foc_q r0 = scale(tp.r_ref, f, FOC_Q_ONE);

	rp.r_sigma0 = scale(rp.r_sigma0, r0, rp.r0);
	rp.r_rate = scale(rp.r_rate, r0, rp.r0);
	rp.r0 = r0;
	tp.t0_mc = ambient_mc;

	struct foc_temp nt = *t;
	bool ok = foc_resist_init(&nt.resist, &rp, &br) && foc_thermal_init(&nt.thermal, &tp);

	if (ok) {
		t->resist = nt.resist;
		t->thermal = nt.thermal;
	}
	return ok;
}
