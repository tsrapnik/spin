/*
 * SPDX-License-Identifier: MIT
 *
 * est.h on the fixed core: SI to per unit on the drive's test bases
 * (drive.h), temperatures to milli-degrees, duties to Q16.
 */

#include <math.h>
#include <stddef.h>
#include <zephyr/sys/util.h>

#include "drive.h"
#include "est.h"

#define T_BASE  (1.0 / DRIVE_W_BASE)
#define R_BASE  (DRIVE_V_BASE / DRIVE_I_BASE)
#define L_BASE  (R_BASE * T_BASE)
#define F_BASE  (DRIVE_V_BASE * T_BASE)       /* flux linkage, Wb */
#define P_BASE  (DRIVE_V_BASE * DRIVE_I_BASE) /* power, W */
#define VAR_ONE 72057594037927936.0           /* 2^56 */

static foc_q q_of(double x)
{
	double r = round(x * 268435456.0);

	if (!(r < 2147483647.0)) {
		return (r == r) ? INT32_MAX : 0;
	}
	return (r <= -2147483648.0) ? INT32_MIN : (foc_q)r;
}

static double d_of(foc_q x)
{
	return (double)x / 268435456.0;
}

static int32_t milli(float x)
{
	double r = round((double)x * 1e3);

	return (r >= 2147483647.0) ? INT32_MAX : ((r <= -2147483648.0) ? INT32_MIN : (int32_t)r);
}

static uint16_t q16(float d)
{
	double r = round((double)d * 65536.0);

	return (r >= 65535.0) ? 65535U : ((r <= 0.0) ? 0U : (uint16_t)r);
}

static struct foc_bridge_params bridge_params(const struct est_bridge_si *p)
{
	struct foc_bridge_params m = {
		.i_dead = q_of((double)p->i_dead / DRIVE_I_BASE),
		.alpha_ppm = milli(p->alpha * 1e3f),
		.t_ref_mc = milli(p->t_ref),
		.ld = q_of((double)p->ld / L_BASE),
		.lq = q_of((double)p->lq / L_BASE),
		.rs = q_of((double)p->rs / R_BASE),
		.ts = q_of((double)p->ts / T_BASE),
	};

	for (int x = 0; x < 3; x++) {
		m.t_dead[x] = q_of((double)p->t_dead[x] / T_BASE);
		m.r_hs[x] = q_of((double)p->r_hs[x] / R_BASE);
		m.r_ls[x] = q_of((double)p->r_ls[x] / R_BASE);
		m.r_shunt[x] = q_of((double)p->r_shunt[x] / R_BASE);
	}
	/* Non-finite SI values have no per-unit form: rejected as the float core does. */
	const float all[] = {p->t_dead[0],  p->t_dead[1],  p->t_dead[2],  p->i_dead,  p->r_hs[0],
			     p->r_hs[1],    p->r_hs[2],    p->r_ls[0],    p->r_ls[1], p->r_ls[2],
			     p->r_shunt[0], p->r_shunt[1], p->r_shunt[2], p->alpha,   p->t_ref,
			     p->ld,         p->lq,         p->rs,         p->ts};
	bool ok = true;

	for (size_t k = 0; k < ARRAY_SIZE(all); k++) {
		ok = ok && isfinite(all[k]);
	}
	if (!ok) {
		m.ts = 0; /* rejected by the core */
	}
	return m;
}

bool est_bridge_init(est_bridge_t *b, const struct est_bridge_si *p)
{
	struct foc_bridge_params m = bridge_params(p);

	return foc_bridge_init(b, &m);
}

void est_duty(float d[3])
{
	for (int x = 0; x < 3; x++) {
		d[x] = (float)q16(d[x]) / 65536.0f;
	}
}

static struct foc_ab ab_of(const float v[2])
{
	return (struct foc_ab){q_of((double)v[0] / DRIVE_I_BASE),
			       q_of((double)v[1] / DRIVE_I_BASE)};
}

static void v_out(struct foc_ab e, float v[2])
{
	v[0] = (float)(d_of(e.alpha) * DRIVE_V_BASE);
	v[1] = (float)(d_of(e.beta) * DRIVE_V_BASE);
}

void est_bridge_dead_time(const est_bridge_t *b, const struct est_period_si *in, float v[2])
{
	struct foc_bridge_period p = {
		.duty = {q16(in->duty[0]), q16(in->duty[1]), q16(in->duty[2])},
		.i0 = ab_of(in->i0),
		.i1 = ab_of(in->i1),
		.sc = foc_q_sincos(foc_ang_from_rad(q_of((double)drive_wrap_pi(in->theta)))),
		.vbus = q_of((double)in->vbus / DRIVE_V_BASE),
	};

	v_out(foc_bridge_dead_time(b, &p), v);
}

void est_bridge_drop(const est_bridge_t *b, const float i[2], const float d[3], float t_pcb,
		     float v[2])
{
	struct foc_duty_q16 du = {q16(d[0]), q16(d[1]), q16(d[2])};

	v_out(foc_bridge_drop(b, ab_of(i), du, milli(t_pcb)), v);
}

static foc_q r_q(float x)
{
	return q_of((double)x / R_BASE);
}

static struct foc_resist_params resist_params(const struct est_resist_si *p)
{
	struct foc_resist_params m = {
		.r0 = r_q(p->r0),
		.psi0 = q_of((double)p->psi0 / F_BASE),
		.r_sigma0 = r_q(p->r_sigma0),
		.psi_sigma0 = q_of((double)p->psi_sigma0 / F_BASE),
		.r_rate = r_q(p->r_rate),
		.psi_rate = q_of((double)p->psi_rate / F_BASE),
		.v_floor = q_of((double)p->v_floor / DRIVE_V_BASE),
		.i_min = q_of((double)p->i_min / DRIVE_I_BASE),
		.di_max = q_of((double)p->di_max / DRIVE_I_BASE),
		.dw_max = q_of((double)p->dw_max / DRIVE_W_BASE),
		.t_block_us = (uint32_t)lround((double)p->t_block * 1e6),
		.n_block = p->n_block,
		.ld = q_of((double)p->ld / L_BASE),
		.lq = q_of((double)p->lq / L_BASE),
		.ts = q_of((double)p->ts / T_BASE),
	};

	return m;
}

bool est_resist_init(est_resist_t *e, const struct est_resist_si *p, const est_bridge_t *b)
{
	struct foc_resist_params m = resist_params(p);

	return foc_resist_init(e, &m, b);
}

int est_resist_period(est_resist_t *e, const struct est_period_si *b, float omega, float t_pcb,
		      unsigned char use)
{
	struct foc_resist_period in = {
		.b = {.duty = {q16(b->duty[0]), q16(b->duty[1]), q16(b->duty[2])},
		      .i0 = ab_of(b->i0),
		      .i1 = ab_of(b->i1),
		      .sc = foc_q_sincos(foc_ang_from_rad(q_of((double)drive_wrap_pi(b->theta)))),
		      .vbus = q_of((double)b->vbus / DRIVE_V_BASE)},
		.omega = q_of((double)omega / DRIVE_W_BASE),
		.t_pcb_mc = milli(t_pcb),
		.use = use,
	};

	return (int)foc_resist_period(e, &in);
}

double est_r(const est_resist_t *e)
{
	return d_of(e->r) * R_BASE;
}

double est_r_var(const est_resist_t *e)
{
	return (double)e->p_rr / VAR_ONE * R_BASE * R_BASE;
}

double est_psi(const est_resist_t *e)
{
	return d_of(e->psi) * F_BASE;
}

double est_psi_var(const est_resist_t *e)
{
	return (double)e->p_pp / VAR_ONE * F_BASE * F_BASE;
}

double est_r_meas(const est_resist_t *e)
{
	return d_of(e->r_meas) * R_BASE;
}

double est_r_meas_var(const est_resist_t *e)
{
	return (double)e->r_meas_var / VAR_ONE * R_BASE * R_BASE;
}

uint32_t est_resist_updates(const est_resist_t *e)
{
	return e->updates;
}

static uint32_t u32_of(double x)
{
	double r = round(x);

	return (r >= 4294967295.0) ? UINT32_MAX : ((r <= 0.0 || r != r) ? 0U : (uint32_t)r);
}

static struct foc_thermal_params thermal_params(const struct est_thermal_si *p)
{
	double tau = (double)p->c_th * (double)p->r_th;
	struct foc_thermal_params m = {
		.r_ref = r_q(p->r_ref),
		.t_ref_mc = milli(p->t_ref),
		.alpha_ppm = milli(p->alpha * 1e3f),
		.tau_ms = u32_of(tau * 1e3),
		.r_th_mk = milli((float)((double)p->r_th * P_BASE)),
		.p_w1 = q_of((double)p->p_w1 * DRIVE_W_BASE / P_BASE),
		.p_w2 = q_of((double)p->p_w2 * DRIVE_W_BASE * DRIVE_W_BASE / P_BASE),
		.t0_mc = milli(p->t0),
		.t_sigma0_mk = milli(p->t_sigma0),
		.w_rate_mk = milli(p->w_rate),
		.amb_rate_mk = milli(p->amb_rate),
	};

	if (!(p->c_th > 0.0f && p->r_th > 0.0f)) {
		m.tau_ms = 0U; /* rejected by the core */
	}
	return m;
}

bool est_thermal_init(est_thermal_t *t, const struct est_thermal_si *p)
{
	struct foc_thermal_params m = thermal_params(p);

	return foc_thermal_init(t, &m);
}

void est_thermal_predict(est_thermal_t *t, float dt, float i2, float omega)
{
	foc_thermal_predict(t, u32_of((double)dt * 1e6),
			    q_of((double)i2 / (DRIVE_I_BASE * DRIVE_I_BASE)),
			    q_of((double)omega / DRIVE_W_BASE));
}

bool est_thermal_update(est_thermal_t *t, double r, double r_var)
{
	double v = round(r_var / (R_BASE * R_BASE) * VAR_ONE);

	return foc_thermal_update(t, q_of(r / R_BASE),
				  (v >= 9.2e18) ? INT64_MAX : ((v > 0.0) ? (int64_t)v : 0));
}

double est_tw(const est_thermal_t *t)
{
	return (double)t->tw_uc * 1e-6;
}

double est_tamb(const est_thermal_t *t)
{
	return (double)t->tamb_uc * 1e-6;
}

double est_tw_var(const est_thermal_t *t)
{
	return (double)t->p_ww * 1e-12;
}

double est_tamb_var(const est_thermal_t *t)
{
	return (double)t->p_aa * 1e-12;
}

double est_loss(const est_thermal_t *t)
{
	return d_of(t->p_loss) * P_BASE;
}

uint32_t est_thermal_updates(const est_thermal_t *t)
{
	return t->updates;
}

bool est_temp_init(est_temp_t *t, const struct est_bridge_si *b, const struct est_resist_si *r,
		   const struct est_thermal_si *th, float t_pcb, float t_limit, float t_band)
{
	struct foc_temp_params m = {
		.bridge = bridge_params(b),
		.resist = resist_params(r),
		.thermal = thermal_params(th),
		.t_pcb_mc = milli(t_pcb),
		.t_limit_mc = milli(t_limit),
		.t_band_mk = milli(t_band),
	};

	return foc_temp_init(t, &m);
}

bool est_temp_step(est_temp_t *t, struct drive *d, float dt)
{
	struct foc_rec *r = &d->fc.rec;
	bool ready = foc_rec_ready(r);
	int64_t i2 =
		((int64_t)d->fst.i.d * d->fst.i.d + (int64_t)d->fst.i.q * d->fst.i.q) >> FOC_Q_FRAC;

	foc_temp_step(t, ready ? r : NULL, d->fst.omega_f, foc_q_sat(i2), u32_of((double)dt * 1e6));
	if (ready) {
		foc_rec_request(r);
	}
	return ready;
}

double est_temp_derate(const est_temp_t *t)
{
	return d_of(t->derate);
}

const est_resist_t *est_temp_resist(const est_temp_t *t)
{
	return &t->resist;
}

const est_thermal_t *est_temp_thermal(const est_temp_t *t)
{
	return &t->thermal;
}

uint32_t est_temp_recs(const est_temp_t *t)
{
	return t->recs;
}
