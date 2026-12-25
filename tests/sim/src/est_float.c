/*
 * SPDX-License-Identifier: MIT
 *
 * est.h on the float core: SI in, SI out.
 */

#include <stddef.h>

#include "drive.h"
#include "est.h"

static struct foc_bridge_params bridge_params(const struct est_bridge_si *p)
{
	struct foc_bridge_params m = {
		.i_dead = p->i_dead,
		.alpha = p->alpha,
		.t_ref = p->t_ref,
		.ld = p->ld,
		.lq = p->lq,
		.rs = p->rs,
		.ts = p->ts,
	};

	for (int x = 0; x < 3; x++) {
		m.t_dead[x] = p->t_dead[x];
		m.r_hs[x] = p->r_hs[x];
		m.r_ls[x] = p->r_ls[x];
		m.r_shunt[x] = p->r_shunt[x];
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
	(void)d;
}

static struct foc_bridge_period period_of(const struct est_period_si *in)
{
	return (struct foc_bridge_period){
		.duty = {in->duty[0], in->duty[1], in->duty[2]},
		.i0 = {in->i0[0], in->i0[1]},
		.i1 = {in->i1[0], in->i1[1]},
		.sc = foc_sincos(in->theta),
		.vbus = in->vbus,
	};
}

void est_bridge_dead_time(const est_bridge_t *b, const struct est_period_si *in, float v[2])
{
	struct foc_bridge_period p = period_of(in);
	struct foc_ab e = foc_bridge_dead_time(b, &p);

	v[0] = e.alpha;
	v[1] = e.beta;
}

void est_bridge_drop(const est_bridge_t *b, const float i[2], const float d[3], float t_pcb,
		     float v[2])
{
	struct foc_ab e = foc_bridge_drop(b, (struct foc_ab){i[0], i[1]},
					  (struct foc_abc){d[0], d[1], d[2]}, t_pcb);

	v[0] = e.alpha;
	v[1] = e.beta;
}

static struct foc_resist_params resist_params(const struct est_resist_si *p)
{
	struct foc_resist_params m = {
		.r0 = p->r0,
		.psi0 = p->psi0,
		.r_sigma0 = p->r_sigma0,
		.psi_sigma0 = p->psi_sigma0,
		.r_rate = p->r_rate,
		.psi_rate = p->psi_rate,
		.v_floor = p->v_floor,
		.i_min = p->i_min,
		.di_max = p->di_max,
		.dw_max = p->dw_max,
		.t_block = p->t_block,
		.n_block = p->n_block,
		.ld = p->ld,
		.lq = p->lq,
		.ts = p->ts,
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
		.b = period_of(b),
		.omega = omega,
		.t_pcb = t_pcb,
		.use = use,
	};

	return (int)foc_resist_period(e, &in);
}

double est_r(const est_resist_t *e)
{
	return (double)e->r;
}

double est_r_var(const est_resist_t *e)
{
	return (double)e->p_rr;
}

double est_psi(const est_resist_t *e)
{
	return (double)e->psi;
}

double est_psi_var(const est_resist_t *e)
{
	return (double)e->p_pp;
}

double est_r_meas(const est_resist_t *e)
{
	return (double)e->r_meas;
}

double est_r_meas_var(const est_resist_t *e)
{
	return (double)e->r_meas_var;
}

uint32_t est_resist_updates(const est_resist_t *e)
{
	return e->updates;
}

static struct foc_thermal_params thermal_params(const struct est_thermal_si *p)
{
	struct foc_thermal_params m = {
		.r_ref = p->r_ref,
		.t_ref = p->t_ref,
		.alpha = p->alpha,
		.c_th = p->c_th,
		.r_th = p->r_th,
		.p_w1 = p->p_w1,
		.p_w2 = p->p_w2,
		.t0 = p->t0,
		.t_sigma0 = p->t_sigma0,
		.w_rate = p->w_rate,
		.amb_rate = p->amb_rate,
	};

	return m;
}

bool est_thermal_init(est_thermal_t *t, const struct est_thermal_si *p)
{
	struct foc_thermal_params m = thermal_params(p);

	return foc_thermal_init(t, &m);
}

void est_thermal_predict(est_thermal_t *t, float dt, float i2, float omega)
{
	foc_thermal_predict(t, dt, i2, omega);
}

bool est_thermal_update(est_thermal_t *t, double r, double r_var)
{
	return foc_thermal_update(t, (float)r, (float)r_var);
}

double est_tw(const est_thermal_t *t)
{
	return (double)t->tw;
}

double est_tamb(const est_thermal_t *t)
{
	return (double)t->tamb;
}

double est_tw_var(const est_thermal_t *t)
{
	return (double)t->p_ww;
}

double est_tamb_var(const est_thermal_t *t)
{
	return (double)t->p_aa;
}

double est_loss(const est_thermal_t *t)
{
	return (double)t->p_loss;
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
		.t_pcb = t_pcb,
		.t_limit = t_limit,
		.t_band = t_band,
	};

	return foc_temp_init(t, &m);
}

bool est_temp_step(est_temp_t *t, struct drive *d, float dt)
{
	struct foc_rec *r = &d->c.rec;
	bool ready = foc_rec_ready(r);
	float i2 = d->st.i.d * d->st.i.d + d->st.i.q * d->st.i.q;

	foc_temp_step(t, ready ? r : NULL, d->st.omega_f, i2, dt);
	if (ready) {
		foc_rec_request(r);
	}
	return ready;
}

double est_temp_derate(const est_temp_t *t)
{
	return (double)t->derate;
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
