/*
 * SPDX-License-Identifier: MIT
 *
 * The simulated motor for the motor tests (sim_plant.h); the only test file
 * with pmsm/plant.h.
 */

#include <math.h>
#include <zephyr/device.h>
#include <zephyr/ztest.h>
#include <pmsm/plant.h>
#include <pmsm/power_stage_sim.h>
#include <pmsm/motors/fit1036.h>

#include "sim_plant.h"

static const struct device *const sim_ps = DEVICE_DT_GET(DT_NODELABEL(ps));

/* The plant, for reads in the interrupt (plant_current_now()); set by plant_reset(). */
static const struct plant *plant_ref;

/* As app.overlay (and hfi.overlay: saturation saliency on the power stage). */
static const struct plant_params plant_prm = {
	.rs = FIT1036_RS,
	.ls = FIT1036_LS,
#if DT_NODE_HAS_PROP(DT_NODELABEL(ps), d_inductance_nano_henries)
	.ld = FIT1036_LD,
	.lq = FIT1036_LQ,
	.dsat = FIT1036_DSAT,
	.cross = FIT1036_CROSS,
#endif
	.psi = FIT1036_PSI,
	.pole_pairs = FIT1036_PP,
	.j = FIT1036_J,
	.b = 0.0f,
	.vbus = 24.0f,
	.ts = 1.0f / DT_PROP(DT_NODELABEL(ps), pwm_frequency_hz),
	.duty_delay = 1U,
	.substeps = 8U,
};

struct sim_rotor plant_get(void)
{
	k_spinlock_key_t key;
	const struct plant *p = power_stage_sim_lock(sim_ps, &key);
	struct sim_rotor r = {
		.wm = p->wm,
		.theta_m = p->theta_m,
		.theta_e = p->theta_e,
		.id = p->id,
		.iq = p->iq,
		.pp = p->pp,
	};

	power_stage_sim_unlock(sim_ps, key);
	return r;
}

void plant_reset(void)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(sim_ps, &key);
	int ret = plant_init(p, &plant_prm);

	plant_ref = p;
	power_stage_sim_unlock(sim_ps, key);
	zassert_ok(ret);
}

void plant_rotor_at(double theta_e, double t_fric)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(sim_ps, &key);

	p->theta_e = theta_e;
	p->t_fric = t_fric;
	power_stage_sim_unlock(sim_ps, key);
}

void plant_load(double t)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(sim_ps, &key);

	p->t_load = t;
	power_stage_sim_unlock(sim_ps, key);
}

void plant_winding(double rw, double r_bridge, double alpha, double t_ref, double tw)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(sim_ps, &key);

	p->rs = rw;
	p->r_bridge = r_bridge;
	p->alpha = alpha;
	p->t_ref = t_ref;
	p->tw = tw;
	p->c_th = 0.0;
	power_stage_sim_unlock(sim_ps, key);
}

double plant_rw_now(void)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(sim_ps, &key);
	double r = plant_rw(p);

	power_stage_sim_unlock(sim_ps, key);
	return r;
}

void plant_detent_rest(double theta_e)
{
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(sim_ps, &key);

	/* Detent rests (t sin(2 theta + ph) = 0, falling) at theta_e and theta_e + pi. */
	p->det[0].n = 2.0;
	p->det[0].t = FIT1036_DETENT2;
	p->det[0].phase = 3.14159265358979 - 2.0 * theta_e;
	p->theta_e = theta_e;
	p->t_fric = FIT1036_FRICTION;
	p->fric_w_eps = 0.01;
	power_stage_sim_unlock(sim_ps, key);
}

double plant_current_now(void)
{
	/* The same context as the plant step (the sim interrupt), so no lock. */
	return (plant_ref != NULL) ? hypot(plant_ref->id, plant_ref->iq) : 0.0;
}

void sim_brk(bool active)
{
	power_stage_sim_brk(sim_ps, active);
}

void sim_offset(double a, double b, double c)
{
	power_stage_sim_set_offset(sim_ps, (float)a, (float)b, (float)c);
}

void sim_deferred_delay(unsigned int periods)
{
	power_stage_sim_deferred_delay(sim_ps, periods);
}
