/*
 * SPDX-License-Identifier: MIT
 *
 * native_sim: the plant's electrical angle stands in for the encoder.
 */

#include <math.h>

#include <zephyr/device.h>
#include <pmsm/plant.h>
#include <pmsm/power_stage_sim.h>

#include "bench.h"

int bench_rotor_mech(float *theta)
{
	const struct device *ps = DEVICE_DT_GET(DT_NODELABEL(ps));
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(ps, &key);

	*theta = (float)remainder(p->theta_m, 2.0 * PLANT_PI);
	power_stage_sim_unlock(ps, key);
	return 0;
}

int bench_rotor_theta_fast(float *theta)
{
	return bench_rotor_theta(theta);
}

int bench_rotor_theta(float *theta)
{
	const struct device *ps = DEVICE_DT_GET(DT_NODELABEL(ps));
	k_spinlock_key_t key;
	struct plant *p = power_stage_sim_lock(ps, &key);

	*theta = (float)p->theta_e;
	power_stage_sim_unlock(ps, key);
	return 0;
}
