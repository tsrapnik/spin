/*
 * SPDX-License-Identifier: MIT
 *
 * HFI bench (v2, Z1): the AS5600 on the FIT1036 as the reference encoder,
 * a fixed-angle current loop and HF injection on the power stage.
 * Everything runs from the shell ("enc ...", "drive ...", "hfi ...", see
 * README.rst). On native_sim, main() first checks the injection and the
 * fit against the round-rotor plant.
 */

#include <math.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>
#include <pmsm/motors/fit1036.h>
#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
#include <pmsm/plant.h>
#include <pmsm/power_stage_sim.h>
#endif

#include "bench.h"

#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
#define PS_NODE DT_NODELABEL(ps)
/* Incremental inductances of the simulated plant, H (0 in DT: the phase inductance). */
#define PS_L(prop)                                                                                 \
	((DT_PROP(PS_NODE, prop) != 0 ? DT_PROP(PS_NODE, prop)                                     \
				      : DT_PROP(PS_NODE, inductance_nano_henries)) *               \
	 1e-9f)

/*
 * The sweep must find the plant: mean step V_h T_s (1/L_d + 1/L_q) / 2,
 * L_d and L_q, the axis on the rotor's d axis.
 */
static void self_check(void)
{
	struct hfi_sweep_cfg cfg = {.vh = 2.0f, .ms = 20U, .steps = 36U, .off_after = true};
	struct hfi_fit fit;
	float ld = PS_L(d_inductance_nano_henries);
	float lq = PS_L(q_inductance_nano_henries);
	const struct device *ps = DEVICE_DT_GET(PS_NODE);
	k_spinlock_key_t key;

	/*
	 * Clamp the rotor, as on the bench: the frictionless plant would turn
	 * under the small reluctance torque of the injection.
	 */
	power_stage_sim_lock(ps, &key)->j = 1e9;
	power_stage_sim_unlock(ps, key);

	int ret = hfi_sweep(&cfg, NULL, &fit);
	float step = cfg.vh * drive_ts() * 0.5f * (1.0f / ld + 1.0f / lq);
	float e_step = fit.step / step - 1.0f;
	float e_ld = fit.ld / ld - 1.0f;
	float e_lq = fit.lq / lq - 1.0f;
	float ks = (lq - ld) / (lq + ld);
	bool round = ld == lq;
	bool ok = ret == 0 && fabsf(e_step) < 0.01f && fabsf(e_ld) < 0.02f && fabsf(e_lq) < 0.02f &&
		  fabsf(fit.ks - ks) < 0.005f && (round || fabsf(fit.delta) < 0.02f) &&
		  isfinite(fit.ang_sd_1ms);

	printk("hfi self-check: %s (%d; step %+.2f %%, L_d %+.2f %%, L_q %+.2f %%, k_s %.2f %% vs "
	       "%.2f %%, axis %.2f deg, angle sd %.2f deg from 1 ms)\n",
	       ok ? "ok" : "FAILED", ret, (double)(e_step * 100.0f), (double)(e_ld * 100.0f),
	       (double)(e_lq * 100.0f), (double)(fit.ks * 100.0f), (double)(ks * 100.0f),
	       (double)(fit.delta * 57.2958f), (double)(fit.ang_sd_1ms * 57.2958f));

	if (round) {
		return; /* No polarity contrast: the zero-speed start refuses (FOC_FAULT_HFI). */
	}

	/*
	 * Zero-speed starts with the library (Z5.1 method): free rotor with
	 * some friction, 6 positions; all must lock on d.
	 */
	struct zs_pol_result r;
	k_spinlock_key_t k2;
	struct plant *p = power_stage_sim_lock(ps, &k2);

	p->j = FIT1036_J;
	p->t_fric = 0.005;
	power_stage_sim_unlock(ps, k2);
	ret = zs_pol(NULL, 6U, 0.8f, &r);
	ok = ret == 0 && r.ok == r.n && r.n == 6U && r.err_max < 5.0f && r.moved_max < 5.0f &&
	     r.ratio_min > 0.03f;
	printk("zs self-check: %s (%d; %u/%u correct, %u flipped, err max %.2f deg el, motion %.3f "
	       "deg mech, |ratio - 1| >= %.4f)\n",
	       ok ? "ok" : "FAILED", ret, r.ok, r.n, r.flipped, (double)r.err_max,
	       (double)r.moved_max, (double)r.ratio_min);
}
#endif

int main(void)
{
	int ret = drive_init();

	if (ret != 0) {
		printk("power stage: init failed (%d)\n", ret);
		return 0;
	}
#if DT_NODE_EXISTS(DT_NODELABEL(enc))
	const struct device *enc = DEVICE_DT_GET(DT_NODELABEL(enc));

	if (!device_is_ready(enc)) {
		printk("%s: not ready (I2C bus)\n", enc->name);
	}
#endif
#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
	self_check();
#endif
	printk("hfi bench ready: 'enc angle', 'enc map', 'hfi sweep 2000', 'hfi pol 2000 500', "
	       "'zs pol 36'\n");
	return 0;
}
