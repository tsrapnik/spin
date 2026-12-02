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
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>
#include <pmsm/motors/fit1036.h>
#if defined(CONFIG_PMSM_POWER_STAGE_SIM)
#include <pmsm/plant.h>
#include <pmsm/power_stage_sim.h>
#endif

#include "bench.h"

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
#include <zephyr/shell/shell.h>
#include <pmsm/power_stage.h>
#include <pmsm/power_stage_stm32.h>

static unsigned int ns(float s)
{
	return (unsigned int)(s * 1e9f + 0.5f);
}

/* ps timing: ADC interrupt timing since the previous call (as samples/motor_basic). */
static int cmd_ps_timing(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	const struct device *ps = DEVICE_DT_GET(DT_NODELABEL(ps));
	const struct power_stage_info *info = power_stage_get_info(ps);
	struct power_stage_stm32_timing t;
	int ret = power_stage_stm32_timing(ps, &t, true);

	if (ret != 0) {
		shell_error(sh, "no timing (%d)", ret);
		return ret;
	}
	shell_print(sh,
		    "%u interrupts since the last call, times in ns after the counter peak:", t.n);
	shell_print(sh, "  entry   %u..%u", ns(t.entry_min), ns(t.entry_max));
	shell_print(sh, "  run     mean %u, max %u (%u %% of the period)", ns(t.run_mean),
		    ns(t.run_max), (unsigned int)(t.run_max / info->ts * 100.0f + 0.5f));
	shell_print(sh, "  end     max %u (%u %% of the period)", ns(t.end_max),
		    (unsigned int)(t.end_max / info->ts * 100.0f + 0.5f));
	shell_print(sh, "  late    %u (ended after the next peak; must be 0)", t.late);
	if (t.late != 0U) {
		shell_warn(sh, "ADC interrupt overran the period %u times", t.late);
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(ps_cmds,
			       SHELL_CMD(timing, NULL, "ADC interrupt timing since the last call",
					 cmd_ps_timing),
			       SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(ps, &ps_cmds, "Power stage", NULL);
#endif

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

	/* Position loop (v3, P4.1): one cycle of +-2 turns, back to the same place. */
	float err = 0.0f, trend = 0.0f;

	ret = zs_start(0.0f);
	for (int t = 0; ret == 0 && t < 1000 && zs_get(NULL) != FOC_STATE_RUN; t++) {
		k_msleep(1);
	}
	ret = (ret == 0) ? zs_rep(NULL, 1U, 2.0f, 300.0f, &err, &trend) : ret;
	zs_stop();
	ok = ret == 0 && err < 1.0f;
	printk("zs pos self-check: %s (%d; returns within %.3f deg mech)\n", ok ? "ok" : "FAILED",
	       ret, (double)err);

	/*
	 * Touch probe periods (cm every 5) while holding at standstill: the
	 * drive must stay in RUN with the angle on the rotor's, as without.
	 */
	struct zs_status zst;
	float th_err[2] = {0.0f, 0.0f};

	ret = zs_start(0.0f);
	for (int t = 0; ret == 0 && t < 1000 && zs_get(NULL) != FOC_STATE_RUN; t++) {
		k_msleep(1);
	}
	k_msleep(200);
	for (int pass = 0; pass < 2 && ret == 0; pass++) {
		cm_set_every(pass == 0 ? 0U : 5U);
		for (int t = 0; t < 500; t++) {
			float rotor;

			k_msleep(1);
			if (zs_get(&zst) != FOC_STATE_RUN) {
				ret = -EIO;
				break;
			}
			if (bench_rotor_theta(&rotor) == 0) {
				th_err[pass] =
					fmaxf(th_err[pass], fabsf(foc_wrap_pi(zst.theta - rotor)));
			}
		}
	}
	cm_set_every(0U);
	(void)zs_get(&zst);
	zs_stop();
	ok = ret == 0 && th_err[1] < th_err[0] + 0.02f;
	printk("zs probe self-check: %s (%d; state %d, faults 0x%x, angle error <= %.1f deg el "
	       "without, %.1f with)\n",
	       ok ? "ok" : "FAILED", ret, (int)zst.state, zst.faults,
	       (double)(th_err[0] * 57.2958f), (double)(th_err[1] * 57.2958f));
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
	       "'zs pol 36'; position: 'zs start', 'zs hold 20', 'zs rep 20', 'zs step 90', "
	       "'zs slow 1 30'\n");
	return 0;
}
