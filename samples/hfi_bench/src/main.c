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

#include "bench.h"

/* Round rotor: the step must be V_h T_s / L_s and the saliency zero. */
static void self_check(void)
{
	struct hfi_sweep_cfg cfg = {.vh = 2.0f, .ms = 20U, .steps = 36U, .off_after = true};
	struct hfi_fit fit;
	int ret = hfi_sweep(&cfg, NULL, &fit);
	float expect = cfg.vh * drive_ts() / FIT1036_LS;
	float err = fit.step / expect - 1.0f;

	if (ret == 0 && fabsf(err) < 0.01f && fabsf(fit.ks) < 0.002f &&
	    fit.ang_sd_1ms == fit.ang_sd_1ms) {
		printk("hfi self-check: ok (step %+.3f %%, k_s %.4f %%)\n", (double)(err * 100.0f),
		       (double)(fit.ks * 100.0f));
	} else {
		printk("hfi self-check: FAILED (%d, step %+.3f %%, k_s %.4f %%)\n", ret,
		       (double)(err * 100.0f), (double)(fit.ks * 100.0f));
	}
}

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
	if (IS_ENABLED(CONFIG_PMSM_POWER_STAGE_SIM)) {
		self_check();
	}
	printk("hfi bench ready: 'enc angle', 'enc map', 'hfi sweep 2000', 'hfi pol 2000 500'\n");
	return 0;
}
