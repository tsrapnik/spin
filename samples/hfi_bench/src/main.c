/*
 * SPDX-License-Identifier: MIT
 *
 * HFI bench (v2, Z1): the AS5600 on the FIT1036 as the reference encoder,
 * and a fixed-angle current hold on the power stage. Everything runs from
 * the shell ("enc ...", "drive ...", see README.rst).
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>

#include "bench.h"

int main(void)
{
	const struct device *enc = DEVICE_DT_GET(DT_NODELABEL(enc));
	int ret = drive_init();

	if (ret != 0) {
		printk("power stage: init failed (%d)\n", ret);
		return 0;
	}
	if (!device_is_ready(enc)) {
		printk("%s: not ready (I2C bus)\n", enc->name);
	}
	printk("hfi bench ready: 'enc angle', 'enc align', 'enc rate', 'enc noise', 'drive "
	       "status'\n");
	return 0;
}
