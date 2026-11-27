/*
 * SPDX-License-Identifier: MIT
 *
 * M5.1 check: fixed duties of 25, 50 and 75 % on phases a, b, c, rewritten
 * from the per-cycle callback, which also toggles a debug pin. The bridge
 * enables stay off, so this runs safely with or without the power board.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <pmsm/power_stage.h>

static const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));
static const struct gpio_dt_spec dbg = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), debug_gpios);

static void on_cycle(const struct device *dev, const struct power_stage_sample *s, void *user)
{
	ARG_UNUSED(s);
	ARG_UNUSED(user);

	(void)gpio_pin_toggle_dt(&dbg);
	power_stage_set_duty(dev, 0.25f, 0.5f, 0.75f);
}

int main(void)
{
	if (!device_is_ready(ps) || !gpio_is_ready_dt(&dbg)) {
		printk("power stage or debug pin not ready\n");
		return 0;
	}
	(void)gpio_pin_configure_dt(&dbg, GPIO_OUTPUT_INACTIVE);

	const struct power_stage_info *info = power_stage_get_info(ps);

	printk("PWM %u Hz (ts %u ns), max duty %u/1000, dead time %u ns (gate driver)\n",
	       (unsigned int)(1.0f / info->ts + 0.5f), (unsigned int)(info->ts * 1e9f + 0.5f),
	       (unsigned int)(info->max_duty * 1000.0f + 0.5f),
	       (unsigned int)(info->dead_time * 1e9f + 0.5f));

	(void)power_stage_register_cb(ps, on_cycle, NULL);
	printk("duties 25/50/75 %% on PA8/PA9/PA10; PA5 toggles at each update (counter peak); "
	       "bridge disabled\n");
	return 0;
}
