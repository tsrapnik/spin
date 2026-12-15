/*
 * SPDX-License-Identifier: MIT
 *
 * Power-stage check (M5.1, M5.2): duties of 25 and 75 % on phases a and c;
 * phase b alternates between 45 and 55 % every period, and the debug pin
 * shows which one the callback wrote last (high = 55 %), so the scope shows
 * when a written duty reaches the output.
 *
 * Prints the sampled currents and bus voltage averaged over 0.5 s, before
 * and after offset calibration, and the callback start time after the
 * counter peak. The bridge starts disabled; the user button (sw0) toggles
 * it, for scoping the phase outputs. Run it without a motor: the fixed
 * duties would drive a DC current through the windings.
 *
 * Break check (M5.3): pulling EN/FAULT (PB12, CN10-16) to GND while the
 * bridge is on switches it off in hardware; the sample prints the break and
 * the button stays without effect while the pin is held low.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/sys_io.h>
#include <pmsm/power_stage.h>
#include <pmsm/power_stage_stm32.h>

static const struct device *const ps = DEVICE_DT_GET(DT_NODELABEL(ps));
static const struct gpio_dt_spec dbg = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), debug_gpios);
static const struct gpio_dt_spec btn = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);

/* TIM1 registers, to time the callback against the counter peak. */
#define TIM_BASE DT_REG_ADDR(DT_PARENT(DT_NODELABEL(ps)))
#define TIM_CR1  (TIM_BASE + 0x00U)
#define TIM_CNT  (TIM_BASE + 0x24U)
#define TIM_ARR  (TIM_BASE + 0x2CU)
#define CR1_DIR  BIT(4)

/* Q16 duty of \p pm per mille. */
#define DUTY(pm) ((uint16_t)POWER_STAGE_Q16_PERMILLE(pm))

/* Sums over the current report interval in power-stage counts; written by the callback. */
struct sums {
	int32_t ia, ib, ic;
	uint32_t vbus;
	int16_t ia_min, ia_max;
	uint32_t lat_min, lat_max; /* Timer ticks from the peak to the callback. */
	uint32_t n;
};

static struct sums acc;
static atomic_t breaks; /* POWER_STAGE_FLAG_BREAK samples seen. */

static void on_cycle(const struct device *dev, const struct power_stage_sample *s, void *user)
{
	ARG_UNUSED(user);

	static bool wide;
	uint32_t cnt = sys_read32(TIM_CNT);
	uint32_t arr = sys_read32(TIM_ARR);
	/* Past the peak the counter runs down; before it, count the rest up. */
	uint32_t lat = (sys_read32(TIM_CR1) & CR1_DIR) != 0U ? arr - cnt : arr + cnt;

	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		atomic_inc(&breaks);
	}

	wide = !wide;
	(void)gpio_pin_set_dt(&dbg, wide ? 1 : 0);
	if (IS_ENABLED(CONFIG_SAMPLE_DC_CURRENT)) {
		power_stage_set_duty(dev, DUTY(500), DUTY(470), DUTY(530));
	} else {
		power_stage_set_duty(dev, DUTY(250), wide ? DUTY(550) : DUTY(450), DUTY(750));
	}

	acc.ia += s->ia;
	acc.ib += s->ib;
	acc.ic += s->ic;
	acc.vbus += s->vbus;
	acc.ia_min = (acc.n == 0U || s->ia < acc.ia_min) ? s->ia : acc.ia_min;
	acc.ia_max = (acc.n == 0U || s->ia > acc.ia_max) ? s->ia : acc.ia_max;
	acc.lat_min = (acc.n == 0U || lat < acc.lat_min) ? lat : acc.lat_min;
	acc.lat_max = (acc.n == 0U || lat > acc.lat_max) ? lat : acc.lat_max;
	acc.n++;
}

/* Mean of \p n samples summing to \p sum counts of \p lsb_u micro-units, in milli-units. */
static int milli(int64_t sum, uint32_t n, uint32_t lsb_u)
{
	int64_t x = sum * (int64_t)lsb_u;
	int64_t d = (int64_t)n * 1000;

	return (int)((x + (x >= 0 ? d / 2 : -d / 2)) / d);
}

static void report(const char *what)
{
	/* The callback may be zero-latency: irq_lock() would not hold it off. */
	bool was = power_stage_stm32_cb_mask(ps);
	struct sums a = acc;

	acc.n = 0U;
	acc.ia = acc.ib = acc.ic = 0;
	acc.vbus = 0U;
	power_stage_stm32_cb_unmask(ps, was);

	if (a.n == 0U) {
		printk("%s: no samples\n", what);
		return;
	}

	const struct power_stage_info *info = power_stage_get_info(ps);
	uint32_t i_lsb = info->current_lsb_ua;

	/* 72 timer ticks per us at 144 MHz; printed in 0.1 us. */
	printk("%s: ia %d ib %d ic %d mA (ia %d..%d mA), vbus %d mV, %u samples, "
	       "callback %u..%u x0.1 us after the peak\n",
	       what, milli(a.ia, a.n, i_lsb), milli(a.ib, a.n, i_lsb), milli(a.ic, a.n, i_lsb),
	       milli(a.ia_min, 1U, i_lsb), milli(a.ia_max, 1U, i_lsb),
	       milli(a.vbus, a.n, info->vbus_lsb_uv), a.n, a.lat_min * 10U / 144U,
	       a.lat_max * 10U / 144U);
}

int main(void)
{
	if (!device_is_ready(ps) || !gpio_is_ready_dt(&dbg) || !gpio_is_ready_dt(&btn)) {
		printk("power stage, debug pin or button not ready\n");
		return 0;
	}
	(void)gpio_pin_configure_dt(&dbg, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&btn, GPIO_INPUT);

	const struct power_stage_info *info = power_stage_get_info(ps);

	printk("PWM %u Hz (ts %u ns), max duty %u/65536, dead time %u ns (gate driver), "
	       "%u uA and %u uV per count\n",
	       (1000000000U + info->ts_ns / 2U) / info->ts_ns, info->ts_ns, info->max_duty,
	       info->dead_time_ns, info->current_lsb_ua, info->vbus_lsb_uv);

	(void)power_stage_register_cb(ps, on_cycle, NULL);
	if (IS_ENABLED(CONFIG_SAMPLE_DC_CURRENT)) {
		printk("duties 50 / 47 / 53 %% on PA8/PA9/PA10 (DC current into phase b); "
		       "bridge disabled, user button toggles it\n");
	} else {
		printk("duties 25 / 45..55 / 75 %% on PA8/PA9/PA10; PA5 high = 55 %% written; ADC "
		       "trigger on PA11; bridge disabled, user button toggles it\n");
	}

	k_msleep(500);
	report("nominal offsets");

	int ret = power_stage_calibrate_offsets(ps);

	printk("offset calibration: %d\n", ret);

	report("during calibration"); /* Resets the sums. */

	bool on = false;
	int prev = 0;
	atomic_val_t seen = 0;

	for (int t = 1;; t++) {
		k_msleep(20);

		int pressed = gpio_pin_get_dt(&btn);

		atomic_val_t b = atomic_get(&breaks);

		if (b != seen) {
			seen = b;
			on = false;
			printk("hardware break (%ld so far): bridge off\n", (long)b);
		}

		if (pressed == 1 && prev == 0) {
			if (on) {
				power_stage_disable(ps);
				on = false;
				printk("bridge disabled\n");
			} else {
				ret = power_stage_enable(ps);
				on = ret == 0;
				printk("bridge %s (%d)\n", on ? "ENABLED" : "not enabled", ret);
			}
		}
		prev = pressed;

		if (t % 25 == 0) {
			report(on ? "bridge on" : "bridge off");
		}
	}
	return 0;
}
