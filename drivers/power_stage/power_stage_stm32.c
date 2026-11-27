/*
 * SPDX-License-Identifier: MIT
 *
 * Power stage on an STM32 advanced-control timer (TIM1): centre-aligned
 * three-phase PWM for gate drivers with one PWM input and one enable per
 * half-bridge. See dts/bindings/power-stage/pmsm,stm32-power-stage.yaml.
 *
 * Timing: the counter counts 0 -> ARR -> 0 per PWM period. PWM mode 1 keeps
 * the high side on while CNT < CCR, so the low-side on-time is centred on the
 * peak (CNT = ARR), where low-side shunts are sampled. With RCR = 1 written
 * before the counter starts, the update event (shadow registers -> active)
 * happens at the peak only; the callback runs from that interrupt, and a
 * duty written in it is latched at the next peak: duty_delay = 1.
 *
 * Not yet implemented: current and bus-voltage sampling (M5.2, the samples
 * carry zero currents and NaN vbus until then) and the break input (M5.3).
 */

#define DT_DRV_COMPAT pmsm_stm32_power_stage

#include <errno.h>
#include <math.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <stm32_ll_tim.h>
#include <pmsm/power_stage.h>

LOG_MODULE_REGISTER(pmsm_power_stage_stm32, CONFIG_PMSM_POWER_STAGE_LOG_LEVEL);

#define N_PHASES 3

/* Smallest auto-reload value accepted: keeps the duty resolution below 1 %. */
#define ARR_MIN 100U

struct ps_stm32_config {
	TIM_TypeDef *tim;
	const struct stm32_pclken *pclken;
	size_t pclk_len;
	struct reset_dt_spec reset;
	const struct pinctrl_dev_config *pcfg;
	struct gpio_dt_spec en[N_PHASES];
	struct gpio_dt_spec stby;
	void (*irq_config)(void);
	unsigned int irq;
	uint32_t pwm_hz;
	float max_duty;
	float dead_time;
};

struct ps_stm32_data {
	struct power_stage_info info;
	float arr; /* Auto-reload value as float, for duty -> compare. */
	power_stage_cb_t cb;
	void *user;
	bool enabled;
};

/* Compare value for duty \p d; \p d is clamped, so the result is in 0..ARR. */
static inline uint32_t duty_to_ccr(const struct ps_stm32_data *data, float d)
{
	return (uint32_t)(d * data->arr + 0.5f);
}

static void write_duty(const struct device *dev, float da, float db, float dc)
{
	const struct ps_stm32_config *cfg = dev->config;
	const struct ps_stm32_data *data = dev->data;
	float m = cfg->max_duty;

	LL_TIM_OC_SetCompareCH1(cfg->tim, duty_to_ccr(data, power_stage_clamp_duty(da, m)));
	LL_TIM_OC_SetCompareCH2(cfg->tim, duty_to_ccr(data, power_stage_clamp_duty(db, m)));
	LL_TIM_OC_SetCompareCH3(cfg->tim, duty_to_ccr(data, power_stage_clamp_duty(dc, m)));
}

static void set_enables(const struct ps_stm32_config *cfg, int value)
{
	for (int i = 0; i < N_PHASES; i++) {
		(void)gpio_pin_set_dt(&cfg->en[i], value);
	}
}

/* Update event at the counter peak: one call per PWM period. */
static void ps_stm32_up_isr(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (!LL_TIM_IsActiveFlag_UPDATE(cfg->tim)) {
		return;
	}
	LL_TIM_ClearFlag_UPDATE(cfg->tim);

	/* Placeholder until the ADC sampling lands (M5.2). */
	struct power_stage_sample s = {
		.ia = 0.0f,
		.ib = 0.0f,
		.ic = 0.0f,
		.vbus = NAN,
		.flags = 0U,
	};

	if (data->cb != NULL) {
		data->cb(dev, &s, data->user);
	}
}

static int ps_stm32_calibrate_offsets(const struct device *dev)
{
	ARG_UNUSED(dev);
	return -ENOTSUP; /* M5.2 */
}

static int ps_stm32_enable(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	set_enables(cfg, 1);
	data->enabled = true;
	return 0;
}

static void ps_stm32_disable(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	set_enables(cfg, 0);
	data->enabled = false;
	write_duty(dev, 0.5f, 0.5f, 0.5f);
}

static void ps_stm32_set_duty(const struct device *dev, float da, float db, float dc)
{
	write_duty(dev, da, db, dc);
}

static int ps_stm32_register_cb(const struct device *dev, power_stage_cb_t cb, void *user)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (data->enabled) {
		return -EBUSY;
	}

	/* The ISR must never see a new callback with the old user pointer. */
	irq_disable(cfg->irq);
	data->cb = cb;
	data->user = user;
	irq_enable(cfg->irq);
	return 0;
}

static const struct power_stage_info *ps_stm32_get_info(const struct device *dev)
{
	struct ps_stm32_data *data = dev->data;

	return &data->info;
}

static int init_gpios(const struct ps_stm32_config *cfg)
{
	int ret;

	for (int i = 0; i < N_PHASES; i++) {
		if (!gpio_is_ready_dt(&cfg->en[i])) {
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&cfg->en[i], GPIO_OUTPUT_INACTIVE);
		if (ret != 0) {
			return ret;
		}
	}

	if (cfg->stby.port != NULL) {
		if (!gpio_is_ready_dt(&cfg->stby)) {
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&cfg->stby, GPIO_OUTPUT_INACTIVE);
		if (ret != 0) {
			return ret;
		}
	}
	return 0;
}

static int timer_clock(const struct ps_stm32_config *cfg, uint32_t *rate)
{
	const struct device *clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	int ret;

	if (!device_is_ready(clk) || cfg->pclk_len < 2U) {
		return -ENODEV;
	}
	ret = clock_control_on(clk, (clock_control_subsys_t)&cfg->pclken[0]);
	if (ret != 0) {
		return ret;
	}
	ret = clock_control_configure(clk, (clock_control_subsys_t)&cfg->pclken[1], NULL);
	if (ret != 0) {
		return ret;
	}
	return clock_control_get_rate(clk, (clock_control_subsys_t)&cfg->pclken[1], rate);
}

/*
 * Wait for the first update event (interrupt still disabled) and check that it
 * comes at the peak, i.e. with the counter turning down.
 */
static int check_update_at_peak(const struct ps_stm32_config *cfg, uint32_t period_us)
{
	for (uint32_t t = 0; t <= 2U * period_us; t++) {
		if (LL_TIM_IsActiveFlag_UPDATE(cfg->tim)) {
			uint32_t dir = LL_TIM_GetDirection(cfg->tim);

			LL_TIM_ClearFlag_UPDATE(cfg->tim);
			return (dir == LL_TIM_COUNTERDIRECTION_DOWN) ? 0 : -EIO;
		}
		k_busy_wait(1);
	}
	return -ETIMEDOUT;
}

static int ps_stm32_init(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	TIM_TypeDef *tim = cfg->tim;
	uint32_t tim_clk;
	int ret;

	/* Bridge off first: the enables also have pull-downs on the IHM16M1. */
	ret = init_gpios(cfg);
	if (ret != 0) {
		LOG_ERR("%s: GPIO setup failed (%d)", dev->name, ret);
		return ret;
	}

	ret = timer_clock(cfg, &tim_clk);
	if (ret != 0) {
		LOG_ERR("%s: timer clock setup failed (%d)", dev->name, ret);
		return ret;
	}

	/* Counter ticks per half period, split into prescaler and auto-reload. */
	uint32_t half = tim_clk / (2U * cfg->pwm_hz);
	uint32_t psc = (half - 1U) / 65536U;
	uint32_t arr = half / (psc + 1U);

	if (arr < ARR_MIN) {
		LOG_ERR("%s: %u Hz PWM too fast for a %u Hz timer clock", dev->name, cfg->pwm_hz,
			tim_clk);
		return -EINVAL;
	}

	data->arr = (float)arr;
	data->info = (struct power_stage_info){
		.ts = 2.0f * (float)arr * (float)(psc + 1U) / (float)tim_clk,
		.dead_time = cfg->dead_time,
		.max_duty = cfg->max_duty,
		.duty_delay = 1U,
	};

	(void)reset_line_toggle_dt(&cfg->reset);

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret != 0) {
		LOG_ERR("%s: pinctrl setup failed (%d)", dev->name, ret);
		return ret;
	}

	LL_TIM_SetPrescaler(tim, psc);
	LL_TIM_SetAutoReload(tim, arr);
	LL_TIM_EnableARRPreload(tim);
	LL_TIM_SetCounterMode(tim, LL_TIM_COUNTERMODE_CENTER_UP);
	LL_TIM_SetClockDivision(tim, LL_TIM_CLOCKDIVISION_DIV1);
	/* The software update below must not raise the interrupt. */
	LL_TIM_SetUpdateSource(tim, LL_TIM_UPDATESOURCE_COUNTER);
	/*
	 * Repetition counter 0 for the software update below: the first counter
	 * turn (the peak) then raises an update, which reloads the preloaded
	 * RCR = 1, so updates follow on every peak only. Loading RCR = 1 directly
	 * puts them on the valleys instead (seen on the C542). Checked below.
	 */
	LL_TIM_SetRepetitionCounter(tim, 0U);

	static const uint32_t ch[N_PHASES] = {LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2,
					      LL_TIM_CHANNEL_CH3};

	for (int i = 0; i < N_PHASES; i++) {
		LL_TIM_OC_SetMode(tim, ch[i], LL_TIM_OCMODE_PWM1);
		LL_TIM_OC_SetPolarity(tim, ch[i], LL_TIM_OCPOLARITY_HIGH);
		LL_TIM_OC_EnablePreload(tim, ch[i]);
	}
	write_duty(dev, 0.5f, 0.5f, 0.5f);

	/* Load prescaler, auto-reload, compares and repetition counter (0). */
	LL_TIM_GenerateEvent_UPDATE(tim);
	LL_TIM_ClearFlag_UPDATE(tim);
	LL_TIM_SetRepetitionCounter(tim, 1U); /* Preload, active from the first peak. */

	for (int i = 0; i < N_PHASES; i++) {
		LL_TIM_CC_EnableChannel(tim, ch[i]);
	}
	LL_TIM_EnableAllOutputs(tim);
	LL_TIM_EnableCounter(tim);

	ret = check_update_at_peak(cfg, (uint32_t)(data->info.ts * 1e6f) + 1U);
	if (ret != 0) {
		LL_TIM_DisableCounter(tim);
		LOG_ERR("%s: update event not at the counter peak (%d)", dev->name, ret);
		return ret;
	}

	cfg->irq_config();
	LL_TIM_EnableIT_UPDATE(tim);

	LOG_INF("%s: %u Hz PWM, ARR %u, PSC %u", dev->name, cfg->pwm_hz, arr, psc);
	return 0;
}

static DEVICE_API(power_stage, ps_stm32_api) = {
	.calibrate_offsets = ps_stm32_calibrate_offsets,
	.enable = ps_stm32_enable,
	.disable = ps_stm32_disable,
	.set_duty = ps_stm32_set_duty,
	.register_cb = ps_stm32_register_cb,
	.get_info = ps_stm32_get_info,
};

#define TIMER(n) DT_INST_PARENT(n)

#define PS_STM32_DEFINE(n)                                                                         \
	BUILD_ASSERT(DT_NODE_HAS_COMPAT(TIMER(n), st_stm32_timers),                                \
		     "pmsm,stm32-power-stage must be a child of an st,stm32-timers node");         \
	BUILD_ASSERT(DT_INST_PROP(n, pwm_frequency_hz) > 0, "pwm-frequency-hz must be > 0");       \
	BUILD_ASSERT(DT_INST_PROP(n, max_duty_permille) > 500 &&                                   \
			     DT_INST_PROP(n, max_duty_permille) <= 1000,                           \
		     "max-duty-permille must be in 501..1000");                                    \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, enable_gpios) == N_PHASES,                                \
		     "enable-gpios needs one GPIO per phase");                                     \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static const struct stm32_pclken ps_stm32_pclken_##n[] = STM32_DT_CLOCKS(TIMER(n));        \
                                                                                                   \
	static void ps_stm32_irq_config_##n(void)                                                  \
	{                                                                                          \
		IRQ_CONNECT(DT_IRQ_BY_NAME(TIMER(n), up, irq),                                     \
			    DT_IRQ_BY_NAME(TIMER(n), up, priority), ps_stm32_up_isr,               \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_IRQ_BY_NAME(TIMER(n), up, irq));                                     \
	}                                                                                          \
                                                                                                   \
	static const struct ps_stm32_config ps_stm32_config_##n = {                                \
		.tim = (TIM_TypeDef *)DT_REG_ADDR(TIMER(n)),                                       \
		.pclken = ps_stm32_pclken_##n,                                                     \
		.pclk_len = DT_NUM_CLOCKS(TIMER(n)),                                               \
		.reset = RESET_DT_SPEC_GET(TIMER(n)),                                              \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.en =                                                                              \
			{                                                                          \
				GPIO_DT_SPEC_INST_GET_BY_IDX(n, enable_gpios, 0),                  \
				GPIO_DT_SPEC_INST_GET_BY_IDX(n, enable_gpios, 1),                  \
				GPIO_DT_SPEC_INST_GET_BY_IDX(n, enable_gpios, 2),                  \
			},                                                                         \
		.stby = GPIO_DT_SPEC_INST_GET_OR(n, standby_gpios, {0}),                           \
		.irq_config = ps_stm32_irq_config_##n,                                             \
		.irq = DT_IRQ_BY_NAME(TIMER(n), up, irq),                                          \
		.pwm_hz = DT_INST_PROP(n, pwm_frequency_hz),                                       \
		.max_duty = DT_INST_PROP(n, max_duty_permille) * 1e-3f,                            \
		.dead_time = DT_INST_PROP(n, dead_time_ns) * 1e-9f,                                \
	};                                                                                         \
	static struct ps_stm32_data ps_stm32_data_##n;                                             \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, ps_stm32_init, NULL, &ps_stm32_data_##n, &ps_stm32_config_##n,    \
			      POST_KERNEL, CONFIG_PMSM_POWER_STAGE_INIT_PRIORITY, &ps_stm32_api);

DT_INST_FOREACH_STATUS_OKAY(PS_STM32_DEFINE)
