/*
 * SPDX-License-Identifier: MIT
 *
 * Power stage on an STM32 advanced-control timer (TIM1) and ADC, for gate
 * drivers with one PWM input and one enable per half-bridge and three
 * low-side shunts. See dts/bindings/power-stage/pmsm,stm32-power-stage.yaml.
 *
 * PWM: the counter counts 0 -> ARR -> 0 per PWM period. PWM mode 1 keeps the
 * high side on while CNT < CCR, so the low-side on-time is centred on the
 * peak (CNT = ARR). Loading RCR = 0 with the software update and preloading
 * RCR = 1 puts every update event (shadow registers -> active) on a peak: a
 * duty written in the callback is applied one period later (duty_delay 1).
 *
 * Sampling: channel 4 (PWM mode 2, CCR4 = ARR - lead) raises OC4REF while
 * counting up, shortly before the peak; TRGO2 = OC4REF starts the injected
 * sequence ia, ib, ic, vbus. The end-of-sequence interrupt converts the
 * results and runs the callback. Of the three currents, the one of the phase
 * with the shortest low-side window (highest duty around this peak) is
 * replaced by minus the sum of the other two.
 *
 * Interrupt: with CONFIG_PMSM_POWER_STAGE_STM32_ZLI the ADC interrupt is a
 * direct zero-latency interrupt, which irq_lock() does not mask. Everything
 * shared with it is guarded by masking its NVIC line (cb_mask()) instead.
 *
 * Deferred callback (split cycle, optional interrupts): a vector the
 * application does not use, pended in software by
 * power_stage_pend_deferred() (NVIC_SetPendingIRQ), at a priority below the
 * ADC interrupt, so it runs as soon as that returns and is preempted by it.
 *
 * Break (optional, break-input): the timer's BKIN clears MOE in hardware, so
 * the channel outputs drop to their idle level (low) without software. The
 * ADC interrupt polls the break flag once per period: on a new break it
 * drops the half-bridge enables and reports POWER_STAGE_FLAG_BREAK once. The
 * flag cannot be cleared while the input is active, so power_stage_enable()
 * refuses until the input is inactive and the break has been reported.
 */

#define DT_DRV_COMPAT pmsm_stm32_power_stage

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <stm32_ll_adc.h>
#include <stm32_ll_tim.h>
#if defined(CONFIG_SOC_SERIES_STM32C5X)
#include <stm32_ll_sbs.h>
#endif
#include <pmsm/power_stage.h>
#include <pmsm/power_stage_scale.h>
#include <pmsm/power_stage_stm32.h>
#include <cmsis_core.h>

/* The per-PWM-cycle functions run from SRAM with CONFIG_PMSM_RAM_TEXT. */
#if defined(CONFIG_PMSM_RAM_TEXT)
#define HOT __ramfunc
#else
#define HOT
#endif

LOG_MODULE_REGISTER(pmsm_power_stage_stm32, CONFIG_PMSM_POWER_STAGE_LOG_LEVEL);

#define N_PHASES  3
#define N_RANKS   4 /* ia, ib, ic, vbus */
/* Auxiliary inputs on the regular group (aux-adc-channels). */
#define N_AUX_MAX 4

/* Smallest auto-reload value accepted: keeps the duty resolution below 1 %. */
#define ARR_MIN 100U

/* Highest ADC clock, Hz (STM32C542 datasheet, fADC). */
#define ADC_CLK_MAX 36000000U

#define ADC_COUNTS PMSM_ADC12_COUNTS

/* Samples averaged by power_stage_calibrate_offsets(). */
#define CAL_SAMPLES 256

/* Largest deviation from the nominal offset calibration accepts, uA. */
#define OFFSET_MAX_UA 1000000U

/* brk_pol value for "no break input". */
#define BRK_NONE UINT32_MAX

static const uint32_t adc_channel_ll[] = {
	LL_ADC_CHANNEL_0,  LL_ADC_CHANNEL_1,  LL_ADC_CHANNEL_2,  LL_ADC_CHANNEL_3,
	LL_ADC_CHANNEL_4,  LL_ADC_CHANNEL_5,  LL_ADC_CHANNEL_6,  LL_ADC_CHANNEL_7,
	LL_ADC_CHANNEL_8,  LL_ADC_CHANNEL_9,  LL_ADC_CHANNEL_10, LL_ADC_CHANNEL_11,
	LL_ADC_CHANNEL_12, LL_ADC_CHANNEL_13,
};

/* Indexed like the adc-sampling-cycles enum in the binding. */
static const uint32_t adc_smp_ll[] = {
	LL_ADC_SAMPLINGTIME_3CYCLES,   LL_ADC_SAMPLINGTIME_5CYCLES,   LL_ADC_SAMPLINGTIME_8CYCLES,
	LL_ADC_SAMPLINGTIME_13CYCLES,  LL_ADC_SAMPLINGTIME_25CYCLES,  LL_ADC_SAMPLINGTIME_48CYCLES,
	LL_ADC_SAMPLINGTIME_139CYCLES, LL_ADC_SAMPLINGTIME_289CYCLES,
};

static const uint32_t adc_rank_ll[N_RANKS] = {LL_ADC_INJ_RANK_1, LL_ADC_INJ_RANK_2,
					      LL_ADC_INJ_RANK_3, LL_ADC_INJ_RANK_4};

struct ps_stm32_config {
	TIM_TypeDef *tim;
	const struct stm32_pclken *pclken;
	size_t pclk_len;
	struct reset_dt_spec reset;
	const struct pinctrl_dev_config *pcfg;
	struct gpio_dt_spec en[N_PHASES];
	struct gpio_dt_spec stby;
	uint32_t pwm_hz;
	uint8_t control_div;
	uint16_t max_duty; /* Q16 */
	uint32_t dead_time_ns;

	ADC_TypeDef *adc;
	const struct stm32_pclken *adc_pclken; /* Gate, kernel source. */
	struct stm32_pclken adc_presc;         /* ADCDACPRE selection. */
	uint32_t adc_div;
	void (*adc_irq_config)(void);
	unsigned int adc_irq;
	void (*def_irq_config)(void); /* NULL: no deferred vector. */
	unsigned int def_irq;
	uint8_t adc_ch[N_RANKS];
	uint8_t adc_smp;       /* Index into adc_smp_ll. */
	uint32_t adc_remap;    /* LL_SBS_REMAP_ADC_* bits (STM32C53x/C542). */
	const uint8_t *aux_ch; /* aux-adc-channels, NULL if none. */
	uint8_t n_aux;
	uint8_t aux_smp; /* Index into adc_smp_ll. */
	uint32_t lead_ns;
	uint32_t brk_pol; /* LL_TIM_BREAK_POLARITY_*, or BRK_NONE. */
	/* Value of a current count, uA (count above offset = current out of the motor). */
	uint32_t i_lsb_ua;
	uint32_t vbus_lsb_uv; /* Value of a bus-voltage count, uV. */
	int32_t off_nominal;  /* Nominal current offset, counts. */
	int32_t off_lim;      /* OFFSET_MAX_UA in counts. */
};

struct ps_stm32_data {
	struct power_stage_info info;
	uint32_t arr; /* Auto-reload value, for duty -> compare. */
	power_stage_cb_t cb;
	void *user;
	power_stage_deferred_cb_t def_cb;
	void *def_user;
	/*
	 * Window callback (split cycle): raw samples of the window so far and
	 * the set written in its first period; the pair being written (Q16 and
	 * compare values) and the one taken at the next window's end.
	 */
	power_stage_win_cb_t win_cb;
	void *win_user;
	uint8_t wk;   /* Samples stored in this window. */
	uint8_t wset; /* Set written next: 0 A, 1 B. */
	bool pend_new;
	uint16_t wraw[POWER_STAGE_CONTROL_DIV_MAX][N_RANKS];
	uint8_t wset0; /* Set written in the window's first period. */
	uint16_t pair[2][N_PHASES];
	uint16_t pair_ccr[2][N_PHASES];
	uint16_t pend[2][N_PHASES];
	uint16_t pend_ccr[2][N_PHASES];
	bool enabled;
	bool brk_seen;         /* Break flag set at the previous poll (already reported). */
	int32_t off[N_PHASES]; /* Current offsets, counts. */
	/* Duties written last (latched at the next peak) and the two before, Q16. */
	uint16_t d_next[N_PHASES];
	uint16_t d_cur[N_PHASES];
	uint16_t d_old[N_PHASES];
	atomic_t cal_left;
	uint32_t cal_sum[N_PHASES];
	struct k_mutex aux_lock; /* One regular conversion at a time. */
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	uint32_t tick_hz;      /* Timer ticks per second. */
	uint32_t cpu_hz;       /* CPU cycles per second. */
	uint32_t cyc_per_tick; /* CPU cycles per timer tick, Q16. */
	struct {
		uint32_t n;
		uint32_t entry_min, entry_max; /* Timer ticks after the peak. */
		uint64_t run_sum;              /* CPU cycles. */
		uint32_t run_max;
		uint32_t end_max; /* CPU cycles after the peak. */
		uint32_t late;    /* Ended after the next peak. */
		uint32_t late2;   /* ... and the one before did too. */
		uint32_t lost;    /* Ended after the second peak. */
		bool prev_late;
		/*
		 * Deferred callback: runs, CPU cycles, end after its pend, and
		 * pends while still pending or running.
		 */
		uint32_t def_n;
		uint64_t def_sum;
		uint32_t def_max;
		uint32_t def_pend; /* CYCCNT at the last pend. */
		uint32_t def_end_max;
		uint32_t def_over;
	} tm;
#endif
};

/* Compare value for Q16 duty \p d, rounded; in 0..ARR (ARR < 2^16). */
static inline uint32_t duty_to_ccr(const struct ps_stm32_data *data, uint16_t d)
{
	return ((uint32_t)d * data->arr + 32768U) >> 16;
}

/*
 * Keep the ADC interrupt out; returns whether it was unmasked. NVIC writes
 * only (the CMSIS functions end with DSB/ISB): safe from any context.
 */
HOT static bool cb_mask(const struct ps_stm32_config *cfg)
{
	bool was = irq_is_enabled(cfg->adc_irq) != 0;

	irq_disable(cfg->adc_irq);
	return was;
}

HOT static void cb_unmask(const struct ps_stm32_config *cfg, bool was)
{
	if (was) {
		irq_enable(cfg->adc_irq);
	}
}

bool power_stage_stm32_cb_mask(const struct device *dev)
{
	return cb_mask(dev->config);
}

void power_stage_stm32_cb_unmask(const struct device *dev, bool was)
{
	cb_unmask(dev->config, was);
}

HOT static void write_duty(const struct device *dev, uint16_t da, uint16_t db, uint16_t dc)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	uint16_t m = cfg->max_duty;
	uint16_t d[N_PHASES] = {
		power_stage_clamp_duty(da, m),
		power_stage_clamp_duty(db, m),
		power_stage_clamp_duty(dc, m),
	};

	LL_TIM_OC_SetCompareCH1(cfg->tim, duty_to_ccr(data, d[0]));
	LL_TIM_OC_SetCompareCH2(cfg->tim, duty_to_ccr(data, d[1]));
	LL_TIM_OC_SetCompareCH3(cfg->tim, duty_to_ccr(data, d[2]));
	for (int k = 0; k < N_PHASES; k++) {
		data->d_next[k] = d[k];
	}
}

static void set_enables(const struct ps_stm32_config *cfg, int value)
{
	for (int i = 0; i < N_PHASES; i++) {
		(void)gpio_pin_set_dt(&cfg->en[i], value);
	}
}

/*
 * Poll the break flag; true once per break event. The flag stays set while
 * the input is active (clearing it has no effect then).
 */
static bool poll_break(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (cfg->brk_pol == BRK_NONE) {
		return false;
	}
	if (!LL_TIM_IsActiveFlag_BRK(cfg->tim)) {
		data->brk_seen = false;
		return false;
	}

	bool fresh = !data->brk_seen;

	data->brk_seen = true;
	if (fresh) {
		/* The timer has already forced the outputs low; open the bridge too. */
		set_enables(cfg, 0);
		data->enabled = false;
	}
	LL_TIM_ClearFlag_BRK(cfg->tim);
	return fresh;
}

/* Phase with the shortest low-side window: highest of duty \p cur and \p old. */
static inline int drop_of(const uint16_t *cur, const uint16_t *old)
{
	int worst = 0;
	int32_t dmax = -1;

	for (int k = 0; k < N_PHASES; k++) {
		int32_t d = MAX(cur[k], old[k]);

		if (d > dmax) {
			dmax = d;
			worst = k;
		}
	}
	return worst;
}

/*
 * Phase whose low-side window around this peak is the shortest: highest duty
 * before (d_old) or after (d_cur) the peak.
 */
static int shortest_window(const struct ps_stm32_data *data)
{
	return drop_of(data->d_cur, data->d_old);
}

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
/* Timer ticks since the counter peak (the counter runs down after it). */
static inline uint32_t ticks_after_peak(TIM_TypeDef *tim)
{
	uint32_t cnt = LL_TIM_GetCounter(tim);
	uint32_t arr = LL_TIM_GetAutoReload(tim);

	return LL_TIM_GetDirection(tim) == LL_TIM_COUNTERDIRECTION_DOWN ? arr - cnt : arr + cnt;
}

/*
 * Start the DWT cycle counter. A debugger may switch it off again when it
 * detaches (seen with pyOCD after flashing: run times read 0), so
 * power_stage_stm32_timing() calls this again.
 */
static void cyccnt_on(void)
{
	if ((DCB->DEMCR & DCB_DEMCR_TRCENA_Msk) == 0U ||
	    (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
		DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	}
}

static void timing_record(const struct ps_stm32_config *cfg, struct ps_stm32_data *data,
			  uint32_t entry, uint32_t c0)
{
	uint32_t run = DWT->CYCCNT - c0;

	/* Cleared at entry: set again means the next peak (duty latch) passed. */
	bool late = LL_TIM_IsActiveFlag_UPDATE(cfg->tim);
	uint32_t end = (uint32_t)(((uint64_t)entry * data->cyc_per_tick) >> 16) + run;
	/* One period: 2 ARR ticks (centre-aligned). */
	uint32_t period = (uint32_t)(((uint64_t)2U * data->arr * data->cyc_per_tick) >> 16);

	if (late) {
		data->tm.late++;
		/*
		 * Split cycle: the controller may run past the next peak, the next
		 * interrupt then starts late. That one ending late too means its
		 * duty missed its peak.
		 */
		if (data->tm.prev_late) {
			data->tm.late2++;
		}
	}
	data->tm.prev_late = late;
	/* After the second peak: the next sequence overwrote the samples. */
	if (end > 2U * period) {
		data->tm.lost++;
	}

	if (data->tm.n == 0U || entry < data->tm.entry_min) {
		data->tm.entry_min = entry;
	}
	if (data->tm.n == 0U || entry > data->tm.entry_max) {
		data->tm.entry_max = entry;
	}
	if (data->tm.n == 0U || run > data->tm.run_max) {
		data->tm.run_max = run;
	}
	if (data->tm.n == 0U || end > data->tm.end_max) {
		data->tm.end_max = end;
	}
	data->tm.run_sum += run;
	data->tm.n++;
}
#endif

/* Both sets of the pair (and the pending one) at 50 %. */
static void pair_half(struct ps_stm32_data *data)
{
	uint16_t c = (uint16_t)duty_to_ccr(data, POWER_STAGE_DUTY_HALF);

	for (int s = 0; s < 2; s++) {
		for (int k = 0; k < N_PHASES; k++) {
			data->pair[s][k] = POWER_STAGE_DUTY_HALF;
			data->pair_ccr[s][k] = c;
			data->pend[s][k] = POWER_STAGE_DUTY_HALF;
			data->pend_ccr[s][k] = c;
		}
	}
	data->pend_new = false;
}

/* Sample \p raw: offsets removed, the phase \p drop as minus the other two. */
HOT static void to_sample(const struct ps_stm32_data *data, const uint16_t *raw, int drop,
			  struct power_stage_sample *s)
{
	int32_t i[N_PHASES];

	for (int k = 0; k < N_PHASES; k++) {
		i[k] = data->off[k] - (int32_t)raw[k];
	}
	i[drop] = -(i[(drop + 1) % N_PHASES] + i[(drop + 2) % N_PHASES]);
	s->ia = (int16_t)i[0];
	s->ib = (int16_t)i[1];
	s->ic = (int16_t)i[2];
	s->vbus = raw[3];
	s->flags = 0U;
}

/*
 * Window callback mode, every period: as if the controller ran at
 * f_PWM / N. In periods 1..N-1 only the raw sample is stored and the next
 * set of the pair written: no conversion, no checks (the hardware break
 * stays the instant backup). At the window's end the phase each sample
 * drops follows from the sets written, the pending pair is taken over,
 * and after the write the samples are converted and the callback runs.
 */
HOT static void win_period(const struct device *dev, const uint16_t *raw)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	unsigned int n = data->info.control_div;
	unsigned int k = data->wk;
	unsigned int set = data->wset;
	uint16_t *w = data->wraw[k];

	w[0] = raw[0];
	w[1] = raw[1];
	w[2] = raw[2];
	w[3] = raw[3];
	if (k == 0U) {
		data->wset0 = (uint8_t)set;
	}
	if (k + 1U < n) {
		/* The duty written now is latched at the next peak. */
		LL_TIM_OC_SetCompareCH1(cfg->tim, data->pair_ccr[set][0]);
		LL_TIM_OC_SetCompareCH2(cfg->tim, data->pair_ccr[set][1]);
		LL_TIM_OC_SetCompareCH3(cfg->tim, data->pair_ccr[set][2]);
		data->wset = (uint8_t)(set ^ 1U);
		data->wk = (uint8_t)(k + 1U);
		return;
	}

	/*
	 * Sample j was taken between the writes of periods j - 2 and j - 1:
	 * the two before the window are d_old and d_cur, the window's own ones
	 * came from the pair (not yet replaced).
	 */
	unsigned int set0 = data->wset0;
	uint8_t drop[POWER_STAGE_CONTROL_DIV_MAX];
	const uint16_t *c1 = data->d_cur;
	const uint16_t *c2 = data->d_old;

	for (unsigned int j = 0U; j < n; j++) {
		drop[j] = (uint8_t)drop_of(c1, c2);
		c2 = c1;
		c1 = data->pair[set0 ^ (j & 1U)];
	}
	for (int j = 0; j < N_PHASES; j++) {
		data->d_old[j] = c2[j];
	}

	if (data->pend_new) {
		for (int s = 0; s < 2; s++) {
			for (int j = 0; j < N_PHASES; j++) {
				data->pair[s][j] = data->pend[s][j];
				data->pair_ccr[s][j] = data->pend_ccr[s][j];
			}
		}
		data->pend_new = false;
	}
	LL_TIM_OC_SetCompareCH1(cfg->tim, data->pair_ccr[set][0]);
	LL_TIM_OC_SetCompareCH2(cfg->tim, data->pair_ccr[set][1]);
	LL_TIM_OC_SetCompareCH3(cfg->tim, data->pair_ccr[set][2]);
	for (int j = 0; j < N_PHASES; j++) {
		data->d_cur[j] = data->pair[set][j];
		data->d_next[j] = data->pair[set][j];
	}
	data->wset = (uint8_t)(set ^ 1U);
	data->wk = 0U;

	struct power_stage_sample s[POWER_STAGE_CONTROL_DIV_MAX];

	for (unsigned int j = 0U; j < n; j++) {
		to_sample(data, data->wraw[j], drop[j], &s[j]);
		s[j].flags = ((set0 ^ (j & 1U)) != 0U) ? POWER_STAGE_FLAG_SET_B : 0U;
	}
	if (atomic_get(&data->cal_left) > 0) {
		for (unsigned int j = 0U; j < n; j++) {
			for (int p = 0; p < N_PHASES; p++) {
				data->cal_sum[p] += data->wraw[j][p];
			}
			(void)atomic_dec(&data->cal_left);
		}
	}
	if (poll_break(dev)) {
		s[n - 1U].flags |= POWER_STAGE_FLAG_BREAK;
	}
	data->win_cb(dev, s, n, data->win_user);
}

/* End of the injected sequence, once per PWM period, shortly after the peak. */
HOT static void ps_stm32_adc_isr(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	ADC_TypeDef *adc = cfg->adc;
	uint16_t raw[N_RANKS];
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	uint32_t c0 = DWT->CYCCNT;
	uint32_t entry = ticks_after_peak(cfg->tim);

	/* Set at the peak that started this period (updates only at peaks). */
	LL_TIM_ClearFlag_UPDATE(cfg->tim);
#endif

	if (!LL_ADC_IsActiveFlag_JEOS(adc)) {
		return;
	}
	LL_ADC_ClearFlag_JEOS(adc);

	for (int r = 0; r < N_RANKS; r++) {
		raw[r] = LL_ADC_INJ_ReadConversionData12(adc, adc_rank_ll[r]);
	}

	if (data->win_cb != NULL) {
		win_period(dev, raw);
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
		timing_record(cfg, data, entry, c0);
#endif
		return;
	}

	if (atomic_get(&data->cal_left) > 0) {
		for (int k = 0; k < N_PHASES; k++) {
			data->cal_sum[k] += raw[k];
		}
		(void)atomic_dec(&data->cal_left);
	}

	/* |offset - raw| < 4096 counts: the sums below fit int16_t. */
	int32_t i[N_PHASES];

	for (int k = 0; k < N_PHASES; k++) {
		i[k] = data->off[k] - (int32_t)raw[k];
	}

	int drop = shortest_window(data);

	i[drop] = -(i[(drop + 1) % N_PHASES] + i[(drop + 2) % N_PHASES]);

	struct power_stage_sample s = {
		.ia = (int16_t)i[0],
		.ib = (int16_t)i[1],
		.ic = (int16_t)i[2],
		.vbus = raw[3],
		.flags = poll_break(dev) ? POWER_STAGE_FLAG_BREAK : 0U,
	};

	if (data->cb != NULL) {
		data->cb(dev, &s, data->user);
	}

	/* The duty written now is latched at the next peak. */
	for (int k = 0; k < N_PHASES; k++) {
		data->d_old[k] = data->d_cur[k];
		data->d_cur[k] = data->d_next[k];
	}

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	timing_record(cfg, data, entry, c0);
#endif
}

/* Deferred callback, pended by ps_stm32_pend_deferred(). */
HOT static __maybe_unused void ps_stm32_def_isr(const struct device *dev)
{
	struct ps_stm32_data *data = dev->data;
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	uint32_t c0 = DWT->CYCCNT;
	uint32_t lat = c0 - data->tm.def_pend;
#endif

	if (data->def_cb != NULL) {
		data->def_cb(dev, data->def_user);
	}
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	/*
	 * Includes the time the ADC interrupt preempted it: this is how long
	 * the slow path took in wall-clock terms, which is what must fit.
	 */
	uint32_t run = DWT->CYCCNT - c0;
	uint32_t end = lat + run;

	if (data->tm.def_n == 0U || run > data->tm.def_max) {
		data->tm.def_max = run;
	}
	if (data->tm.def_n == 0U || end > data->tm.def_end_max) {
		data->tm.def_end_max = end;
	}
	data->tm.def_sum += run;
	data->tm.def_n++;
#endif
}

HOT static void ps_stm32_pend_deferred(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;

	if (cfg->def_irq_config == NULL) {
		return;
	}
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	struct ps_stm32_data *data = dev->data;
	IRQn_Type irq = (IRQn_Type)cfg->def_irq;

	if (NVIC_GetPendingIRQ(irq) != 0U || NVIC_GetActive(irq) != 0U) {
		data->tm.def_over++;
	}
	data->tm.def_pend = DWT->CYCCNT;
#endif
	NVIC_SetPendingIRQ((IRQn_Type)cfg->def_irq);
}

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
/* \p count periods of a \p hz clock in ns, rounded. */
static uint32_t to_ns(uint64_t count, uint32_t hz)
{
	return (uint32_t)((count * 1000000000ULL + hz / 2U) / hz);
}
#endif

int power_stage_stm32_timing(const struct device *dev, struct power_stage_stm32_timing *t,
			     bool reset)
{
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	bool was_off = (DCB->DEMCR & DCB_DEMCR_TRCENA_Msk) == 0U ||
		       (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U;

	cyccnt_on();

	bool was = cb_mask(cfg);
	/* The deferred interrupt writes its counters too (above thread level). */
	bool def_was = cfg->def_irq_config != NULL && irq_is_enabled(cfg->def_irq) != 0;

	if (def_was) {
		irq_disable(cfg->def_irq);
	}

	__typeof__(data->tm) tm = data->tm;

	if (reset) {
		data->tm.n = 0U;
		data->tm.run_sum = 0U;
		data->tm.late = 0U;
		data->tm.late2 = 0U;
		data->tm.lost = 0U;
		data->tm.def_n = 0U;
		data->tm.def_sum = 0U;
		data->tm.def_max = 0U;
		data->tm.def_over = 0U;
	}
	if (def_was) {
		irq_enable(cfg->def_irq);
	}
	cb_unmask(cfg, was);

	if (tm.n == 0U) {
		return -ENODATA;
	}
	if (was_off) {
		/* Run times of this window are 0: measure again. */
		LOG_WRN("%s: cycle counter was off, run times invalid", dev->name);
	}
	*t = (struct power_stage_stm32_timing){
		.n = tm.n,
		.entry_min_ns = to_ns(tm.entry_min, data->tick_hz),
		.entry_max_ns = to_ns(tm.entry_max, data->tick_hz),
		.run_mean_ns = to_ns((tm.run_sum + tm.n / 2U) / tm.n, data->cpu_hz),
		.run_max_ns = to_ns(tm.run_max, data->cpu_hz),
		.end_max_ns = to_ns(tm.end_max, data->cpu_hz),
		.late = tm.late,
		.late2 = tm.late2,
		.lost = tm.lost,
		.def_n = tm.def_n,
		.def_mean_ns = (tm.def_n > 0U) ? to_ns((tm.def_sum + tm.def_n / 2U) / tm.def_n,
						       data->cpu_hz)
					       : 0U,
		.def_max_ns = to_ns(tm.def_max, data->cpu_hz),
		.def_end_max_ns = to_ns(tm.def_end_max, data->cpu_hz),
		.def_over = tm.def_over,
	};
	return 0;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(t);
	ARG_UNUSED(reset);
	return -ENOTSUP;
#endif
}

/* Wait until \p cond holds, up to \p us microseconds. */
#define POLL_US(cond, us)                                                                          \
	({                                                                                         \
		uint32_t t_ = 0U;                                                                  \
		while (!(cond) && t_ < (us)) {                                                     \
			k_busy_wait(1);                                                            \
			t_++;                                                                      \
		}                                                                                  \
		(cond);                                                                            \
	})

int power_stage_stm32_read_aux(const struct device *dev, unsigned int idx, uint16_t *raw)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	ADC_TypeDef *adc = cfg->adc;
	int ret = 0;

	if (idx >= cfg->n_aux) {
		return -EINVAL;
	}
	(void)k_mutex_lock(&data->aux_lock, K_FOREVER);
	/*
	 * One software-started regular conversion. The injected sequence has
	 * priority: a trigger during this conversion interrupts it, and the
	 * regular conversion restarts after the injected ranks (RM0522), so
	 * the current sampling keeps its timing.
	 */
	LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_1, adc_channel_ll[cfg->aux_ch[idx]]);
	LL_ADC_ClearFlag_EOC(adc);
	LL_ADC_ClearFlag_OVR(adc);
	LL_ADC_REG_StartConversion(adc);
	/* At most a few us, plus one injected sequence. */
	if (!POLL_US(LL_ADC_IsActiveFlag_EOC(adc) != 0U, 100U)) {
		ret = -EIO;
	} else {
		*raw = (uint16_t)LL_ADC_REG_ReadConversionData12(adc);
	}
	k_mutex_unlock(&data->aux_lock);
	return ret;
}

static int ps_stm32_calibrate_offsets(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (data->enabled) {
		return -EBUSY;
	}

	for (int k = 0; k < N_PHASES; k++) {
		data->cal_sum[k] = 0U;
	}
	atomic_set(&data->cal_left, CAL_SAMPLES);

	/* CAL_SAMPLES PWM periods, with a generous margin. */
	int64_t deadline =
		k_uptime_get() + 10 + (int64_t)(4U * CAL_SAMPLES * data->info.ts_ns / 1000000U);

	while (atomic_get(&data->cal_left) > 0) {
		if (k_uptime_get() > deadline) {
			atomic_set(&data->cal_left, 0);
			LOG_ERR("%s: no ADC samples", dev->name);
			return -EIO;
		}
		k_msleep(1);
	}

	int32_t off[N_PHASES];

	for (int k = 0; k < N_PHASES; k++) {
		/* Mean, rounded to nearest. */
		off[k] = (int32_t)((data->cal_sum[k] + CAL_SAMPLES / 2U) / CAL_SAMPLES);
		if (off[k] < cfg->off_nominal - cfg->off_lim ||
		    off[k] > cfg->off_nominal + cfg->off_lim) {
			LOG_ERR("%s: phase %c offset %d counts, nominal %d", dev->name, 'a' + k,
				(int)off[k], (int)cfg->off_nominal);
			return -ERANGE;
		}
	}

	bool was = cb_mask(cfg);

	for (int k = 0; k < N_PHASES; k++) {
		data->off[k] = off[k];
	}
	cb_unmask(cfg, was);

	LOG_INF("%s: offsets %d %d %d counts (nominal %d)", dev->name, (int)off[0], (int)off[1],
		(int)off[2], (int)cfg->off_nominal);
	return 0;
}

/* MOE reads back set within MOE_POLLS reads (a few timer clocks are enough). */
#define MOE_POLLS 64

static bool moe_set(TIM_TypeDef *tim)
{
	for (int k = 0; k < MOE_POLLS; k++) {
		if (LL_TIM_IsEnabledAllOutputs(tim)) {
			return true;
		}
	}
	return false;
}

static int ps_stm32_enable(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	int ret = 0;
	/* Against the ADC interrupt, which polls the break flag. */
	bool was = cb_mask(cfg);

	if (cfg->brk_pol != BRK_NONE) {
		/* Break active, or not reported yet: stay off. */
		if (LL_TIM_IsActiveFlag_BRK(cfg->tim) || data->brk_seen) {
			ret = -EIO;
			goto out;
		}
		/*
		 * MOE cannot be set while the break input is active. The write
		 * takes a few timer clocks: an immediate read-back still shows 0
		 * (seen on the C542 after a break), so poll a bounded number of times.
		 */
		LL_TIM_EnableAllOutputs(cfg->tim);
		if (!moe_set(cfg->tim)) {
			ret = -EIO;
			goto out;
		}
	}
	set_enables(cfg, 1);
	data->enabled = true;
out:
	cb_unmask(cfg, was);
	return ret;
}

/*
 * Called every PWM cycle while the motor is off (resets the duty after a
 * break): the GPIO writes only when enabled.
 */
static void ps_stm32_disable(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (data->enabled) {
		set_enables(cfg, 0);
	}
	data->enabled = false;
	write_duty(dev, POWER_STAGE_DUTY_HALF, POWER_STAGE_DUTY_HALF, POWER_STAGE_DUTY_HALF);
	pair_half(data);
}

HOT static void ps_stm32_set_duty(const struct device *dev, uint16_t da, uint16_t db, uint16_t dc)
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
	bool was = cb_mask(cfg);

	data->cb = cb;
	data->user = user;
	cb_unmask(cfg, was);
	return 0;
}

static int ps_stm32_register_win_cb(const struct device *dev, power_stage_win_cb_t cb, void *user)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (data->info.control_div <= 1U) {
		return -ENOTSUP;
	}
	if (data->enabled) {
		return -EBUSY;
	}

	bool was = cb_mask(cfg);

	data->win_cb = cb;
	data->win_user = user;
	data->wk = 0U;
	data->wset = 0U;
	pair_half(data);
	cb_unmask(cfg, was);
	return 0;
}

/* From the window callback (the ADC interrupt). */
HOT static void ps_stm32_set_pair(const struct device *dev, const struct power_stage_pair *p)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	for (int s = 0; s < 2; s++) {
		for (int k = 0; k < N_PHASES; k++) {
			uint16_t d = power_stage_clamp_duty(p->d[s][k], cfg->max_duty);

			data->pend[s][k] = d;
			data->pend_ccr[s][k] = (uint16_t)duty_to_ccr(data, d);
		}
	}
	data->pend_new = true;
}

static int ps_stm32_register_deferred(const struct device *dev, power_stage_deferred_cb_t cb,
				      void *user)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;

	if (cfg->def_irq_config == NULL) {
		return -ENOTSUP;
	}
	if (data->enabled) {
		return -EBUSY;
	}

	/* Not pended meanwhile: the ADC interrupt pends it, so mask that too. */
	bool was = cb_mask(cfg);

	irq_disable(cfg->def_irq);
	data->def_cb = cb;
	data->def_user = user;
	irq_enable(cfg->def_irq);
	cb_unmask(cfg, was);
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
 * Wait for the first update event (interrupt disabled) and check that it comes
 * at the peak, i.e. with the counter turning down.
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

static int init_timer(const struct device *dev, uint32_t tim_clk)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	TIM_TypeDef *tim = cfg->tim;

	/* Counter ticks per half period, split into prescaler and auto-reload. */
	uint32_t half = tim_clk / (2U * cfg->pwm_hz);
	uint32_t psc = (half - 1U) / 65536U;
	uint32_t arr = half / (psc + 1U);
	uint32_t tick_hz = tim_clk / (psc + 1U);
	uint32_t lead = (uint32_t)(((uint64_t)cfg->lead_ns * tick_hz + 500000000U) / 1000000000U);

	if (arr < ARR_MIN) {
		LOG_ERR("%s: %u Hz PWM too fast for a %u Hz timer clock", dev->name, cfg->pwm_hz,
			tim_clk);
		return -EINVAL;
	}
	if (lead < 1U || lead >= arr) {
		LOG_ERR("%s: adc-trigger-lead-ns out of range", dev->name);
		return -EINVAL;
	}

	data->arr = arr;
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
	data->tick_hz = tim_clk / (psc + 1U);
	data->cpu_hz = sys_clock_hw_cycles_per_sec();
	data->cyc_per_tick =
		(uint32_t)(((uint64_t)sys_clock_hw_cycles_per_sec() * (psc + 1U) << 16) / tim_clk);
	cyccnt_on();
#endif
	data->info = (struct power_stage_info){
		.ts_ns = (uint32_t)((2000000000ULL * arr * (psc + 1U) + tim_clk / 2U) / tim_clk),
		.dead_time_ns = cfg->dead_time_ns,
		.current_lsb_ua = cfg->i_lsb_ua,
		.vbus_lsb_uv = cfg->vbus_lsb_uv,
		.max_duty = cfg->max_duty,
		.duty_delay = 1U,
		.control_div = cfg->control_div,
	};

	(void)reset_line_toggle_dt(&cfg->reset);

	LL_TIM_SetPrescaler(tim, psc);
	LL_TIM_SetAutoReload(tim, arr);
	LL_TIM_EnableARRPreload(tim);
	LL_TIM_SetCounterMode(tim, LL_TIM_COUNTERMODE_CENTER_UP);
	LL_TIM_SetClockDivision(tim, LL_TIM_CLOCKDIVISION_DIV1);
	/* The software update below must not raise the update flag. */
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
	write_duty(dev, POWER_STAGE_DUTY_HALF, POWER_STAGE_DUTY_HALF, POWER_STAGE_DUTY_HALF);

	/* ADC trigger: OC4REF high from lead ticks before the peak to as many after. */
	LL_TIM_OC_SetMode(tim, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_PWM2);
	LL_TIM_OC_SetPolarity(tim, LL_TIM_CHANNEL_CH4, LL_TIM_OCPOLARITY_HIGH);
	LL_TIM_OC_EnablePreload(tim, LL_TIM_CHANNEL_CH4);
	LL_TIM_OC_SetCompareCH4(tim, arr - lead);
	LL_TIM_SetTriggerOutput2(tim, LL_TIM_TRGO2_OC4);

	if (cfg->brk_pol != BRK_NONE) {
		/*
		 * BKIN pin, filtered over 8 timer clocks. Off-state: outputs forced
		 * to their idle level (low) instead of floating while MOE is 0.
		 */
		LL_TIM_EnableBreakInputSource(tim, LL_TIM_BREAK_INPUT_1, TIM_AF1_BKINE);
		LL_TIM_ConfigBRK(tim, cfg->brk_pol, LL_TIM_BREAK_FILTER_FDIV1_N8,
				 LL_TIM_BREAK_AFMODE_INPUT);
		LL_TIM_SetOffStates(tim, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_DISABLE);
		LL_TIM_EnableBRK(tim);
	}

	/* Load prescaler, auto-reload, compares and repetition counter (0). */
	LL_TIM_GenerateEvent_UPDATE(tim);
	LL_TIM_ClearFlag_UPDATE(tim);
	LL_TIM_SetRepetitionCounter(tim, 1U); /* Preload, active from the first peak. */

	for (int i = 0; i < N_PHASES; i++) {
		LL_TIM_CC_EnableChannel(tim, ch[i]);
	}
	/* Only drives a pin if pinctrl maps channel 4 (scope view of the trigger). */
	LL_TIM_CC_EnableChannel(tim, LL_TIM_CHANNEL_CH4);
	LL_TIM_EnableAllOutputs(tim); /* No effect while the break input is active. */
	LL_TIM_EnableCounter(tim);

	int ret = check_update_at_peak(cfg, data->info.ts_ns / 1000U + 1U);

	if (ret != 0) {
		LL_TIM_DisableCounter(tim);
		LOG_ERR("%s: update event not at the counter peak (%d)", dev->name, ret);
		return ret;
	}

	LOG_INF("%s: %u Hz PWM, ARR %u, PSC %u, ADC trigger %u ticks before the peak", dev->name,
		cfg->pwm_hz, arr, psc, lead);
	return 0;
}

static int init_adc(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
	struct ps_stm32_data *data = dev->data;
	const struct device *clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	ADC_TypeDef *adc = cfg->adc;
	uint32_t ker;
	int ret;

	ret = clock_control_on(clk, (clock_control_subsys_t)&cfg->adc_pclken[0]);
	if (ret == 0) {
		ret = clock_control_configure(clk, (clock_control_subsys_t)&cfg->adc_pclken[1],
					      NULL);
	}
	if (ret == 0) {
		ret = clock_control_configure(clk, (clock_control_subsys_t)&cfg->adc_presc, NULL);
	}
	if (ret == 0) {
		ret = clock_control_get_rate(clk, (clock_control_subsys_t)&cfg->adc_pclken[1],
					     &ker);
	}
	if (ret != 0) {
		LOG_ERR("%s: ADC clock setup failed (%d)", dev->name, ret);
		return ret;
	}
	if (ker / cfg->adc_div > ADC_CLK_MAX) {
		LOG_ERR("%s: ADC clock %u Hz above %u Hz", dev->name, ker / cfg->adc_div,
			ADC_CLK_MAX);
		return -EINVAL;
	}

	if (cfg->adc_remap != 0U) {
#if defined(CONFIG_SOC_SERIES_STM32C5X)
		/* Inputs with two possible pins: select them before converting. */
		const struct stm32_pclken sbs = {.bus = STM32_CLOCK_BUS_APB3, .enr = BIT(1)};

		ret = clock_control_on(clk, (clock_control_subsys_t)&sbs);
		if (ret != 0) {
			return ret;
		}
		LL_SBS_EnableADCChannelPinRemap(cfg->adc_remap);
#else
		return -ENOTSUP;
#endif
	}

	/* RM0522: leave deep power-down, start the regulator, calibrate, enable. */
	LL_ADC_DisableDeepPowerDown(adc);
	LL_ADC_EnableInternalRegulator(adc);
	if (!POLL_US(LL_ADC_IsActiveFlag_LDORDY(adc) != 0U, 1000U)) {
		LOG_ERR("%s: ADC regulator not ready", dev->name);
		return -EIO;
	}

	LL_ADC_StartCalibration(adc, LL_ADC_IN_SINGLE_ENDED);
	if (!POLL_US(LL_ADC_IsCalibrationOnGoing(adc) == 0U, 100000U)) {
		LOG_ERR("%s: ADC calibration timeout", dev->name);
		return -EIO;
	}

	LL_ADC_SetResolution(adc, LL_ADC_RESOLUTION_12B);
	for (int r = 0; r < N_RANKS; r++) {
		uint32_t ch = adc_channel_ll[cfg->adc_ch[r]];

		LL_ADC_SetChannelPreselection(adc, ch);
		LL_ADC_SetChannelSamplingTime(adc, ch, adc_smp_ll[cfg->adc_smp]);
		LL_ADC_INJ_SetSequencerRanks(adc, adc_rank_ll[r], ch);
	}
	LL_ADC_INJ_SetSequencerLength(adc, LL_ADC_INJ_SEQ_SCAN_ENABLE_4RANKS);
	/* Auxiliary inputs: single software-started regular conversions. */
	for (int k = 0; k < cfg->n_aux; k++) {
		uint32_t ch = adc_channel_ll[cfg->aux_ch[k]];

		LL_ADC_SetChannelPreselection(adc, ch);
		LL_ADC_SetChannelSamplingTime(adc, ch, adc_smp_ll[cfg->aux_smp]);
	}
	LL_ADC_REG_SetTriggerSource(adc, LL_ADC_REG_TRIG_SOFTWARE);
	LL_ADC_REG_SetSequencerLength(adc, LL_ADC_REG_SEQ_SCAN_DISABLE);
	LL_ADC_REG_SetContinuousMode(adc, LL_ADC_REG_CONV_SINGLE);
	LL_ADC_REG_SetOverrun(adc, LL_ADC_REG_OVR_DATA_OVERWRITTEN);
	LL_ADC_INJ_SetTriggerSource(adc, LL_ADC_INJ_TRIG_TIM1_TRGO2);
	LL_ADC_INJ_SetTriggerEdge(adc, LL_ADC_INJ_TRIG_RISING);

	LL_ADC_ClearFlag_ADRDY(adc);
	LL_ADC_Enable(adc);
	if (!POLL_US(LL_ADC_IsActiveFlag_ADRDY(adc) != 0U, 1000U)) {
		LOG_ERR("%s: ADC not ready", dev->name);
		return -EIO;
	}

	for (int k = 0; k < N_PHASES; k++) {
		data->off[k] = cfg->off_nominal;
	}

	LL_ADC_ClearFlag_JEOS(adc);
	LL_ADC_EnableIT_JEOS(adc);
	if (cfg->def_irq_config != NULL) {
		cfg->def_irq_config();
	}
	cfg->adc_irq_config();
	/* Arms the hardware trigger; conversions follow every PWM period. */
	LL_ADC_INJ_StartConversion(adc);

	LOG_INF("%s: ADC clock %u Hz", dev->name, ker / cfg->adc_div);
	return 0;
}

static int ps_stm32_init(const struct device *dev)
{
	const struct ps_stm32_config *cfg = dev->config;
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

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret != 0) {
		LOG_ERR("%s: pinctrl setup failed (%d)", dev->name, ret);
		return ret;
	}

	ret = init_timer(dev, tim_clk);
	if (ret != 0) {
		return ret;
	}
	return init_adc(dev);
}

static DEVICE_API(power_stage, ps_stm32_api) = {
	.calibrate_offsets = ps_stm32_calibrate_offsets,
	.enable = ps_stm32_enable,
	.disable = ps_stm32_disable,
	.set_duty = ps_stm32_set_duty,
	.register_cb = ps_stm32_register_cb,
	.get_info = ps_stm32_get_info,
	.register_deferred = ps_stm32_register_deferred,
	.pend_deferred = ps_stm32_pend_deferred,
	.register_win_cb = ps_stm32_register_win_cb,
	.set_pair = ps_stm32_set_pair,
};

#define TIMER(n)       DT_INST_PARENT(n)
#define ADC(n)         DT_INST_PHANDLE(n, adc)
#define ADC_CC(n)      DT_PARENT(ADC(n)) /* Common node: clocks. */
#define VREF_MV(n)     ((uint64_t)DT_INST_PROP(n, adc_vref_millivolts))
#define I_LSB_UA(n)    PMSM_PS_CURRENT_LSB_UA(DT_DRV_INST(n))
#define VBUS_LSB_UV(n) PMSM_PS_VBUS_LSB_UV(DT_DRV_INST(n))
/* Nominal current offset, counts; rounded. */
#define OFF_NOMINAL(n)                                                                             \
	((int32_t)(((uint64_t)DT_INST_PROP(n, current_offset_millivolts) * ADC_COUNTS +            \
		    VREF_MV(n) / 2U) /                                                             \
		   VREF_MV(n)))

/* Index of \p cycles in the binding's adc-sampling-cycles enum. */
#define SMP_INDEX(cycles)                                                                          \
	((cycles) == 3     ? 0                                                                     \
	 : (cycles) == 5   ? 1                                                                     \
	 : (cycles) == 8   ? 2                                                                     \
	 : (cycles) == 13  ? 3                                                                     \
	 : (cycles) == 25  ? 4                                                                     \
	 : (cycles) == 48  ? 5                                                                     \
	 : (cycles) == 139 ? 6                                                                     \
			   : 7)

/* adc-pin-remap entry -> LL_SBS_REMAP_ADC_* bit, followed by "|". */
#define REMAP_BIT(node, prop, idx)                                                                 \
	CONCAT(LL_SBS_REMAP_ADC_, DT_STRING_UPPER_TOKEN_BY_IDX(node, prop, idx)) |

#define ADC_REMAP(n)                                                                               \
	(COND_CODE_1(DT_INST_NODE_HAS_PROP(n, adc_pin_remap),                                      \
		     (DT_INST_FOREACH_PROP_ELEM(n, adc_pin_remap, REMAP_BIT)), ()) 0U)

#define BRK_POL(n)                                                                                 \
	(DT_INST_ENUM_IDX_OR(n, break_input, 2) == 0   ? LL_TIM_BREAK_POLARITY_LOW                 \
	 : DT_INST_ENUM_IDX_OR(n, break_input, 2) == 1 ? LL_TIM_BREAK_POLARITY_HIGH                \
						       : BRK_NONE)

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_ZLI)
/*
 * Direct zero-latency vector (priority argument ignored): no kernel entry or
 * exit code, which a zero-latency interrupt must not run anyway. A plain
 * function suffices as a Cortex-M handler; the AAPCS prologue saves what it
 * uses, the FPU lazy stacking the rest.
 */
#define ADC_ISR_DEFINE(n)                                                                          \
	HOT static void ps_stm32_adc_vector_##n(void)                                              \
	{                                                                                          \
		ps_stm32_adc_isr(DEVICE_DT_INST_GET(n));                                           \
	}                                                                                          \
	static void ps_stm32_adc_irq_config_##n(void)                                              \
	{                                                                                          \
		IRQ_DIRECT_CONNECT(DT_IRQN(ADC(n)), 0, ps_stm32_adc_vector_##n, IRQ_ZERO_LATENCY); \
		irq_enable(DT_IRQN(ADC(n)));                                                       \
	}
#else
#define ADC_ISR_DEFINE(n)                                                                          \
	static void ps_stm32_adc_irq_config_##n(void)                                              \
	{                                                                                          \
		IRQ_CONNECT(DT_IRQN(ADC(n)), DT_IRQ(ADC(n), priority), ps_stm32_adc_isr,           \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_IRQN(ADC(n)));                                                       \
	}
#endif

/*
 * Deferred vector (interrupts on the power-stage node). Without the
 * zero-latency ADC interrupt its priority must be below the ADC's.
 */
#if defined(CONFIG_PMSM_POWER_STAGE_STM32_ZLI)
#define DEF_PRIO_OK(n) 1
#else
#define DEF_PRIO_OK(n) (DT_INST_IRQ(n, priority) > DT_IRQ(ADC(n), priority))
#endif

#define DEF_ISR_DEFINE(n)                                                                          \
	COND_CODE_1(DT_INST_IRQ_HAS_IDX(n, 0),                                                     \
		    (BUILD_ASSERT(DEF_PRIO_OK(n),                                                  \
				  "interrupts: priority must be below the ADC interrupt's");       \
		     static void ps_stm32_def_irq_config_##n(void)                                 \
		     {                                                                             \
			     IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority),                \
					 ps_stm32_def_isr, DEVICE_DT_INST_GET(n), 0);              \
			     irq_enable(DT_INST_IRQN(n));                                          \
		     }),                                                                           \
		    ())

#define DEF_IRQ_CONFIG(n) COND_CODE_1(DT_INST_IRQ_HAS_IDX(n, 0), (ps_stm32_def_irq_config_##n), (NULL))
#define DEF_IRQ(n)        COND_CODE_1(DT_INST_IRQ_HAS_IDX(n, 0), (DT_INST_IRQN(n)), (0U))

/* RCC ADCDACPRE field value for a divider of 2^k. */
#define ADC_PRESC_FIELD(div) LOG2(div)

#define PS_STM32_DEFINE(n)                                                                           \
	BUILD_ASSERT(DT_NODE_HAS_COMPAT(TIMER(n), st_stm32_timers),                                  \
		     "pmsm,stm32-power-stage must be a child of an st,stm32-timers node");           \
	BUILD_ASSERT(DT_INST_PROP(n, pwm_frequency_hz) > 0, "pwm-frequency-hz must be > 0");         \
	BUILD_ASSERT(DT_INST_PROP(n, max_duty_permille) > 500 &&                                     \
			     DT_INST_PROP(n, max_duty_permille) <= 1000,                             \
		     "max-duty-permille must be in 501..1000");                                      \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, enable_gpios) == N_PHASES,                                  \
		     "enable-gpios needs one GPIO per phase");                                       \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, adc_channels) == N_RANKS,                                   \
		     "adc-channels needs ia, ib, ic and vbus");                                      \
	BUILD_ASSERT(DT_INST_PROP_LEN_OR(n, aux_adc_channels, 0) <= N_AUX_MAX,                       \
		     "aux-adc-channels: at most 4 inputs");                                          \
	BUILD_ASSERT(DT_INST_PROP(n, current_sense_micro_ohms) > 0 &&                                \
			     DT_INST_PROP(n, current_amp_gain_permille) > 0,                         \
		     "current sensing needs a shunt and a gain");                                    \
	BUILD_ASSERT(I_LSB_UA(n) > 0 && VBUS_LSB_UV(n) > 0,                                          \
		     "an ADC count is below 1 uA (current) or 1 uV (vbus-gain-permille)");           \
	BUILD_ASSERT(DT_INST_PROP(n, control_divider) == 1 || DT_INST_IRQ_HAS_IDX(n, 0),             \
		     "control-divider > 1 needs interrupts (the deferred callback's vector)");       \
                                                                                                     \
	PINCTRL_DT_INST_DEFINE(n);                                                                   \
                                                                                                     \
	static const struct stm32_pclken ps_stm32_pclken_##n[] = STM32_DT_CLOCKS(TIMER(n));          \
	static const struct stm32_pclken ps_stm32_adc_pclken_##n[] = STM32_DT_CLOCKS(ADC_CC(n));     \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, aux_adc_channels),                                    \
		    (static const uint8_t ps_stm32_aux_ch_##n[] =                                  \
			     DT_INST_PROP(n, aux_adc_channels);),                                  \
		    ()) \
                                                                                                     \
	ADC_ISR_DEFINE(n)                                                                            \
	DEF_ISR_DEFINE(n)                                                                            \
                                                                                                     \
	static const struct ps_stm32_config ps_stm32_config_##n = {                                  \
		.tim = (TIM_TypeDef *)DT_REG_ADDR(TIMER(n)),                                         \
		.pclken = ps_stm32_pclken_##n,                                                       \
		.pclk_len = DT_NUM_CLOCKS(TIMER(n)),                                                 \
		.reset = RESET_DT_SPEC_GET(TIMER(n)),                                                \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                           \
		.en =                                                                                \
			{                                                                            \
				GPIO_DT_SPEC_INST_GET_BY_IDX(n, enable_gpios, 0),                    \
				GPIO_DT_SPEC_INST_GET_BY_IDX(n, enable_gpios, 1),                    \
				GPIO_DT_SPEC_INST_GET_BY_IDX(n, enable_gpios, 2),                    \
			},                                                                           \
		.stby = GPIO_DT_SPEC_INST_GET_OR(n, standby_gpios, {0}),                             \
		.pwm_hz = DT_INST_PROP(n, pwm_frequency_hz),                                         \
		.control_div = DT_INST_PROP(n, control_divider),                                     \
		.max_duty = POWER_STAGE_Q16_PERMILLE(DT_INST_PROP(n, max_duty_permille)),            \
		.dead_time_ns = DT_INST_PROP(n, dead_time_ns),                                       \
		.adc = (ADC_TypeDef *)DT_REG_ADDR(ADC(n)),                                           \
		.adc_pclken = ps_stm32_adc_pclken_##n,                                               \
		.adc_presc =                                                                         \
			{                                                                            \
				.bus = DT_CLOCKS_CELL_BY_IDX(ADC_CC(n), 1, bus),                     \
				.enr = ADCDACPRE_SEL(                                                \
					ADC_PRESC_FIELD(DT_INST_PROP(n, adc_clock_divider))),        \
			},                                                                           \
		.adc_div = DT_INST_PROP(n, adc_clock_divider),                                       \
		.adc_irq_config = ps_stm32_adc_irq_config_##n,                                       \
		.adc_irq = DT_IRQN(ADC(n)),                                                          \
		.def_irq_config = DEF_IRQ_CONFIG(n),                                                 \
		.def_irq = DEF_IRQ(n),                                                               \
		.adc_ch = DT_INST_PROP(n, adc_channels),                                             \
		.adc_smp = SMP_INDEX(DT_INST_PROP(n, adc_sampling_cycles)),                          \
		.adc_remap = ADC_REMAP(n),                                                           \
		.aux_ch = COND_CODE_1(DT_INST_NODE_HAS_PROP(n, aux_adc_channels),                  \
				      (ps_stm32_aux_ch_##n), (NULL)),                                               \
			 .n_aux = DT_INST_PROP_LEN_OR(n, aux_adc_channels, 0),                       \
			 .aux_smp = SMP_INDEX(DT_INST_PROP(n, aux_adc_sampling_cycles)),             \
			 .lead_ns = DT_INST_PROP(n, adc_trigger_lead_ns), .brk_pol = BRK_POL(n),     \
			 .i_lsb_ua = I_LSB_UA(n), .vbus_lsb_uv = VBUS_LSB_UV(n),                     \
			 .off_nominal = OFF_NOMINAL(n),                                              \
			 .off_lim = (OFFSET_MAX_UA + I_LSB_UA(n) / 2U) / I_LSB_UA(n),                \
		};                                                                                   \
	static struct ps_stm32_data ps_stm32_data_##n = {                                            \
		.aux_lock = Z_MUTEX_INITIALIZER(ps_stm32_data_##n.aux_lock),                         \
	};                                                                                           \
                                                                                                     \
	DEVICE_DT_INST_DEFINE(n, ps_stm32_init, NULL, &ps_stm32_data_##n, &ps_stm32_config_##n,      \
			      POST_KERNEL, CONFIG_PMSM_POWER_STAGE_INIT_PRIORITY, &ps_stm32_api);

DT_INST_FOREACH_STATUS_OKAY(PS_STM32_DEFINE)
