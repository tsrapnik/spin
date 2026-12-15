/*
 * SPDX-License-Identifier: MIT
 *
 * Simulated power stage: the plant model (lib/plant) behind the power-stage
 * driver API. See include/pmsm/power_stage_sim.h.
 */

#define DT_DRV_COMPAT pmsm_sim_power_stage

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <pmsm/plant.h>
#include <pmsm/power_stage.h>
#include <pmsm/power_stage_sim.h>

LOG_MODULE_REGISTER(pmsm_power_stage_sim, CONFIG_PMSM_POWER_STAGE_LOG_LEVEL);

/* Largest sense offset calibration accepts, A. */
#define OFFSET_MAX  1.0f
/* Samples averaged by the offset calibration when there is noise. */
#define CAL_SAMPLES 1024

/* Bits of ps_sim_data.flags. */
enum {
	FLAG_ENABLED,     /* Outputs on. */
	FLAG_BRK_ACTIVE,  /* Break input held active. */
	FLAG_BRK_PENDING, /* Break fired, not yet reported in a sample. */
	FLAG_DEF_PENDING, /* Deferred callback pended, not yet run. */
};

struct ps_sim_config {
	struct plant_params plant;
	struct power_stage_info info;
	float lsb;      /* Current count, A. */
	float vbus_lsb; /* Bus-voltage count, V. */
	float noise;    /* Current noise sigma, A; 0 = none. */
	uint32_t seed;
	uint32_t pwm_hz;
	uint32_t tick_us; /* Timer period; 0: manual stepping. */
};

struct ps_sim_data {
	const struct device *dev;
	struct k_spinlock lock; /* Guards the plant, the callback and the offsets. */
	struct k_timer timer;
	struct plant p;
	power_stage_cb_t cb;
	void *user;
	power_stage_deferred_cb_t def_cb;
	void *def_user;
	uint64_t def_due;   /* Cycle whose per-cycle callback is followed by the deferred one. */
	uint32_t def_delay; /* Periods the deferred callback runs late (test hook). */
	/* Window callback (split cycle): samples so far, the pair written and the next one. */
	power_stage_win_cb_t win_cb;
	void *win_user;
	unsigned int wk;
	unsigned int wset;
	bool pend_new;
	struct power_stage_sample wbuf[POWER_STAGE_CONTROL_DIV_MAX];
	struct plant_abc pair[2];
	struct plant_abc pend[2];
	struct plant_abc duty;    /* Latest set_duty() as 0..1, applied by plant_step(). */
	struct plant_abc off_inj; /* Injected sense offset, A. */
	int32_t off_cal[3];       /* Calibrated offset, counts, removed from samples. */
	atomic_t flags;
	uint64_t rng; /* xorshift64 state of the sense noise. */
	uint64_t cycles;
	int64_t t0; /* Kernel uptime at the timer start, ticks. */
};

#define ZERO_DUTY ((struct plant_abc){.a = 0.5f, .b = 0.5f, .c = 0.5f})

/* Q16 duty as 0..1 (exact: 16-bit integers are exact in float). */
static inline float duty_from_q16(uint16_t q)
{
	return (float)q * (1.0f / 65536.0f);
}

/* Uniform in [0, 1) from xorshift64. */
static float uniform(struct ps_sim_data *data)
{
	uint64_t x = data->rng;

	x ^= x << 13;
	x ^= x >> 7;
	x ^= x << 17;
	data->rng = x;
	return (float)(x >> 40) * (1.0f / 16777216.0f);
}

/* Approximately normal: sum of 12 uniforms minus 6 (bounded at +-6 sigma). */
static float gauss(struct ps_sim_data *data)
{
	float s = -6.0f;

	for (int k = 0; k < 12; k++) {
		s += uniform(data);
	}
	return s;
}

/* \p x / \p lsb rounded and limited to [lo, hi]. */
static int32_t to_counts(float x, float lsb, int32_t lo, int32_t hi)
{
	float n = roundf(x / lsb);

	if (!(n >= (float)lo)) {
		return lo;
	}
	return (n <= (float)hi) ? (int32_t)n : hi;
}

/* Raw sensed current in counts: value plus injected offset plus noise, quantised. */
static int32_t sense(const struct ps_sim_config *cfg, struct ps_sim_data *data, float i, float off)
{
	float x = i + off;

	if (cfg->noise > 0.0f) {
		x += cfg->noise * gauss(data);
	}
	return to_counts(x, cfg->lsb, INT16_MIN, INT16_MAX);
}

static int16_t sat16(int32_t x)
{
	return (int16_t)CLAMP(x, INT16_MIN, INT16_MAX);
}

/* One PWM period. Called with data->lock held. */
static void run_cycle(const struct device *dev, struct ps_sim_data *data)
{
	const struct ps_sim_config *cfg = dev->config;
	struct plant_sample ps = plant_sample(&data->p);
	struct power_stage_sample s = {
		.ia = sat16(sense(cfg, data, ps.ia, data->off_inj.a) - data->off_cal[0]),
		.ib = sat16(sense(cfg, data, ps.ib, data->off_inj.b) - data->off_cal[1]),
		.ic = sat16(sense(cfg, data, ps.ic, data->off_inj.c) - data->off_cal[2]),
		.vbus = (uint16_t)to_counts(ps.vbus, cfg->vbus_lsb, 0, UINT16_MAX),
		.flags = atomic_test_and_clear_bit(&data->flags, FLAG_BRK_PENDING)
				 ? POWER_STAGE_FLAG_BREAK
				 : 0U,
	};

	if (data->win_cb != NULL) {
		/* As the STM32 driver: store, write the next set; at the window's end the callback.
		 */
		unsigned int n = cfg->info.control_div;
		unsigned int k = data->wk;
		bool end = k + 1U >= n;

		if (end && data->pend_new) {
			data->pair[0] = data->pend[0];
			data->pair[1] = data->pend[1];
			data->pend_new = false;
		}
		if (!end && (s.flags & POWER_STAGE_FLAG_BREAK) != 0U) {
			/* As the STM32 driver: the break is polled at the window's end only. */
			s.flags &= ~POWER_STAGE_FLAG_BREAK;
			atomic_set_bit(&data->flags, FLAG_BRK_PENDING);
		}
		s.flags |= (data->wset != 0U) ? POWER_STAGE_FLAG_SET_B : 0U;
		data->wbuf[k] = s;
		data->duty = data->pair[data->wset];
		data->wset ^= 1U;
		if (end) {
			data->wk = 0U;
			data->win_cb(dev, data->wbuf, n, data->win_user);
		} else {
			data->wk = k + 1U;
		}
	} else if (data->cb != NULL) {
		data->cb(dev, &s, data->user);
	}
	/* As on hardware: after the per-cycle callback, before the period ends. */
	if (data->cycles >= data->def_due &&
	    atomic_test_and_clear_bit(&data->flags, FLAG_DEF_PENDING) && data->def_cb != NULL) {
		data->def_cb(dev, data->def_user);
	}

	if (atomic_test_bit(&data->flags, FLAG_ENABLED)) {
		plant_step(&data->p, data->duty);
	} else {
		plant_coast(&data->p);
	}
	data->cycles++;
}

static void run_cycles(const struct device *dev, unsigned int n)
{
	struct ps_sim_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	for (unsigned int i = 0; i < n; i++) {
		run_cycle(dev, data);
	}
	k_spin_unlock(&data->lock, key);
}

/*
 * Run the cycles due by now, so simulated time follows the kernel clock
 * however the timer period rounds to ticks. Only the timer runs cycles in
 * this mode, so data->cycles is read without the lock.
 */
static void timer_expiry(struct k_timer *timer)
{
	struct ps_sim_data *data = CONTAINER_OF(timer, struct ps_sim_data, timer);
	const struct ps_sim_config *cfg = data->dev->config;
	uint64_t ticks = (uint64_t)(k_uptime_ticks() - data->t0);
	uint64_t due = ticks * cfg->pwm_hz / CONFIG_SYS_CLOCK_TICKS_PER_SEC;

	if (due > data->cycles) {
		run_cycles(data->dev, (unsigned int)MIN(due - data->cycles, UINT_MAX));
	}
}

static int ps_sim_calibrate_offsets(const struct device *dev)
{
	struct ps_sim_data *data = dev->data;
	int ret = 0;

	if (atomic_test_bit(&data->flags, FLAG_ENABLED)) {
		return -EBUSY;
	}

	/*
	 * The raw sample with the outputs off, averaged as the hardware does
	 * (one sample without noise: the plant is deterministic).
	 */
	const struct ps_sim_config *cfg = dev->config;
	int n = (cfg->noise > 0.0f) ? CAL_SAMPLES : 1;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	struct plant_sample ps = plant_sample(&data->p);
	int32_t sum[3] = {0};
	int32_t lim = (int32_t)(OFFSET_MAX / cfg->lsb);

	for (int k = 0; k < n; k++) {
		sum[0] += sense(cfg, data, ps.ia, data->off_inj.a);
		sum[1] += sense(cfg, data, ps.ib, data->off_inj.b);
		sum[2] += sense(cfg, data, ps.ic, data->off_inj.c);
	}
	for (int k = 0; k < 3; k++) {
		/* Mean rounded to nearest (half away from zero). */
		int32_t off = (sum[k] + (sum[k] >= 0 ? n / 2 : -n / 2)) / n;

		if (off < -lim || off > lim) {
			ret = -ERANGE;
		}
		sum[k] = off;
	}
	if (ret == 0) {
		for (int k = 0; k < 3; k++) {
			data->off_cal[k] = sum[k];
		}
	}
	k_spin_unlock(&data->lock, key);

	if (ret != 0) {
		LOG_ERR("%s: sense offset out of range", dev->name);
	}
	return ret;
}

static int ps_sim_enable(const struct device *dev)
{
	struct ps_sim_data *data = dev->data;

	if (atomic_test_bit(&data->flags, FLAG_BRK_ACTIVE)) {
		return -EIO;
	}
	atomic_set_bit(&data->flags, FLAG_ENABLED);
	return 0;
}

static void pair_half(struct ps_sim_data *data)
{
	for (int k = 0; k < 2; k++) {
		data->pair[k] = ZERO_DUTY;
		data->pend[k] = ZERO_DUTY;
	}
	data->pend_new = false;
}

static void ps_sim_disable(const struct device *dev)
{
	struct ps_sim_data *data = dev->data;

	atomic_clear_bit(&data->flags, FLAG_ENABLED);
	data->duty = ZERO_DUTY;
	pair_half(data);
}

static int ps_sim_register_win_cb(const struct device *dev, power_stage_win_cb_t cb, void *user)
{
	const struct ps_sim_config *cfg = dev->config;
	struct ps_sim_data *data = dev->data;

	if (cfg->info.control_div <= 1U) {
		return -ENOTSUP;
	}
	if (atomic_test_bit(&data->flags, FLAG_ENABLED)) {
		return -EBUSY;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->win_cb = cb;
	data->win_user = user;
	data->wk = 0U;
	data->wset = 0U;
	pair_half(data);
	k_spin_unlock(&data->lock, key);
	return 0;
}

/* From the window callback, so with data->lock held. */
static void ps_sim_set_pair(const struct device *dev, const struct power_stage_pair *p)
{
	const struct ps_sim_config *cfg = dev->config;
	struct ps_sim_data *data = dev->data;
	uint16_t m = cfg->info.max_duty;

	for (int k = 0; k < 2; k++) {
		data->pend[k] = (struct plant_abc){
			.a = duty_from_q16(power_stage_clamp_duty(p->d[k][0], m)),
			.b = duty_from_q16(power_stage_clamp_duty(p->d[k][1], m)),
			.c = duty_from_q16(power_stage_clamp_duty(p->d[k][2], m)),
		};
	}
	data->pend_new = true;
}

static void ps_sim_set_duty(const struct device *dev, uint16_t da, uint16_t db, uint16_t dc)
{
	const struct ps_sim_config *cfg = dev->config;
	struct ps_sim_data *data = dev->data;
	uint16_t m = cfg->info.max_duty;

	data->duty = (struct plant_abc){
		.a = duty_from_q16(power_stage_clamp_duty(da, m)),
		.b = duty_from_q16(power_stage_clamp_duty(db, m)),
		.c = duty_from_q16(power_stage_clamp_duty(dc, m)),
	};
}

static int ps_sim_register_cb(const struct device *dev, power_stage_cb_t cb, void *user)
{
	struct ps_sim_data *data = dev->data;

	if (atomic_test_bit(&data->flags, FLAG_ENABLED)) {
		return -EBUSY;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->cb = cb;
	data->user = user;
	k_spin_unlock(&data->lock, key);
	return 0;
}

static int ps_sim_register_deferred(const struct device *dev, power_stage_deferred_cb_t cb,
				    void *user)
{
	struct ps_sim_data *data = dev->data;

	if (atomic_test_bit(&data->flags, FLAG_ENABLED)) {
		return -EBUSY;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->def_cb = cb;
	data->def_user = user;
	atomic_clear_bit(&data->flags, FLAG_DEF_PENDING);
	k_spin_unlock(&data->lock, key);
	return 0;
}

/* From the per-cycle callback, so with data->lock held. */
static void ps_sim_pend_deferred(const struct device *dev)
{
	struct ps_sim_data *data = dev->data;

	if (!atomic_test_and_set_bit(&data->flags, FLAG_DEF_PENDING)) {
		data->def_due = data->cycles + data->def_delay;
	}
}

static const struct power_stage_info *ps_sim_get_info(const struct device *dev)
{
	const struct ps_sim_config *cfg = dev->config;

	return &cfg->info;
}

int power_stage_sim_run(const struct device *dev, unsigned int n)
{
	const struct ps_sim_config *cfg = dev->config;

	if (cfg->tick_us != 0U) {
		return -EBUSY;
	}
	run_cycles(dev, n);
	return 0;
}

struct plant *power_stage_sim_lock(const struct device *dev, k_spinlock_key_t *key)
{
	struct ps_sim_data *data = dev->data;

	*key = k_spin_lock(&data->lock);
	return &data->p;
}

void power_stage_sim_unlock(const struct device *dev, k_spinlock_key_t key)
{
	struct ps_sim_data *data = dev->data;

	k_spin_unlock(&data->lock, key);
}

void power_stage_sim_set_offset(const struct device *dev, float a, float b, float c)
{
	struct ps_sim_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->off_inj = (struct plant_abc){.a = a, .b = b, .c = c};
	k_spin_unlock(&data->lock, key);
}

void power_stage_sim_brk(const struct device *dev, bool active)
{
	struct ps_sim_data *data = dev->data;

	if (active) {
		atomic_set_bit(&data->flags, FLAG_BRK_ACTIVE);
		atomic_clear_bit(&data->flags, FLAG_ENABLED);
		data->duty = ZERO_DUTY;
		atomic_set_bit(&data->flags, FLAG_BRK_PENDING);
	} else {
		atomic_clear_bit(&data->flags, FLAG_BRK_ACTIVE);
	}
}

void power_stage_sim_deferred_delay(const struct device *dev, unsigned int periods)
{
	struct ps_sim_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->def_delay = periods;
	k_spin_unlock(&data->lock, key);
}

uint64_t power_stage_sim_cycles(const struct device *dev)
{
	struct ps_sim_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint64_t n = data->cycles;

	k_spin_unlock(&data->lock, key);
	return n;
}

static int ps_sim_init(const struct device *dev)
{
	const struct ps_sim_config *cfg = dev->config;
	struct ps_sim_data *data = dev->data;

	if (plant_init(&data->p, &cfg->plant) != 0) {
		LOG_ERR("%s: invalid plant parameters", dev->name);
		return -EINVAL;
	}
	data->dev = dev;
	data->duty = ZERO_DUTY;
	pair_half(data);
	data->rng = (cfg->seed != 0U) ? cfg->seed : 1U;

	if (cfg->tick_us != 0U) {
		data->t0 = k_uptime_ticks();
		k_timer_init(&data->timer, timer_expiry, NULL);
		k_timer_start(&data->timer, K_USEC(cfg->tick_us), K_USEC(cfg->tick_us));
	}
	return 0;
}

static DEVICE_API(power_stage, ps_sim_api) = {
	.calibrate_offsets = ps_sim_calibrate_offsets,
	.enable = ps_sim_enable,
	.disable = ps_sim_disable,
	.set_duty = ps_sim_set_duty,
	.register_cb = ps_sim_register_cb,
	.get_info = ps_sim_get_info,
	.register_deferred = ps_sim_register_deferred,
	.pend_deferred = ps_sim_pend_deferred,
	.register_win_cb = ps_sim_register_win_cb,
	.set_pair = ps_sim_set_pair,
};

#define PS_SIM_DEFINE(n)                                                                           \
	BUILD_ASSERT(DT_INST_PROP(n, pwm_frequency_hz) > 0, "pwm-frequency-hz must be > 0");       \
	BUILD_ASSERT(DT_INST_PROP(n, current_lsb_microamps) > 0,                                   \
		     "current-lsb-microamps must be > 0");                                         \
	BUILD_ASSERT(DT_INST_PROP(n, vbus_lsb_microvolts) > 0, "vbus-lsb-microvolts must be > 0"); \
	BUILD_ASSERT(DT_INST_PROP(n, max_duty_permille) > 500 &&                                   \
			     DT_INST_PROP(n, max_duty_permille) <= 1000,                           \
		     "max-duty-permille must be in 501..1000");                                    \
                                                                                                   \
	static const struct ps_sim_config ps_sim_config_##n = {                                    \
		.plant =                                                                           \
			{                                                                          \
				.rs = DT_INST_PROP(n, resistance_micro_ohms) * 1e-6f,              \
				.ls = DT_INST_PROP(n, inductance_nano_henries) * 1e-9f,            \
				.ld = DT_INST_PROP(n, d_inductance_nano_henries) * 1e-9f,          \
				.lq = DT_INST_PROP(n, q_inductance_nano_henries) * 1e-9f,          \
				.dsat = DT_INST_PROP(n, d_saturation_milli_per_amp) * 1e-3f,       \
				.cross = DT_INST_PROP(n, cross_saturation_nano_henries_per_amp) *  \
					 1e-9f,                                                    \
				.psi = DT_INST_PROP(n, flux_linkage_micro_webers) * 1e-6f,         \
				.pole_pairs = DT_INST_PROP(n, pole_pairs),                         \
				.j = DT_INST_PROP(n, inertia_nano_kg_m2) * 1e-9f,                  \
				.b = DT_INST_PROP(n, viscous_friction_nano_nm_s) * 1e-9f,          \
				.vbus = DT_INST_PROP(n, vbus_millivolts) * 1e-3f,                  \
				.t_dead = DT_INST_PROP(n, dead_time_ns) * 1e-9f,                   \
				.ts = 1.0f / DT_INST_PROP(n, pwm_frequency_hz),                    \
				.duty_delay = DT_INST_PROP(n, duty_delay),                         \
				.substeps = DT_INST_PROP(n, substeps),                             \
			},                                                                         \
		.info =                                                                            \
			{                                                                          \
				.ts_ns = (1000000000U + DT_INST_PROP(n, pwm_frequency_hz) / 2U) /  \
					 DT_INST_PROP(n, pwm_frequency_hz),                        \
				.dead_time_ns = DT_INST_PROP(n, dead_time_ns),                     \
				.current_lsb_ua = DT_INST_PROP(n, current_lsb_microamps),          \
				.vbus_lsb_uv = DT_INST_PROP(n, vbus_lsb_microvolts),               \
				.max_duty = POWER_STAGE_Q16_PERMILLE(                              \
					DT_INST_PROP(n, max_duty_permille)),                       \
				.duty_delay = DT_INST_PROP(n, duty_delay),                         \
				.control_div = DT_INST_PROP(n, control_divider),                   \
			},                                                                         \
		.lsb = DT_INST_PROP(n, current_lsb_microamps) * 1e-6f,                             \
		.vbus_lsb = DT_INST_PROP(n, vbus_lsb_microvolts) * 1e-6f,                          \
		.noise = DT_INST_PROP(n, current_noise_microamps) * 1e-6f,                         \
		.seed = DT_INST_PROP(n, noise_seed),                                               \
		.pwm_hz = DT_INST_PROP(n, pwm_frequency_hz),                                       \
		.tick_us = DT_INST_PROP(n, tick_period_us),                                        \
	};                                                                                         \
	static struct ps_sim_data ps_sim_data_##n;                                                 \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, ps_sim_init, NULL, &ps_sim_data_##n, &ps_sim_config_##n,          \
			      POST_KERNEL, CONFIG_PMSM_POWER_STAGE_INIT_PRIORITY, &ps_sim_api);

DT_INST_FOREACH_STATUS_OKAY(PS_SIM_DEFINE)
