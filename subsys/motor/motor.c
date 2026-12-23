/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device, kernel glue: the power stage's per-cycle callback (and,
 * with a split cycle, its deferred callback), the motor thread, cmd/status
 * (and window/pair) exchanged via double buffers, excitation and trace
 * switching. The numbers (devicetree values, controller, the motor.h
 * functions with numeric arguments) are in the numeric part of the FOC core
 * built (motor_float.c), behind motor_num.h. See include/pmsm/motor.h.
 */

#define DT_DRV_COMPAT pmsm_motor

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>

#include "motor_num.h"

LOG_MODULE_REGISTER(pmsm_motor, CONFIG_PMSM_MOTOR_LOG_LEVEL);

BUILD_ASSERT(CONFIG_PMSM_MOTOR_INIT_PRIORITY > CONFIG_PMSM_POWER_STAGE_INIT_PRIORITY,
	     "motors must initialise after their power stages");
BUILD_ASSERT(((uint64_t)CONFIG_PMSM_MOTOR_PERIOD_US * CONFIG_SYS_CLOCK_TICKS_PER_SEC) % 1000000U ==
		     0U,
	     "CONFIG_PMSM_MOTOR_PERIOD_US must be a whole number of kernel ticks "
	     "(raise CONFIG_SYS_CLOCK_TICKS_PER_SEC)");

/*
 * Single-writer double buffers. The writer fills b[(n + 1) & 1], then
 * increments n (atomic_inc() wraps); the reader uses b[n & 1]. Zephyr's
 * atomics are sequentially consistent, so they also order the buffer
 * accesses.
 *
 * cmd: written by the thread, read in the interrupt. The interrupt
 * cannot be preempted by the thread, so its read is never torn.
 *
 * status: written in the interrupt, read by the thread. The interrupt can
 * run during the thread's copy; one write goes into the other buffer, a
 * second one reuses the buffer being copied, so the thread retries when n
 * advanced by two or more.
 */
struct cmd_buf {
	struct foc_cmd b[2];
	atomic_t n;
};

struct status_buf {
	struct foc_status b[2];
	atomic_t n;
};

/*
 * Split cycle (power stage control_div > 1): the per-cycle callback (fast
 * path) and the slow path exchange the window and the duty pair.
 *
 * Inline (default): the slow path runs in the per-cycle callback at the
 * window's end, on the fast path's own window; the pair buffer is written
 * and read in the same interrupt.
 *
 * Deferred (CONFIG_PMSM_MOTOR_SPLIT_DEFERRED): win is written by the fast
 * path at each window's end, read by the slow path, which the fast path
 * preempts: read like status (retry). pair: written by the slow path, read
 * by the fast path, which the slow path cannot preempt: read like cmd. The
 * status is written by the slow path then, and cmd read there too (the
 * thread cannot preempt it either).
 */
#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
struct win_buf {
	struct foc_win b[2];
	atomic_t n;
};
#endif

struct pair_buf {
	struct foc_pair b[2];
	atomic_t n;
};

struct motor_config {
	const struct device *ps;
	struct motor_num *num;
	const struct motor_num_cfg *num_cfg;
	k_thread_stack_t *stack;
	size_t stack_size;
};

struct motor_data {
	/* Interrupt side. */
	struct motor_num *num;
	bool pwm_on;
#if MOTOR_SPLIT
	bool split;    /* control_div > 1. */
	bool win_mode; /* Split with the window callback: duties go out as pairs. */
#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
	struct win_buf win;
#endif
	struct pair_buf pair;
#endif

	struct cmd_buf cmd;
	struct status_buf status;

#if defined(CONFIG_PMSM_MOTOR_TRACE)
	/* Written by the interrupt while tr_left > 0; tr_div/tr_cnt set before arming. */
	atomic_t tr_left;
	atomic_t tr_armed; /* Ever started. */
	unsigned int tr_div, tr_cnt;
	struct motor_trace_sample tr[CONFIG_PMSM_MOTOR_TRACE_SAMPLES];
#endif

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	/*
	 * Excitation. The numeric excitation state is written by the thread
	 * while ex_on is 0, then used by the interrupt while it is 1. The
	 * interrupt clears ex_on on a fault and sets ex_faults and
	 * ex_fault_new first.
	 */
	atomic_t ex_on;
	atomic_t ex_faults;
	atomic_t ex_fault_new;
#endif

	/* Thread side, guarded by lock (the API callers and the thread). */
	struct k_mutex lock;
	struct foc_status st; /* Latest status read by the thread. */
	uint32_t late;

	struct k_timer timer;
	struct k_thread thread;
};

/*
 * atomic_get() and atomic_set() for the per-cycle path. GCC at -Os may emit
 * Zephyr's static inline versions out of line, in flash: with
 * CONFIG_PMSM_RAM_TEXT a veneer call per use (LOG.md, v9). Same semantics
 * (sequentially consistent).
 */
#if defined(CONFIG_ATOMIC_OPERATIONS_BUILTIN)
static ALWAYS_INLINE atomic_val_t hot_get(const atomic_t *x)
{
	return __atomic_load_n(x, __ATOMIC_SEQ_CST);
}

static ALWAYS_INLINE void hot_set(atomic_t *x, atomic_val_t v)
{
	__atomic_store_n(x, v, __ATOMIC_SEQ_CST);
}
#else
#define hot_get(x)    atomic_get(x)
#define hot_set(x, v) ((void)atomic_set((x), (v)))
#endif

static void cmd_publish(struct cmd_buf *x, const struct foc_cmd *c)
{
	atomic_val_t n = atomic_get(&x->n);

	x->b[(n + 1) & 1] = *c;
	atomic_inc(&x->n);
}

static void status_read(struct status_buf *x, struct foc_status *st)
{
	atomic_val_t n1, n2;

	do {
		n1 = atomic_get(&x->n);
		*st = x->b[n1 & 1];
		n2 = atomic_get(&x->n);
	} while ((unsigned long)n2 - (unsigned long)n1 >= 2U);
}

/* One trace sample per tr_div controller steps (interrupt). */
MOTOR_HOT static void trace_step(struct motor_data *d, const struct foc_status *st)
{
#if defined(CONFIG_PMSM_MOTOR_TRACE)
	atomic_val_t left = hot_get(&d->tr_left);

	if (left > 0 && ++d->tr_cnt >= d->tr_div) {
		d->tr_cnt = 0U;
		motor_num_trace(st, &d->tr[CONFIG_PMSM_MOTOR_TRACE_SAMPLES - left]);
		atomic_dec(&d->tr_left);
	}
#else
	ARG_UNUSED(d);
	ARG_UNUSED(st);
#endif
}

#if MOTOR_SPLIT
#define MOTOR_WIN_ON(d) ((d)->win_mode)
#else
#define MOTOR_WIN_ON(d) false
#endif

/* One duty for the next period, or (window callback) for both sets of the next window. */
MOTOR_HOT static void put_duty(const struct device *ps, struct motor_data *d,
			       const struct motor_duty *duty)
{
#if MOTOR_SPLIT
	if (d->win_mode) {
		struct power_stage_pair p = {
			.d = {{duty->a, duty->b, duty->c}, {duty->a, duty->b, duty->c}}};

		power_stage_set_pair(ps, &p);
		return;
	}
#else
	ARG_UNUSED(d);
#endif
	power_stage_set_duty(ps, duty->a, duty->b, duty->c);
}

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/*
 * Per PWM cycle (window callback: per window) while the controller is off:
 * the excitation current loop.
 * Returns true if the outputs are to stay on.
 */
MOTOR_HOT static bool excite_step(const struct device *ps, struct motor_data *d,
				  const struct power_stage_sample *s)
{
	if (hot_get(&d->ex_on) == 0) {
		return false;
	}

	struct motor_duty duty;
	unsigned int f = motor_num_excite(d->num, s, &duty);

	if (f == 0U) {
		put_duty(ps, d, &duty);
		if (!d->pwm_on) {
			d->pwm_on = power_stage_enable(ps) == 0;
			if (!d->pwm_on) {
				f |= FOC_FAULT_EXT;
			}
		}
	}
	if (f != 0U) {
		hot_set(&d->ex_faults, (atomic_val_t)f);
		hot_set(&d->ex_fault_new, 1);
		hot_set(&d->ex_on, 0);
		return false;
	}
	return true;
}
#endif

/*
 * The outputs: on with \p duty (NULL: the window callback's pair, set
 * separately), or off (excitation, if one runs, instead).
 */
MOTOR_HOT static void outputs(const struct device *ps, struct motor_data *d,
			      const struct power_stage_sample *s, bool on,
			      const struct motor_duty *duty)
{
	if (!on) {
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		if (excite_step(ps, d, s)) {
			return;
		}
#else
		ARG_UNUSED(s);
#endif
		/* Every cycle: also resets the duty after a hardware break. */
		power_stage_disable(ps);
		d->pwm_on = false;
		return;
	}
	if (duty != NULL) {
		put_duty(ps, d, duty);
	}
	if (!d->pwm_on) {
		d->pwm_on = power_stage_enable(ps) == 0;
		if (!d->pwm_on) {
			/* Break input still active: fault instead of winding up. */
			motor_num_trip(d->num);
		}
	}
}

#if MOTOR_SPLIT
#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
/*
 * The used part of window \p src. Not a struct assignment: that is a byte-wise
 * memcpy() of the whole window (sized for FOC_DIV_MAX), from flash; measured
 * 6 us per PWM period at divider 2 on the C542 (docs/LOG.md, v7).
 */
MOTOR_HOT static void win_copy(struct foc_win *dst, const struct foc_win *src)
{
	unsigned int n = MIN(src->n, FOC_DIV_MAX);

	for (unsigned int k = 0U; k <= n; k++) {
		dst->i[k] = src->i[k];
		dst->tag[k] = src->tag[k];
	}
	dst->vbus = src->vbus;
	dst->seq = src->seq;
	dst->n = src->n;
	dst->faults = src->faults;
}

/* The slow path on window \p w: the next pair and the status. */
MOTOR_HOT static void slow_step(struct motor_data *d, const struct foc_win *w)
{
	struct status_buf *sb = &d->status;
	atomic_val_t ns = hot_get(&sb->n);
	struct foc_status *st = &sb->b[(ns + 1) & 1];
	const struct foc_cmd *cmd = &d->cmd.b[hot_get(&d->cmd.n) & 1];
	atomic_val_t np = hot_get(&d->pair.n);

	motor_num_slow(d->num, cmd, w, st, &d->pair.b[(np + 1) & 1]);
	atomic_inc(&d->pair.n);
	atomic_inc(&sb->n);
	trace_step(d, st);
}

/* Split cycle, deferred callback: the fast path; every control_div periods, pend the slow path. */
MOTOR_HOT static void on_sample_fast(const struct device *ps, const struct power_stage_sample *s,
				     struct motor_data *d)
{
	const struct foc_pair *p = &d->pair.b[hot_get(&d->pair.n) & 1];
	struct foc_fast_out o = motor_num_fast(d->num, s, p);

	if (o.done != 0U) {
		atomic_val_t n = hot_get(&d->win.n);

		win_copy(&d->win.b[(n + 1) & 1], motor_num_window(d->num));
		atomic_inc(&d->win.n);
		power_stage_pend_deferred(ps);
	}
	outputs(ps, d, s, o.on != 0U,
		&(struct motor_duty){.a = o.duty.a, .b = o.duty.b, .c = o.duty.c});
}
#else

/*
 * Split cycle, window callback: once per window, as if the controller ran at
 * f_PWM / control_div: one step on the window's samples (no fast path), its
 * pair to the driver, which takes it at the next window's end. May run past
 * the next peak: the driver's next period then starts late.
 */
MOTOR_HOT static void on_window(const struct device *ps, const struct power_stage_sample *s,
				unsigned int n, void *user)
{
	struct motor_data *d = user;

	if (n == 0U) {
		return;
	}

	struct status_buf *sb = &d->status;
	atomic_val_t ns = hot_get(&sb->n);
	struct foc_status *st = &sb->b[(ns + 1) & 1];
	const struct foc_cmd *cmd = &d->cmd.b[hot_get(&d->cmd.n) & 1];
	struct foc_pair q;

	motor_num_win(d->num, cmd, s, n, st, &q);
	atomic_inc(&sb->n);
	trace_step(d, st);
	if (q.on != 0U) {
		struct power_stage_pair pp;

		for (int k = 0; k < 2; k++) {
			pp.d[k][0] = q.d[k].a;
			pp.d[k][1] = q.d[k].b;
			pp.d[k][2] = q.d[k].c;
		}
		power_stage_set_pair(ps, &pp);
	}
	/* Off: 50 % from power_stage_disable(), or the excitation's pair. */
	outputs(ps, d, &s[n - 1U], q.on != 0U, NULL);
}
#endif
#endif

/* Per PWM cycle, in interrupt context: no kernel calls. */
MOTOR_HOT static void on_sample(const struct device *ps, const struct power_stage_sample *s,
				void *user)
{
	struct motor_data *d = user;

#if MOTOR_SPLIT && defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
	if (d->split) {
		on_sample_fast(ps, s, d);
		return;
	}
#endif

	struct status_buf *sb = &d->status;
	atomic_val_t n = hot_get(&sb->n);
	struct foc_status *st = &sb->b[(n + 1) & 1];
	const struct foc_cmd *cmd = &d->cmd.b[hot_get(&d->cmd.n) & 1];
	struct motor_duty duty;
	bool on = motor_num_cycle(d->num, s, cmd, st, &duty);

	atomic_inc(&sb->n);
	trace_step(d, st);
	outputs(ps, d, s, on, &duty);
}

#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
/* Split cycle: the slow path, in the deferred callback (no kernel calls). */
MOTOR_HOT static void on_deferred(const struct device *ps, void *user)
{
	struct motor_data *d = user;
	struct foc_win w;
	atomic_val_t n1, n2;

	ARG_UNUSED(ps);
	do {
		n1 = hot_get(&d->win.n);
		win_copy(&w, &d->win.b[n1 & 1]);
		n2 = hot_get(&d->win.n);
	} while ((unsigned long)n2 - (unsigned long)n1 >= 2U);
	slow_step(d, &w);
}
#endif

static void motor_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct motor_data *d = dev->data;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		uint32_t n = k_timer_status_sync(&d->timer);
		unsigned int faults;

		k_mutex_lock(&d->lock, K_FOREVER);
		status_read(&d->status, &d->st);

		/* Late: step once per elapsed period so the ramps keep their rate. */
		const struct foc_cmd *cmd = motor_num_step(d->num, &d->st, MAX(n, 1U), &faults);

		if (n > 1U) {
			d->late += n - 1U;
		}
		cmd_publish(&d->cmd, cmd);

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		bool ex_fault = atomic_cas(&d->ex_fault_new, 1, 0);
		unsigned int ex_faults = (unsigned int)atomic_get(&d->ex_faults);
#endif
		k_mutex_unlock(&d->lock);

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		if (ex_fault) {
			LOG_ERR("%s: excitation ended by fault 0x%x", dev->name, ex_faults);
		}
#endif

		if (faults != 0U) {
			LOG_ERR("%s: fault 0x%x%s%s%s%s%s%s%s", dev->name, faults,
				(faults & FOC_FAULT_OC) ? " over-current" : "",
				(faults & FOC_FAULT_OV) ? " over-voltage" : "",
				(faults & FOC_FAULT_UV) ? " under-voltage" : "",
				(faults & FOC_FAULT_EXT) ? " break" : "",
				(faults & FOC_FAULT_CFG) ? " config" : "",
				(faults & FOC_FAULT_HFI) ? " polarity" : "",
				(faults & FOC_FAULT_LATE) ? " late" : "");
		}
	}
}

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/* End an excitation; if one ran, wait until the interrupt has switched the outputs off. */
static void excite_off(struct motor_data *d)
{
	if (atomic_set(&d->ex_on, 0) == 0) {
		return;
	}
	for (int t = 0; t < 10 && *(volatile bool *)&d->pwm_on; t++) {
		k_msleep(1);
	}
}
#endif

/* Glue services for the numeric part (motor_num.h). */

struct motor_num *motor_num_of(const struct device *dev)
{
	const struct motor_config *cfg = dev->config;

	return cfg->num;
}

const struct motor_num_cfg *motor_num_cfg_of(const struct device *dev)
{
	const struct motor_config *cfg = dev->config;

	return cfg->num_cfg;
}

const struct device *motor_ps(const struct device *dev)
{
	const struct motor_config *cfg = dev->config;

	return cfg->ps;
}

void motor_lock(const struct device *dev)
{
	struct motor_data *d = dev->data;

	k_mutex_lock(&d->lock, K_FOREVER);
}

void motor_unlock(const struct device *dev)
{
	struct motor_data *d = dev->data;

	k_mutex_unlock(&d->lock);
}

const struct foc_status *motor_status_latest(const struct device *dev)
{
	struct motor_data *d = dev->data;

	return &d->st;
}

void motor_status_now(const struct device *dev, struct foc_status *st)
{
	struct motor_data *d = dev->data;

	status_read(&d->status, st);
}

uint32_t motor_late(const struct device *dev)
{
	struct motor_data *d = dev->data;

	return d->late;
}

bool motor_excite_on(const struct device *dev)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct motor_data *d = dev->data;

	return atomic_get(&d->ex_on) != 0;
#else
	ARG_UNUSED(dev);
	return false;
#endif
}

unsigned int motor_excite_faults(const struct device *dev)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct motor_data *d = dev->data;

	return (unsigned int)atomic_get(&d->ex_faults);
#else
	ARG_UNUSED(dev);
	return 0U;
#endif
}

void motor_excite_arm(const struct device *dev)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct motor_data *d = dev->data;

	atomic_set(&d->ex_faults, 0);
	atomic_set(&d->ex_fault_new, 0);
	atomic_set(&d->ex_on, 1);
#else
	ARG_UNUSED(dev);
#endif
}

/* motor.h functions without numbers. */

int motor_stop(const struct device *dev)
{
	struct motor_data *d = dev->data;

	k_mutex_lock(&d->lock, K_FOREVER);
	motor_num_stop(d->num);
	k_mutex_unlock(&d->lock);
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	excite_off(d);
#endif
	return 0;
}

int motor_excite_start(const struct device *dev, motor_excite_fn fn, void *user)
{
	return motor_excite_start_at(dev, fn, user, 0);
}

int motor_excite_stop(const struct device *dev)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct motor_data *d = dev->data;

	excite_off(d);
	return 0;
#else
	ARG_UNUSED(dev);
	return -ENOTSUP;
#endif
}

int motor_trace_start(const struct device *dev, unsigned int div)
{
#if defined(CONFIG_PMSM_MOTOR_TRACE)
	struct motor_data *d = dev->data;

	if (div == 0U) {
		return -EINVAL;
	}
	atomic_set(&d->tr_left, 0);
	d->tr_div = div;
	d->tr_cnt = div - 1U; /* First sample on the next cycle. */
	atomic_set(&d->tr_armed, 1);
	atomic_set(&d->tr_left, CONFIG_PMSM_MOTOR_TRACE_SAMPLES);
	return 0;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(div);
	return -ENOTSUP;
#endif
}

int motor_trace_read(const struct device *dev, const struct motor_trace_sample **s, size_t *n)
{
#if defined(CONFIG_PMSM_MOTOR_TRACE)
	struct motor_data *d = dev->data;

	if (!atomic_get(&d->tr_armed)) {
		return -ENODATA;
	}
	if (atomic_get(&d->tr_left) > 0) {
		return -EBUSY;
	}
	*s = d->tr;
	*n = CONFIG_PMSM_MOTOR_TRACE_SAMPLES;
	return 0;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(s);
	ARG_UNUSED(n);
	return -ENOTSUP;
#endif
}

static int motor_init(const struct device *dev)
{
	const struct motor_config *cfg = dev->config;
	struct motor_data *d = dev->data;

	if (!device_is_ready(cfg->ps)) {
		LOG_ERR("%s: power stage %s not ready", dev->name, cfg->ps->name);
		return -ENODEV;
	}

	d->num = cfg->num;
	motor_num_init(dev, &d->cmd.b[0]);
	atomic_set(&d->cmd.n, 0);
	d->status.b[0].state = FOC_STATE_STOP;
	atomic_set(&d->status.n, 0);
	d->st = d->status.b[0];
	k_mutex_init(&d->lock);

	power_stage_disable(cfg->ps);

	int ret = 0;

#if MOTOR_SPLIT
	d->split = power_stage_get_info(cfg->ps)->control_div > 1U;
#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
	if (d->split) {
		ret = power_stage_register_deferred(cfg->ps, on_deferred, d);
	}
#else
	d->win_mode = d->split;
	if (d->win_mode) {
		ret = power_stage_register_win_cb(cfg->ps, on_window, d);
	}
#endif
#endif
	if (ret == 0 && !MOTOR_WIN_ON(d)) {
		ret = power_stage_register_cb(cfg->ps, on_sample, d);
	}
	if (ret != 0) {
		LOG_ERR("%s: cannot register with %s (%d)", dev->name, cfg->ps->name, ret);
		return ret;
	}

	k_timer_init(&d->timer, NULL, NULL);
	k_timer_start(&d->timer, K_USEC(CONFIG_PMSM_MOTOR_PERIOD_US),
		      K_USEC(CONFIG_PMSM_MOTOR_PERIOD_US));

	k_tid_t tid = k_thread_create(&d->thread, cfg->stack, cfg->stack_size, motor_thread,
				      (void *)dev, NULL, NULL, CONFIG_PMSM_MOTOR_THREAD_PRIORITY,
				      K_FP_REGS, K_NO_WAIT);

	k_thread_name_set(tid, dev->name);
	return 0;
}

#define MOTOR_DEFINE(n)                                                                            \
	BUILD_ASSERT(DT_PROP(DT_INST_PHANDLE(n, power_stage), control_divider) == 1 ||             \
			     IS_ENABLED(CONFIG_PMSM_FOC_SPLIT),                                    \
		     "control-divider > 1 on the power stage needs CONFIG_PMSM_FOC_SPLIT=y");      \
	extern struct motor_num MOTOR_NUM_INST(n);                                                 \
	extern const struct motor_num_cfg MOTOR_NUM_CFG(n);                                        \
	K_KERNEL_STACK_DEFINE(motor_stack_##n, CONFIG_PMSM_MOTOR_THREAD_STACK_SIZE);               \
                                                                                                   \
	static const struct motor_config motor_config_##n = {                                      \
		.ps = DEVICE_DT_GET(DT_INST_PHANDLE(n, power_stage)),                              \
		.num = &MOTOR_NUM_INST(n),                                                         \
		.num_cfg = &MOTOR_NUM_CFG(n),                                                      \
		.stack = motor_stack_##n,                                                          \
		.stack_size = K_KERNEL_STACK_SIZEOF(motor_stack_##n),                              \
	};                                                                                         \
	static struct motor_data motor_data_##n;                                                   \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, motor_init, NULL, &motor_data_##n, &motor_config_##n,             \
			      POST_KERNEL, CONFIG_PMSM_MOTOR_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(MOTOR_DEFINE)
