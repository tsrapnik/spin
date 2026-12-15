/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device: foc_cycle in the power stage's per-cycle callback,
 * foc_seq in a motor thread, cmd/status exchanged via double buffers. See
 * include/pmsm/motor.h.
 */

#define DT_DRV_COMPAT pmsm_motor

#include <errno.h>
#include <math.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>

/* The per-PWM-cycle functions run from SRAM with CONFIG_PMSM_RAM_TEXT. */
#if defined(CONFIG_PMSM_RAM_TEXT)
#define HOT __ramfunc
#else
#define HOT
#endif

LOG_MODULE_REGISTER(pmsm_motor, CONFIG_PMSM_MOTOR_LOG_LEVEL);

BUILD_ASSERT(CONFIG_PMSM_MOTOR_INIT_PRIORITY > CONFIG_PMSM_POWER_STAGE_INIT_PRIORITY,
	     "motors must initialise after their power stages");
BUILD_ASSERT(((uint64_t)CONFIG_PMSM_MOTOR_PERIOD_US * CONFIG_SYS_CLOCK_TICKS_PER_SEC) % 1000000U ==
		     0U,
	     "CONFIG_PMSM_MOTOR_PERIOD_US must be a whole number of kernel ticks "
	     "(raise CONFIG_SYS_CLOCK_TICKS_PER_SEC)");

#define SEQ_TS (CONFIG_PMSM_MOTOR_PERIOD_US * 1e-6f)

/* rpm -> rad/s. */
#define RPM (6.28318530718f / 60.0f)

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

struct motor_config {
	const struct device *ps;
	struct foc_cycle_cfg cycle; /* Without the power-stage timing (ts, max_duty, delay). */
	struct foc_seq_cfg seq;
	float ex_bw_hz; /* Excitation current-loop bandwidth. */
	k_thread_stack_t *stack;
	size_t stack_size;
};

struct motor_data {
	/* Interrupt side. */
	struct foc_cycle cycle;
	bool pwm_on;
	float i_lsb, v_lsb; /* Power-stage counts, A and V; set at init. */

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
	 * Excitation. ex_fn, ex_user, ex_theta and ex_cur are written by the
	 * thread while ex_on is 0, then used by the interrupt while it is 1.
	 * The interrupt clears ex_on on a fault and sets ex_faults and
	 * ex_fault_new first.
	 */
	atomic_t ex_on;
	atomic_t ex_faults;
	atomic_t ex_fault_new;
	motor_excite_fn ex_fn;
	void *ex_user;
	float ex_theta;
	struct foc_current ex_cur;
	float ex_i_max, ex_i_trip, ex_vbus_min, ex_vbus_max;
#endif

	/* Thread side, guarded by lock (the API callers and the thread). */
	struct k_mutex lock;
	struct foc_seq seq;
	struct foc_status st; /* Latest status read by the thread. */
	uint32_t late;
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	/* Rotor-still check: the outputs were ever on, last went off at off_ms at off_speed. */
	bool was_on, ran;
	int64_t off_ms;
	float off_speed; /* Mechanical rad/s, magnitude. */
	/*
	 * PLL angle while on, for a mean speed at the stop: the latest (last),
	 * and anchors taken every SPEED_WIN_MS (new, and the one before, old).
	 * Restarted in each controller state (sp_state): the polarity flip at
	 * RUN entry turns the angle by pi.
	 */
	struct foc_pos sp_last, sp_new, sp_old;
	int64_t sp_t_last, sp_t_new, sp_t_old;
	enum foc_state sp_state;
#endif

	struct k_timer timer;
	struct k_thread thread;
};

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

static bool is_on(enum foc_state s)
{
	return s == FOC_STATE_ALIGN || s == FOC_STATE_IF || s == FOC_STATE_RUN ||
	       s == FOC_STATE_HF_LOCK || s == FOC_STATE_POLARITY;
}

/* Phase currents of \p s in A. */
static inline struct foc_abc sample_current(const struct motor_data *d,
					    const struct power_stage_sample *s)
{
	return (struct foc_abc){
		.a = (float)s->ia * d->i_lsb,
		.b = (float)s->ib * d->i_lsb,
		.c = (float)s->ic * d->i_lsb,
	};
}

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/*
 * Per PWM cycle while the controller is off: the excitation current loop.
 * Returns true if the outputs are to stay on. NaN-aware fault checks.
 */
HOT static bool excite_step(const struct device *ps, struct motor_data *d,
			    const struct power_stage_sample *s)
{
	if (atomic_get(&d->ex_on) == 0) {
		return false;
	}

	struct foc_abc i = sample_current(d, s);
	float vbus = (float)s->vbus * d->v_lsb;
	unsigned int f = 0U;

	if (!(fabsf(i.a) <= d->ex_i_trip && fabsf(i.b) <= d->ex_i_trip &&
	      fabsf(i.c) <= d->ex_i_trip)) {
		f |= FOC_FAULT_OC;
	}
	if (!(vbus <= d->ex_vbus_max)) {
		f |= FOC_FAULT_OV;
	}
	if (!(vbus >= d->ex_vbus_min)) {
		f |= FOC_FAULT_UV;
	}
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		f |= FOC_FAULT_EXT;
	}
	if (f == 0U) {
		float id = foc_sanitizef(d->ex_fn(d->ex_user), d->ex_i_max);
		struct foc_duty_q16 duty = foc_duty_q16(foc_current_step(
			&d->ex_cur, i, vbus, d->ex_theta, 0.0f, (struct foc_dq){.d = id, .q = 0.0f}));

		power_stage_set_duty(ps, duty.a, duty.b, duty.c);
		if (!d->pwm_on) {
			d->pwm_on = power_stage_enable(ps) == 0;
			if (!d->pwm_on) {
				f |= FOC_FAULT_EXT;
			}
		}
	}
	if (f != 0U) {
		atomic_set(&d->ex_faults, (atomic_val_t)f);
		atomic_set(&d->ex_fault_new, 1);
		atomic_set(&d->ex_on, 0);
		return false;
	}
	return true;
}
#endif

/* Per PWM cycle, in interrupt context: no kernel calls. */
HOT static void on_sample(const struct device *ps, const struct power_stage_sample *s, void *user)
{
	struct motor_data *d = user;
	struct status_buf *sb = &d->status;
	atomic_val_t n = atomic_get(&sb->n);
	struct foc_status *st = &sb->b[(n + 1) & 1];
	const struct foc_cmd *cmd = &d->cmd.b[atomic_get(&d->cmd.n) & 1];
	struct foc_abc i = sample_current(d, s);

	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_cycle_trip(&d->cycle, FOC_FAULT_EXT);
	}

	struct foc_abc duty = foc_cycle_step(&d->cycle, cmd, i, (float)s->vbus * d->v_lsb, st);

	atomic_inc(&sb->n);
#if defined(CONFIG_PMSM_MOTOR_TRACE)
	atomic_val_t left = atomic_get(&d->tr_left);

	if (left > 0 && ++d->tr_cnt >= d->tr_div) {
		d->tr_cnt = 0U;
		d->tr[CONFIG_PMSM_MOTOR_TRACE_SAMPLES - left] = (struct motor_trace_sample){
			.omega = st->omega,
			.omega_f = st->omega_f,
			.e_mag = st->e_mag,
			.id = st->i.d,
			.iq = st->i.q,
			.hf_eps = st->hf_eps,
			.hf_w = st->hf_w,
		};
		atomic_dec(&d->tr_left);
	}
#endif

	if (!is_on(st->state)) {
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		if (excite_step(ps, d, s)) {
			return;
		}
#endif
		/* Every cycle: also resets the duty after a hardware break. */
		power_stage_disable(ps);
		d->pwm_on = false;
		return;
	}
	struct foc_duty_q16 dq = foc_duty_q16(duty);

	power_stage_set_duty(ps, dq.a, dq.b, dq.c);
	if (!d->pwm_on) {
		d->pwm_on = power_stage_enable(ps) == 0;
		if (!d->pwm_on) {
			/* Break input still active: fault instead of winding up. */
			foc_cycle_trip(&d->cycle, FOC_FAULT_EXT);
		}
	}
}

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/*
 * Window of the mean speed at the stop, ms. At standstill under HFI the PLL
 * speed oscillates by tens of rpm with zero mean (bench: up to 39 rpm in
 * omega_f, while the angle moves less than 4 rpm over 50 ms); one sample of
 * it would make a still rotor look as if it coasts.
 */
#define SPEED_WIN_MS 50

/* Track the PLL angle while on; at the stop, the mean speed over the last 50..100 ms. */
static void still_track(struct motor_data *d, bool on)
{
	int64_t now = k_uptime_get();
	struct foc_pos p = {.turns = d->st.turns, .theta = d->st.theta};

	if (on) {
		if (!d->was_on || d->st.state != d->sp_state) {
			d->sp_new = d->sp_old = p;
			d->sp_t_new = d->sp_t_old = now;
			d->sp_state = d->st.state;
		} else if (now - d->sp_t_new >= SPEED_WIN_MS) {
			d->sp_old = d->sp_new;
			d->sp_t_old = d->sp_t_new;
			d->sp_new = p;
			d->sp_t_new = now;
		}
		d->sp_last = p;
		d->sp_t_last = now;
	} else if (d->was_on) {
		int64_t span = d->sp_t_last - d->sp_t_old;

		d->off_ms = now;
		/* On for under a period: no angle history, the filtered speed instead. */
		d->off_speed = (span > 0) ? fabsf(foc_pos_sub(d->sp_last, d->sp_old)) /
						    ((float)span * 1e-3f * (float)d->seq.pp)
					  : fabsf(d->st.omega_f / (float)d->seq.pp);
	}
	d->was_on = on;
	d->ran = d->ran || on;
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

		k_mutex_lock(&d->lock, K_FOREVER);
		status_read(&d->status, &d->st);

		enum foc_state prev = d->seq.state;
		const struct foc_cmd *cmd = NULL;

		/* Late: step once per elapsed period so the ramps keep their rate. */
		for (uint32_t k = 0; k < MAX(n, 1U); k++) {
			cmd = foc_seq_step(&d->seq, &d->st);
		}
		if (n > 1U) {
			d->late += n - 1U;
		}
		cmd_publish(&d->cmd, cmd);

		bool fault = d->seq.state == FOC_STATE_FAULT && prev != FOC_STATE_FAULT;
		unsigned int faults = d->seq.faults;

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		still_track(d, is_on(d->st.state));

		bool ex_fault = atomic_cas(&d->ex_fault_new, 1, 0);
		unsigned int ex_faults = (unsigned int)atomic_get(&d->ex_faults);
#endif
		k_mutex_unlock(&d->lock);

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		if (ex_fault) {
			LOG_ERR("%s: excitation ended by fault 0x%x", dev->name, ex_faults);
		}
#endif

		if (fault) {
			LOG_ERR("%s: fault 0x%x%s%s%s%s%s%s", dev->name, faults,
				(faults & FOC_FAULT_OC) ? " over-current" : "",
				(faults & FOC_FAULT_OV) ? " over-voltage" : "",
				(faults & FOC_FAULT_UV) ? " under-voltage" : "",
				(faults & FOC_FAULT_EXT) ? " break" : "",
				(faults & FOC_FAULT_CFG) ? " config" : "",
				(faults & FOC_FAULT_HFI) ? " polarity" : "");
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

static bool excite_running(struct motor_data *d)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	return atomic_get(&d->ex_on) != 0;
#else
	ARG_UNUSED(d);
	return false;
#endif
}

int motor_start(const struct device *dev, float speed)
{
	const struct motor_config *cfg = dev->config;
	struct motor_data *d = dev->data;
	struct foc_status st;
	int ret = 0;

	if (!isfinite(speed)) {
		return -EINVAL;
	}

	k_mutex_lock(&d->lock, K_FOREVER);
	status_read(&d->status, &st);
	if (d->seq.state == FOC_STATE_FAULT) {
		ret = -EIO;
	} else if (d->seq.run != 0U) {
		ret = -EALREADY;
	} else if (d->seq.state != FOC_STATE_STOP || st.state != FOC_STATE_STOP ||
		   excite_running(d)) {
		ret = -EBUSY;
	} else {
		ret = power_stage_calibrate_offsets(cfg->ps);
		if (ret == 0) {
			foc_seq_start(&d->seq, speed);
		} else {
			LOG_ERR("%s: offset calibration failed (%d)", dev->name, ret);
		}
	}
	k_mutex_unlock(&d->lock);
	return ret;
}

int motor_stop(const struct device *dev)
{
	struct motor_data *d = dev->data;

	k_mutex_lock(&d->lock, K_FOREVER);
	foc_seq_stop(&d->seq);
	k_mutex_unlock(&d->lock);
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	excite_off(d);
#endif
	return 0;
}

int motor_set_speed(const struct device *dev, float speed)
{
	struct motor_data *d = dev->data;

	if (!isfinite(speed)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	foc_seq_set_speed(&d->seq, speed);
	k_mutex_unlock(&d->lock);
	return 0;
}

int motor_set_position(const struct device *dev, float position, float speed)
{
	struct motor_data *d = dev->data;
	int ret = 0;

	if (!isfinite(position) || isnan(speed)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	if (!foc_seq_has_position(&d->seq)) {
		ret = -ENOTSUP;
	} else if (d->seq.run == 0U || d->seq.state == FOC_STATE_FAULT) {
		ret = -EAGAIN;
	} else {
		(void)foc_seq_set_position(&d->seq, position, speed);
	}
	k_mutex_unlock(&d->lock);
	return ret;
}

int motor_set_torque(const struct device *dev, float torque)
{
	const struct motor_config *cfg = dev->config;
	struct motor_data *d = dev->data;
	float kt = foc_torque_constant(cfg->seq.psi, cfg->seq.pole_pairs);
	int ret = 0;

	if (!isfinite(torque)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	if (!foc_seq_has_position(&d->seq)) {
		ret = -ENOTSUP;
	} else if (d->seq.run == 0U || d->seq.state == FOC_STATE_FAULT) {
		ret = -EAGAIN;
	} else {
		/* kt > 0: the binding requires the flux linkage and pole pairs. */
		(void)foc_seq_set_current(&d->seq, torque / kt);
	}
	k_mutex_unlock(&d->lock);
	return ret;
}

int motor_set_speed_filter(const struct device *dev, float hz)
{
	struct motor_data *d = dev->data;
	int ret = 0;

	if (!(hz >= 0.0f && hz <= FLT_MAX)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	if (!foc_seq_has_position(&d->seq)) {
		ret = -ENOTSUP;
	} else {
		foc_seq_set_speed_filter(&d->seq, hz);
	}
	k_mutex_unlock(&d->lock);
	return ret;
}

int motor_set_observer(const struct device *dev, float hz)
{
	struct motor_data *d = dev->data;
	int ret = 0;

	if (!(hz >= 0.0f && hz <= FLT_MAX)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	if (!foc_seq_has_position(&d->seq)) {
		ret = -ENOTSUP;
	} else {
		foc_seq_set_observer(&d->seq, hz);
	}
	k_mutex_unlock(&d->lock);
	return ret;
}

int motor_set_observer_loop(const struct device *dev, float hz)
{
	struct motor_data *d = dev->data;
	int ret = 0;

	if (!(hz >= 0.0f && hz <= FLT_MAX)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	if (!foc_seq_has_position(&d->seq)) {
		ret = -ENOTSUP;
	} else {
		foc_seq_set_observer_feedback(&d->seq, hz);
	}
	k_mutex_unlock(&d->lock);
	return ret;
}

int motor_set_gains(const struct device *dev, float speed_hz, float position_hz)
{
	struct motor_data *d = dev->data;

	if (!(speed_hz > 0.0f && speed_hz <= 1000.0f && position_hz >= 0.0f &&
	      position_hz <= speed_hz)) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	foc_seq_set_gains(&d->seq, speed_hz, (position_hz > 0.0f) ? position_hz : 0.8f * speed_hz);
	k_mutex_unlock(&d->lock);
	return 0;
}

int motor_align_detent(const struct device *dev, float sweep, float speed, float *corr)
{
	const struct motor_config *cfg = dev->config;
	struct motor_data *d = dev->data;
	struct foc_harm h[FOC_SEQ_MECH_MAX];
	bool any = false;
	float p0;
	int ret = 0;

	if (!(sweep > 0.0f && sweep <= FOC_2PI_F && speed > 0.0f && speed <= 3.2f)) {
		return -EINVAL;
	}
	for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
		h[k] = cfg->seq.detent_m[k];
		any = any || h[k].n != 0U;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	if (!foc_seq_has_position(&d->seq)) {
		ret = -ENOTSUP;
	} else if (!any) {
		ret = -ENODATA;
	} else if (d->seq.run == 0U || d->seq.state != FOC_STATE_RUN) {
		ret = -EAGAIN;
	}
	p0 = d->seq.pos;
	k_mutex_unlock(&d->lock);
	if (ret != 0) {
		return ret;
	}

	/* Start a little behind, so the sweep begins at constant speed. */
	int t_ms = (int)(1000.0f * sweep / speed);
	float back = 3.0f * (FOC_PI_F / 180.0f);

	(void)motor_set_position(dev, p0 - back, speed);
	k_msleep((int)(1000.0f * back / speed) + 300);
	k_mutex_lock(&d->lock, K_FOREVER);
	foc_seq_mech_align_start(&d->seq, h);
	k_mutex_unlock(&d->lock);
	(void)motor_set_speed(dev, speed);
	k_msleep(t_ms);
	(void)motor_set_speed(dev, -speed);
	k_msleep(t_ms + 300);
	k_mutex_lock(&d->lock, K_FOREVER);
	ret = foc_seq_mech_align_stop(&d->seq, corr);
	k_mutex_unlock(&d->lock);
	/* Back to the start (from back + 0.3 s of the sweep behind it). */
	(void)motor_set_position(dev, p0, speed);
	k_msleep((int)(1000.0f * back / speed) + 600);
	return (ret >= 0) ? ret : -EIO;
}

int motor_get_status(const struct device *dev, struct motor_status *st)
{
	struct motor_data *d = dev->data;

	k_mutex_lock(&d->lock, K_FOREVER);
	*st = (struct motor_status){
		.state = d->seq.state,
		.faults = (d->seq.state == FOC_STATE_FAULT) ? d->seq.faults : 0U,
		.speed = is_on(d->st.state) ? d->st.omega_f / d->seq.pp : 0.0f,
		.speed_pll = is_on(d->st.state) ? d->st.omega / d->seq.pp : 0.0f,
		.speed_ref = d->seq.w_ref,
		.speed_target = d->seq.target,
		.i = d->st.i,
		.v = d->st.v,
		.vbus = d->st.vbus,
		.emf = d->st.e_mag,
		.late = d->late,
		.hfi = d->seq.hfi != 0U,
		.hfi_level = is_on(d->st.state) ? d->st.hf_level : 0.0f,
		.hfi_weight = is_on(d->st.state) ? d->st.hf_w : 0.0f,
		.pol_ratio = d->seq.pol_ratio,
		.pol_flipped = d->seq.pol_flipped != 0U,
		.position_loop = foc_seq_has_position(&d->seq),
		.position_mode = d->seq.mode == FOC_SEQ_POSITION,
		.torque_mode = d->seq.mode == FOC_SEQ_CURRENT,
		.position = (d->seq.origin_set != 0U) ? d->seq.pos : 0.0f,
		.position_speed = (d->seq.origin_set != 0U) ? d->seq.w_meas : 0.0f,
		.observer_speed = (d->seq.origin_set != 0U) ? d->seq.w_obs : 0.0f,
		.position_ref = (d->seq.origin_set != 0U) ? d->seq.pos_ref : 0.0f,
		.position_target = d->seq.pos_target,
		.excite = excite_running(d),
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		.excite_faults = (unsigned int)atomic_get(&d->ex_faults),
		.excite_axis = d->ex_theta,
#endif
	};
	k_mutex_unlock(&d->lock);
	return 0;
}

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/* The rotor is taken as still, see motor_excite_start(). Called with the lock held. */
static bool rotor_still(const struct motor_data *d)
{
	if (!d->ran || d->off_speed <= CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM * RPM) {
		return true;
	}
	return k_uptime_get() - d->off_ms >= CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS;
}
#endif

int motor_excite_start(const struct device *dev, motor_excite_fn fn, void *user)
{
	return motor_excite_start_at(dev, fn, user, 0.0f);
}

int motor_excite_start_at(const struct device *dev, motor_excite_fn fn, void *user, float offset)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	const struct motor_config *cfg = dev->config;
	struct motor_data *d = dev->data;
	struct foc_status st;
	int ret;

	if (fn == NULL || !isfinite(offset)) {
		return -EINVAL;
	}

	k_mutex_lock(&d->lock, K_FOREVER);
	status_read(&d->status, &st);
	if (atomic_get(&d->ex_on) != 0) {
		ret = -EALREADY;
	} else if (d->seq.state == FOC_STATE_FAULT) {
		ret = -EIO;
	} else if (d->seq.run != 0U || d->seq.state != FOC_STATE_STOP ||
		   st.state != FOC_STATE_STOP) {
		ret = -EBUSY;
	} else if (!rotor_still(d)) {
		ret = -EAGAIN;
	} else {
		ret = power_stage_calibrate_offsets(cfg->ps);
		if (ret == 0) {
			d->ex_fn = fn;
			d->ex_user = user;
			/* Frozen PLL angle in STOP: the last d-axis estimate (0 at boot). */
			d->ex_theta = foc_wrap_pi(st.theta + foc_wrap_pi(offset));
			foc_current_reset(&d->ex_cur);
			atomic_set(&d->ex_faults, 0);
			atomic_set(&d->ex_fault_new, 0);
			atomic_set(&d->ex_on, 1);
		} else {
			LOG_ERR("%s: offset calibration failed (%d)", dev->name, ret);
		}
	}
	k_mutex_unlock(&d->lock);
	return ret;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(fn);
	ARG_UNUSED(user);
	ARG_UNUSED(offset);
	return -ENOTSUP;
#endif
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

float motor_cycle_period(const struct device *dev)
{
	const struct motor_config *cfg = dev->config;

	return (float)power_stage_get_info(cfg->ps)->ts_ns * 1e-9f;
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

	const struct power_stage_info *info = power_stage_get_info(cfg->ps);
	struct foc_cycle_cfg cc = cfg->cycle;
	struct foc_seq_cfg sc = cfg->seq;

	cc.ts = (float)info->ts_ns * 1e-9f;
	cc.max_duty = foc_duty_from_q16(info->max_duty);
	cc.t_adv = FOC_ADVANCE_PERIODS * cc.ts;
	cc.delay = info->duty_delay;
	sc.ts = SEQ_TS;

	d->i_lsb = (float)info->current_lsb_ua * 1e-6f;
	d->v_lsb = (float)info->vbus_lsb_uv * 1e-6f;
	foc_cycle_init(&d->cycle, &cc);
	foc_seq_init(&d->seq, &sc);
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	foc_current_init(&d->ex_cur, foc_gains_current(cc.rs, cc.ls, cfg->ex_bw_hz), cc.ts,
			 cc.max_duty, cc.t_adv);
	d->ex_i_max = sc.i_max;
	d->ex_i_trip = cc.i_trip;
	d->ex_vbus_min = cc.vbus_min;
	d->ex_vbus_max = cc.vbus_max;
#endif
	d->cmd.b[0] = d->seq.cmd;
	atomic_set(&d->cmd.n, 0);
	d->status.b[0].state = FOC_STATE_STOP;
	atomic_set(&d->status.n, 0);
	d->st = d->status.b[0];
	k_mutex_init(&d->lock);

	power_stage_disable(cfg->ps);
	int ret = power_stage_register_cb(cfg->ps, on_sample, d);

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

/* PLL and forced-speed limit: twice the top speed, electrical rad/s. */
#define W_MAX_ELEC(n) (2.0f * DT_INST_PROP(n, pole_pairs) * DT_INST_PROP(n, max_speed_rpm) * RPM)

/* zero-speed = "hfi" (enum index 1). */
#define IS_HFI(n) (DT_INST_ENUM_IDX(n, zero_speed) == 1)
/* Position-loop gain in Hz: the property, or 0.8 of the speed bandwidth (bench, LOG.md P4.2). */
#define POS_BW_HZ(n)                                                                               \
	((DT_INST_PROP(n, position_bandwidth_hz) > 0)                                              \
		 ? (float)DT_INST_PROP(n, position_bandwidth_hz)                                   \
		 : 0.8f * (float)DT_INST_PROP(n, speed_bandwidth_hz))
#define LD_NH(n)        ((int64_t)DT_INST_PROP(n, d_inductance_nano_henries))
#define LQ_NH(n)        ((int64_t)DT_INST_PROP(n, q_inductance_nano_henries))
/* |k_s| in [FOC_HFI_KS_MIN, FOC_HFI_KS_MAX] = [1 %, 90 %], in integers. */
#define KS_ABS_X1000(n) ((LQ_NH(n) > LD_NH(n) ? LQ_NH(n) - LD_NH(n) : LD_NH(n) - LQ_NH(n)) * 1000)
/* rpm -> rad/s electrical. */
/* <order a b> triplets of an optional array property, scaled to SI; absent: zeros. */
#define HARM_AT(inst, prop, i0, i1, i2, sc)                                                        \
	COND_CODE_1(DT_INST_PROP_HAS_IDX(inst, prop, i2),                                          \
		    ({.n = DT_INST_PROP_BY_IDX(inst, prop, i0),                                    \
		      .a = DT_INST_PROP_BY_IDX(inst, prop, i1) * (sc),                             \
		      .b = DT_INST_PROP_BY_IDX(inst, prop, i2) * (sc)}),                           \
		    ({0}))
#define MDEG (1e-3f * (FOC_PI_F / 180.0f))
#define HFI_MAP(n)                                                                                 \
	{HARM_AT(n, hfi_angle_harmonics, 0, 1, 2, MDEG),                                           \
	 HARM_AT(n, hfi_angle_harmonics, 3, 4, 5, MDEG),                                           \
	 HARM_AT(n, hfi_angle_harmonics, 6, 7, 8, MDEG),                                           \
	 HARM_AT(n, hfi_angle_harmonics, 9, 10, 11, MDEG)}
#define DETENT_FF(n)                                                                               \
	{HARM_AT(n, detent_feedforward, 0, 1, 2, 1e-6f),                                           \
	 HARM_AT(n, detent_feedforward, 3, 4, 5, 1e-6f),                                           \
	 HARM_AT(n, detent_feedforward, 6, 7, 8, 1e-6f),                                           \
	 HARM_AT(n, detent_feedforward, 9, 10, 11, 1e-6f),                                         \
	 HARM_AT(n, detent_feedforward, 12, 13, 14, 1e-6f),                                        \
	 HARM_AT(n, detent_feedforward, 15, 16, 17, 1e-6f),                                        \
	 HARM_AT(n, detent_feedforward, 18, 19, 20, 1e-6f),                                        \
	 HARM_AT(n, detent_feedforward, 21, 22, 23, 1e-6f)}
#define DETENT_FF_MECH(n)                                                                          \
	{HARM_AT(n, detent_feedforward_mech, 0, 1, 2, 1e-6f),                                      \
	 HARM_AT(n, detent_feedforward_mech, 3, 4, 5, 1e-6f),                                      \
	 HARM_AT(n, detent_feedforward_mech, 6, 7, 8, 1e-6f),                                      \
	 HARM_AT(n, detent_feedforward_mech, 9, 10, 11, 1e-6f),                                    \
	 HARM_AT(n, detent_feedforward_mech, 12, 13, 14, 1e-6f),                                   \
	 HARM_AT(n, detent_feedforward_mech, 15, 16, 17, 1e-6f),                                   \
	 HARM_AT(n, detent_feedforward_mech, 18, 19, 20, 1e-6f),                                   \
	 HARM_AT(n, detent_feedforward_mech, 21, 22, 23, 1e-6f)}

#define RPM_ELEC(n, prop) (DT_INST_PROP(n, prop) * DT_INST_PROP(n, pole_pairs) * RPM)

#define HFI_ASSERTS(n)                                                                             \
	BUILD_ASSERT(!IS_HFI(n) || (LD_NH(n) > 0 && LQ_NH(n) > 0),                                 \
		     "zero-speed = \"hfi\" needs d- and q-inductance-nano-henries");               \
	BUILD_ASSERT(!IS_HFI(n) || (KS_ABS_X1000(n) >= 10 * (LD_NH(n) + LQ_NH(n)) &&               \
				    KS_ABS_X1000(n) <= 900 * (LD_NH(n) + LQ_NH(n))),               \
		     "zero-speed = \"hfi\": saliency |Lq - Ld| / (Lq + Ld) must be 1..90 %");      \
	BUILD_ASSERT(!IS_HFI(n) || (DT_INST_PROP(n, hfi_voltage_millivolts) > 0 &&                 \
				    4 * DT_INST_PROP(n, hfi_voltage_millivolts) <=                 \
					    DT_INST_PROP(n, vbus_min_millivolts)),                 \
		     "hfi-voltage must be > 0 and at most vbus-min / 4");                          \
	BUILD_ASSERT(                                                                              \
		!IS_HFI(n) ||                                                                      \
			(DT_INST_PROP(n, hfi_blend_low_rpm) <                                      \
				 DT_INST_PROP(n, hfi_blend_high_rpm) &&                            \
			 DT_INST_PROP(n, hfi_blend_high_rpm) <= DT_INST_PROP(n, hfi_off_rpm) &&    \
			 DT_INST_PROP(n, hfi_off_rpm) < DT_INST_PROP(n, max_speed_rpm)),           \
		"need hfi-blend-low < hfi-blend-high <= hfi-off < max-speed");                     \
	BUILD_ASSERT(!IS_HFI(n) || (DT_INST_PROP(n, polarity_current_milliamps) > 0 &&             \
				    DT_INST_PROP(n, polarity_current_milliamps) <                  \
					    DT_INST_PROP(n, trip_current_milliamps)),              \
		     "polarity-current must be > 0 and below trip-current");                       \
	BUILD_ASSERT(!IS_HFI(n) || (DT_INST_PROP(n, hf_lock_time_ms) > 0 &&                        \
				    DT_INST_PROP(n, polarity_window_ms) > 0),                      \
		     "hf-lock-time and polarity-window must be > 0")

#define MOTOR_DEFINE(n)                                                                            \
	BUILD_ASSERT(DT_INST_PROP(n, position_bandwidth_hz) >= 0 &&                                \
			     DT_INST_PROP(n, position_bandwidth_hz) <=                             \
				     DT_INST_PROP(n, speed_bandwidth_hz),                          \
		     "position-bandwidth-hz must be in 0..speed-bandwidth-hz");                    \
	BUILD_ASSERT(DT_INST_PROP(n, speed_mode_lag_degrees) >= 0,                                 \
		     "speed-mode-lag-degrees must be >= 0");                                       \
	BUILD_ASSERT(DT_INST_PROP(n, pole_pairs) > 0, "pole-pairs must be > 0");                   \
	BUILD_ASSERT(DT_INST_PROP(n, excite_bandwidth_hz) > 0, "excite-bandwidth-hz must be > 0"); \
	BUILD_ASSERT(DT_INST_PROP(n, trip_current_milliamps) >                                     \
				     DT_INST_PROP(n, max_current_milliamps) &&                     \
			     DT_INST_PROP(n, trip_current_milliamps) >                             \
				     DT_INST_PROP(n, start_current_milliamps),                     \
		     "trip-current must exceed max-current and start-current");                    \
	BUILD_ASSERT(DT_INST_PROP(n, vbus_max_millivolts) > DT_INST_PROP(n, vbus_min_millivolts),  \
		     "vbus-max must exceed vbus-min");                                             \
	BUILD_ASSERT(DT_INST_PROP(n, handover_speed_rpm) < DT_INST_PROP(n, max_speed_rpm),         \
		     "handover-speed must be below max-speed");                                    \
	HFI_ASSERTS(n);                                                                            \
	BUILD_ASSERT(DT_INST_PROP_LEN_OR(n, hfi_angle_harmonics, 0) % 3 == 0 &&                    \
			     DT_INST_PROP_LEN_OR(n, hfi_angle_harmonics, 0) <=                     \
				     3 * FOC_HFI_MAP_MAX,                                          \
		     "hfi-angle-harmonics: up to 4 <order a b> triplets");                         \
	BUILD_ASSERT(DT_INST_PROP_LEN_OR(n, detent_feedforward, 0) % 3 == 0 &&                     \
			     DT_INST_PROP_LEN_OR(n, detent_feedforward, 0) <= 3 * FOC_HARM_MAX,    \
		     "detent-feedforward: up to 8 <order a b> triplets");                          \
	BUILD_ASSERT(DT_INST_PROP_LEN_OR(n, detent_feedforward_mech, 0) % 3 == 0 &&                \
			     DT_INST_PROP_LEN_OR(n, detent_feedforward_mech, 0) <=                 \
				     3 * FOC_SEQ_MECH_MAX,                                         \
		     "detent-feedforward-mech: up to 8 <order a b> triplets");                     \
                                                                                                   \
	K_KERNEL_STACK_DEFINE(motor_stack_##n, CONFIG_PMSM_MOTOR_THREAD_STACK_SIZE);               \
                                                                                                   \
	static const struct motor_config motor_config_##n = {                                      \
		.ps = DEVICE_DT_GET(DT_INST_PHANDLE(n, power_stage)),                              \
		.cycle =                                                                           \
			{                                                                          \
				.rs = DT_INST_PROP(n, resistance_micro_ohms) * 1e-6f,              \
				.ls = DT_INST_PROP(n, inductance_nano_henries) * 1e-9f,            \
				.bw_current_hz = DT_INST_PROP(n, current_bandwidth_hz),            \
				.bw_obs_hz = DT_INST_PROP(n, observer_bandwidth_hz),               \
				.bw_pll_hz = DT_INST_PROP(n, pll_bandwidth_hz),                    \
				.bw_omega_hz = DT_INST_PROP(n, speed_filter_hz),                   \
				.omega_avg_angle = DT_INST_PROP(n, speed_average_degrees) *        \
						   (FOC_PI_F / 180.0f),                            \
				.w_max = W_MAX_ELEC(n),                                            \
				.e_min = DT_INST_PROP(n, emf_min_millivolts) * 1e-3f,              \
				.i_trip = DT_INST_PROP(n, trip_current_milliamps) * 1e-3f,         \
				.vbus_min = DT_INST_PROP(n, vbus_min_millivolts) * 1e-3f,          \
				.vbus_max = DT_INST_PROP(n, vbus_max_millivolts) * 1e-3f,          \
				.hfi_vh = IS_HFI(n) ? DT_INST_PROP(n, hfi_voltage_millivolts) *    \
							      1e-3f                                \
						    : 0.0f,                                        \
				.hfi_ks = IS_HFI(n) ? (float)(LQ_NH(n) - LD_NH(n)) /               \
							      (float)(LQ_NH(n) + LD_NH(n))         \
						    : 0.0f,                                        \
				.hfi_w_lo = RPM_ELEC(n, hfi_blend_low_rpm),                        \
				.hfi_w_hi = RPM_ELEC(n, hfi_blend_high_rpm),                       \
				.hfi_w_off = RPM_ELEC(n, hfi_off_rpm),                             \
				.hfi_t_fade = DT_INST_PROP(n, hfi_fade_ms) * 1e-3f,                \
				.hfi_psi = DT_INST_PROP(n, flux_linkage_micro_webers) * 1e-6f,     \
				.hfi_k_cross =                                                     \
					DT_INST_PROP(n,                                            \
						     hfi_cross_saturation_millidegrees_per_amp) *  \
					MDEG,                                                      \
				.hfi_offset =                                                      \
					DT_INST_PROP(n, hfi_angle_offset_millidegrees) * MDEG,     \
				.hfi_map = HFI_MAP(n),                                             \
			},                                                                         \
		.seq =                                                                             \
			{                                                                          \
				.pole_pairs = DT_INST_PROP(n, pole_pairs),                         \
				.j = DT_INST_PROP(n, inertia_nano_kg_m2) * 1e-9f,                  \
				.psi = DT_INST_PROP(n, flux_linkage_micro_webers) * 1e-6f,         \
				.bw_speed_hz = DT_INST_PROP(n, speed_bandwidth_hz),                \
				.i_max = DT_INST_PROP(n, max_current_milliamps) * 1e-3f,           \
				.i_start = DT_INST_PROP(n, start_current_milliamps) * 1e-3f,       \
				.t_align = DT_INST_PROP(n, align_time_ms) * 1e-3f,                 \
				.accel_start =                                                     \
					DT_INST_PROP(n, start_acceleration_rpm_per_s) * RPM,       \
				.w_handover = DT_INST_PROP(n, handover_speed_rpm) * RPM,           \
				.accel = DT_INST_PROP(n, acceleration_rpm_per_s) * RPM,            \
				.w_max = DT_INST_PROP(n, max_speed_rpm) * RPM,                     \
				.hfi = IS_HFI(n) ? 1U : 0U,                                        \
				.t_lock = DT_INST_PROP(n, hf_lock_time_ms) * 1e-3f,                \
				.i_pol = DT_INST_PROP(n, polarity_current_milliamps) * 1e-3f,      \
				.t_pol_ramp = DT_INST_PROP(n, polarity_ramp_ms) * 1e-3f,           \
				.t_pol_meas = DT_INST_PROP(n, polarity_window_ms) * 1e-3f,         \
				.bw_pos_hz = POS_BW_HZ(n),                                         \
				.bw_wfb_hz = DT_INST_PROP(n, position_speed_filter_hz),            \
				.bw_obs_hz = DT_INST_PROP(n, speed_observer_hz),                   \
				.bw_obs_loop_hz = DT_INST_PROP(n, speed_loop_observer_hz),         \
				.lag = DT_INST_PROP(n, speed_mode_lag_degrees) *                   \
				       (FOC_PI_F / 180.0f),                                        \
				.detent = DETENT_FF(n),                                            \
				.detent_m = DETENT_FF_MECH(n),                                     \
			},                                                                         \
		.ex_bw_hz = DT_INST_PROP(n, excite_bandwidth_hz),                                  \
		.stack = motor_stack_##n,                                                          \
		.stack_size = K_KERNEL_STACK_SIZEOF(motor_stack_##n),                              \
	};                                                                                         \
	static struct motor_data motor_data_##n;                                                   \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, motor_init, NULL, &motor_data_##n, &motor_config_##n,             \
			      POST_KERNEL, CONFIG_PMSM_MOTOR_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(MOTOR_DEFINE)
