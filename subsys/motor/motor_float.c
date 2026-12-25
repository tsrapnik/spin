/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device, numeric part of the float build (CONFIG_PMSM_FOC_FLOAT):
 * devicetree values in SI units, foc_cycle and foc_seq (pmsm/foc.h), the
 * per-cycle sample conversion, the excitation current loop, the rotor-still
 * check and the motor.h functions with numeric arguments. The kernel glue is
 * in motor.c; the interface between them in motor_num.h.
 */

#define DT_DRV_COMPAT pmsm_motor

#include <errno.h>
#include <math.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>

#include "motor_num.h"

LOG_MODULE_DECLARE(pmsm_motor, CONFIG_PMSM_MOTOR_LOG_LEVEL);

#define SEQ_TS (CONFIG_PMSM_MOTOR_PERIOD_US * 1e-6f)

/* rpm -> rad/s. */
#define RPM (6.28318530718f / 60.0f)

/* Devicetree values in SI units. */
struct motor_num_cfg {
	struct foc_cycle_cfg cycle; /* Without the power-stage timing (ts, max_duty, delay). */
	struct foc_seq_cfg seq;
	float ex_bw_hz; /* Excitation current-loop bandwidth. */
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	struct motor_temp_dt temp;
#endif
};

struct motor_num {
	const struct motor_num_cfg *cfg;

	/* Interrupt side. */
	struct foc_cycle cycle; /* With a split cycle, used by the slow path. */
#if MOTOR_SPLIT && defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
	struct foc_fast fast; /* Split cycle: the fast path's state. */
#endif
	float i_lsb, v_lsb; /* Power-stage counts, A and V; set at init. */

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	/* Excitation: written by the thread while it is off, used by the interrupt while on. */
	motor_excite_fn ex_fn;
	void *ex_user;
	float ex_theta;
	struct foc_current ex_cur;
	float ex_i_max, ex_i_trip, ex_vbus_min, ex_vbus_max;
#endif

	/* Thread side, guarded by the device lock. */
	struct foc_speed speed;
	struct foc_seq seq;
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	struct foc_temp temp;
#endif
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
};

/* Phase currents of \p s in A. */
static ALWAYS_INLINE struct foc_abc sample_current(const struct motor_num *m,
						   const struct power_stage_sample *s)
{
	return (struct foc_abc){
		.a = (float)s->ia * m->i_lsb,
		.b = (float)s->ib * m->i_lsb,
		.c = (float)s->ic * m->i_lsb,
	};
}

/* In SRAM like its callers: GCC at -Os may emit it out of line. */
MOTOR_HOT static struct motor_duty to_duty(struct foc_abc d)
{
	struct foc_duty_q16 q = foc_duty_q16(d);

	return (struct motor_duty){.a = q.a, .b = q.b, .c = q.c};
}

MOTOR_HOT bool motor_num_cycle(struct motor_num *m, const struct power_stage_sample *s,
			       const struct foc_cmd *cmd, struct foc_status *st,
			       struct motor_duty *duty)
{
	struct foc_abc i = sample_current(m, s);

	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_cycle_trip(&m->cycle, FOC_FAULT_EXT);
	}

	struct foc_abc d = foc_cycle_step(&m->cycle, cmd, i, (float)s->vbus * m->v_lsb, st);

	if (!motor_state_on(st->state)) {
		return false;
	}
	*duty = to_duty(d);
	return true;
}

#if MOTOR_SPLIT
#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
MOTOR_HOT struct foc_fast_out
motor_num_fast(struct motor_num *m, const struct power_stage_sample *s, const struct foc_pair *p)
{
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_fast_trip(&m->fast, FOC_FAULT_EXT);
	}
	return foc_cycle_fast(&m->fast, p, sample_current(m, s), (float)s->vbus * m->v_lsb);
}

#endif

MOTOR_HOT void motor_num_win(struct motor_num *m, const struct foc_cmd *cmd,
			     const struct power_stage_sample *s, unsigned int n,
			     struct foc_status *st, struct foc_pair *p)
{
	struct foc_abc i[FOC_DIV_MAX];
	unsigned int fl = 0U;

	n = MIN(n, FOC_DIV_MAX);
	for (unsigned int k = 0U; k < n; k++) {
		i[k] = sample_current(m, &s[k]);
		fl |= s[k].flags;
	}
	if ((fl & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_cycle_trip(&m->cycle, FOC_FAULT_EXT);
	}
	foc_cycle_win(&m->cycle, cmd, i, n, ((s[0].flags & POWER_STAGE_FLAG_SET_B) != 0U) ? 1U : 0U,
		      (float)s[n - 1U].vbus * m->v_lsb, st, p);
}

#if defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
MOTOR_HOT const struct foc_win *motor_num_window(const struct motor_num *m)
{
	return &m->fast.win;
}

MOTOR_HOT void motor_num_slow(struct motor_num *m, const struct foc_cmd *cmd,
			      const struct foc_win *w, struct foc_status *st, struct foc_pair *p)
{
	foc_cycle_slow(&m->cycle, cmd, w, st, p);
}
#endif

#endif

MOTOR_HOT void motor_num_trip(struct motor_num *m)
{
#if MOTOR_SPLIT && defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
	if (m->cycle.div > 1U) {
		foc_fast_trip(&m->fast, FOC_FAULT_EXT);
		return;
	}
#endif
	foc_cycle_trip(&m->cycle, FOC_FAULT_EXT);
}

MOTOR_HOT void motor_num_trace(const struct foc_status *st, struct motor_trace_sample *t)
{
	*t = (struct motor_trace_sample){
		.omega = st->omega,
		.omega_f = st->omega_f,
		.e_mag = st->e_mag,
		.id = st->i.d,
		.iq = st->i.q,
		.hf_eps = st->hf_eps,
		.hf_w = st->hf_w,
	};
}

/* NaN-aware fault checks. */
MOTOR_HOT unsigned int motor_num_excite(struct motor_num *m, const struct power_stage_sample *s,
					struct motor_duty *duty)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct foc_abc i = sample_current(m, s);
	float vbus = (float)s->vbus * m->v_lsb;
	unsigned int f = 0U;

	if (!(fabsf(i.a) <= m->ex_i_trip && fabsf(i.b) <= m->ex_i_trip &&
	      fabsf(i.c) <= m->ex_i_trip)) {
		f |= FOC_FAULT_OC;
	}
	if (!(vbus <= m->ex_vbus_max)) {
		f |= FOC_FAULT_OV;
	}
	if (!(vbus >= m->ex_vbus_min)) {
		f |= FOC_FAULT_UV;
	}
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		f |= FOC_FAULT_EXT;
	}
	if (f == 0U) {
		float id = foc_sanitizef(m->ex_fn(m->ex_user), m->ex_i_max);

		*duty = to_duty(foc_current_step(&m->ex_cur, i, vbus, m->ex_theta, 0.0f,
						 (struct foc_dq){.d = id, .q = 0.0f}));
	}
	return f;
#else
	ARG_UNUSED(m);
	ARG_UNUSED(s);
	ARG_UNUSED(duty);
	return FOC_FAULT_CFG;
#endif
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
static void still_track(struct motor_num *m, const struct foc_status *st, bool on)
{
	int64_t now = k_uptime_get();
	struct foc_pos p = {.turns = st->turns, .theta = st->theta};

	if (on) {
		if (!m->was_on || st->state != m->sp_state) {
			m->sp_new = m->sp_old = p;
			m->sp_t_new = m->sp_t_old = now;
			m->sp_state = st->state;
		} else if (now - m->sp_t_new >= SPEED_WIN_MS) {
			m->sp_old = m->sp_new;
			m->sp_t_old = m->sp_t_new;
			m->sp_new = p;
			m->sp_t_new = now;
		}
		m->sp_last = p;
		m->sp_t_last = now;
	} else if (m->was_on) {
		int64_t span = m->sp_t_last - m->sp_t_old;

		m->off_ms = now;
		/* On for under a period: no angle history, the filtered speed instead. */
		m->off_speed = (span > 0) ? fabsf(foc_pos_sub(m->sp_last, m->sp_old)) /
						    ((float)span * 1e-3f * (float)m->seq.pp)
					  : fabsf(st->omega_f / (float)m->seq.pp);
	}
	m->was_on = on;
	m->ran = m->ran || on;
}

/* The rotor is taken as still, see motor_excite_start(). Called with the lock held. */
static bool rotor_still(const struct motor_num *m)
{
	if (!m->ran || m->off_speed <= CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM * RPM) {
		return true;
	}
	return k_uptime_get() - m->off_ms >= CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS;
}
#endif

#if defined(CONFIG_PMSM_MOTOR_TEMP)
/*
 * Winding temperature: the controller's record if it answered (then a new
 * request), else the loss from the status current; the derating into the
 * sequencer's current limit. With the lock held.
 */
static void temp_step(struct motor_num *m, const struct foc_status *s, uint32_t n)
{
	struct foc_rec *r = &m->cycle.rec;
	bool ready = foc_rec_ready(r);
	float i2 = motor_state_on(s->state) ? s->i.d * s->i.d + s->i.q * s->i.q : 0.0f;

	foc_temp_step(&m->temp, ready ? r : NULL, s->omega_f, i2, (float)n * SEQ_TS);
	if (ready) {
		foc_rec_request(r);
	}
	foc_seq_derate(&m->seq, m->temp.derate);
}
#endif

const struct foc_cmd *motor_num_step(struct motor_num *m, const struct foc_status *st, uint32_t n,
				     unsigned int *faults)
{
	enum foc_state prev = m->seq.state;
	const struct foc_cmd *cmd = NULL;

	/* The speed average runs here, from the interrupt's angle ring (v8). */
	struct foc_status s = *st;

	s.omega_f = foc_speed_step(&m->speed, &m->cycle);
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	temp_step(m, &s, n);
#endif
	for (uint32_t k = 0; k < n; k++) {
		cmd = foc_seq_step(&m->seq, &s);
	}
	*faults = (m->seq.state == FOC_STATE_FAULT && prev != FOC_STATE_FAULT) ? m->seq.faults : 0U;
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	still_track(m, &s, motor_state_on(s.state));
#endif
	return cmd;
}

void motor_num_stop(struct motor_num *m)
{
	foc_seq_stop(&m->seq);
}

int motor_start(const struct device *dev, float speed)
{
	struct motor_num *m = motor_num_of(dev);
	struct foc_status st;
	int ret = 0;

	if (!isfinite(speed)) {
		return -EINVAL;
	}

	motor_lock(dev);
	motor_status_now(dev, &st);
	if (m->seq.state == FOC_STATE_FAULT) {
		ret = -EIO;
	} else if (m->seq.run != 0U) {
		ret = -EALREADY;
	} else if (m->seq.state != FOC_STATE_STOP || st.state != FOC_STATE_STOP ||
		   motor_excite_on(dev)) {
		ret = -EBUSY;
	} else {
		ret = power_stage_calibrate_offsets(motor_ps(dev));
		if (ret == 0) {
			foc_seq_start(&m->seq, speed);
		} else {
			LOG_ERR("%s: offset calibration failed (%d)", dev->name, ret);
		}
	}
	motor_unlock(dev);
	return ret;
}

int motor_set_speed(const struct device *dev, float speed)
{
	struct motor_num *m = motor_num_of(dev);

	if (!isfinite(speed)) {
		return -EINVAL;
	}
	motor_lock(dev);
	foc_seq_set_speed(&m->seq, speed);
	motor_unlock(dev);
	return 0;
}

int motor_set_position(const struct device *dev, float position, float speed)
{
	struct motor_num *m = motor_num_of(dev);
	int ret = 0;

	if (!isfinite(position) || isnan(speed)) {
		return -EINVAL;
	}
	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else if (m->seq.run == 0U || m->seq.state == FOC_STATE_FAULT) {
		ret = -EAGAIN;
	} else {
		(void)foc_seq_set_position(&m->seq, position, speed);
	}
	motor_unlock(dev);
	return ret;
}

int motor_set_torque(const struct device *dev, float torque)
{
	struct motor_num *m = motor_num_of(dev);
	float kt = foc_torque_constant(m->cfg->seq.psi, m->cfg->seq.pole_pairs);
	int ret = 0;

	if (!isfinite(torque)) {
		return -EINVAL;
	}
	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else if (m->seq.run == 0U || m->seq.state == FOC_STATE_FAULT) {
		ret = -EAGAIN;
	} else {
		/* kt > 0: the binding requires the flux linkage and pole pairs. */
		(void)foc_seq_set_current(&m->seq, torque / kt);
	}
	motor_unlock(dev);
	return ret;
}

/* A frequency setter of the position loop: 0..FLT_MAX Hz, -ENOTSUP without one. */
static int set_hz(const struct device *dev, float hz, void (*set)(struct foc_seq *, float))
{
	struct motor_num *m = motor_num_of(dev);
	int ret = 0;

	if (!(hz >= 0.0f && hz <= FLT_MAX)) {
		return -EINVAL;
	}
	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else {
		set(&m->seq, hz);
	}
	motor_unlock(dev);
	return ret;
}

int motor_set_speed_filter(const struct device *dev, float hz)
{
	return set_hz(dev, hz, foc_seq_set_speed_filter);
}

int motor_set_observer(const struct device *dev, float hz)
{
	return set_hz(dev, hz, foc_seq_set_observer);
}

int motor_set_observer_loop(const struct device *dev, float hz)
{
	return set_hz(dev, hz, foc_seq_set_observer_feedback);
}

int motor_set_gains(const struct device *dev, float speed_hz, float position_hz)
{
	struct motor_num *m = motor_num_of(dev);

	if (!(speed_hz > 0.0f && speed_hz <= 1000.0f && position_hz >= 0.0f &&
	      position_hz <= speed_hz)) {
		return -EINVAL;
	}
	motor_lock(dev);
	foc_seq_set_gains(&m->seq, speed_hz, (position_hz > 0.0f) ? position_hz : 0.8f * speed_hz);
	motor_unlock(dev);
	return 0;
}

int motor_align_detent(const struct device *dev, float sweep, float speed, float *corr)
{
	struct motor_num *m = motor_num_of(dev);
	struct foc_harm h[FOC_SEQ_MECH_MAX];
	bool any = false;
	float p0;
	int ret = 0;

	if (!(sweep > 0.0f && sweep <= FOC_2PI_F && speed > 0.0f && speed <= 3.2f)) {
		return -EINVAL;
	}
	for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
		h[k] = m->cfg->seq.detent_m[k];
		any = any || h[k].n != 0U;
	}
	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else if (!any) {
		ret = -ENODATA;
	} else if (m->seq.run == 0U || m->seq.state != FOC_STATE_RUN) {
		ret = -EAGAIN;
	}
	p0 = m->seq.pos;
	motor_unlock(dev);
	if (ret != 0) {
		return ret;
	}

	/* Start a little behind, so the sweep begins at constant speed. */
	int t_ms = (int)(1000.0f * sweep / speed);
	float back = 3.0f * (FOC_PI_F / 180.0f);

	(void)motor_set_position(dev, p0 - back, speed);
	k_msleep((int)(1000.0f * back / speed) + 300);
	motor_lock(dev);
	foc_seq_mech_align_start(&m->seq, h);
	motor_unlock(dev);
	(void)motor_set_speed(dev, speed);
	k_msleep(t_ms);
	(void)motor_set_speed(dev, -speed);
	k_msleep(t_ms + 300);
	motor_lock(dev);
	ret = foc_seq_mech_align_stop(&m->seq, corr);
	motor_unlock(dev);
	/* Back to the start (from back + 0.3 s of the sweep behind it). */
	(void)motor_set_position(dev, p0, speed);
	k_msleep((int)(1000.0f * back / speed) + 600);
	return (ret >= 0) ? ret : -EIO;
}

int motor_get_status(const struct device *dev, struct motor_status *st)
{
	struct motor_num *m = motor_num_of(dev);

	motor_lock(dev);

	const struct foc_status *s = motor_status_latest(dev);
	bool on = motor_state_on(s->state);

	*st = (struct motor_status){
		.state = m->seq.state,
		.faults = (m->seq.state == FOC_STATE_FAULT) ? m->seq.faults : 0U,
		.speed = on ? s->omega_f / m->seq.pp : 0.0f,
		.speed_pll = on ? s->omega / m->seq.pp : 0.0f,
		.speed_ref = m->seq.w_ref,
		.speed_target = m->seq.target,
		.i = {.d = s->i.d, .q = s->i.q},
		.v = {.d = s->v.d, .q = s->v.q},
		.vbus = s->vbus,
		.emf = s->e_mag,
		.late = motor_late(dev),
		.hfi = m->seq.hfi != 0U,
		.hfi_level = on ? s->hf_level : 0.0f,
		.hfi_weight = on ? s->hf_w : 0.0f,
		.pol_ratio = m->seq.pol_ratio,
		.pol_flipped = m->seq.pol_flipped != 0U,
		.position_loop = foc_seq_has_position(&m->seq),
		.position_mode = m->seq.mode == FOC_SEQ_POSITION,
		.torque_mode = m->seq.mode == FOC_SEQ_CURRENT,
		.position = (m->seq.origin_set != 0U) ? m->seq.pos : 0.0f,
		.position_speed = (m->seq.origin_set != 0U) ? m->seq.w_meas : 0.0f,
		.observer_speed = (m->seq.origin_set != 0U) ? m->seq.w_obs : 0.0f,
		.position_ref = (m->seq.origin_set != 0U) ? m->seq.pos_ref : 0.0f,
		.position_target = m->seq.pos_target,
		.excite = motor_excite_on(dev),
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		.excite_faults = motor_excite_faults(dev),
		.excite_axis = m->ex_theta,
#endif
	};
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	st->temp = m->temp.ok;
	st->winding_resistance = m->temp.resist.r;
	st->winding_temp = m->temp.thermal.tw;
	st->winding_temp_sigma = sqrtf(fmaxf(m->temp.thermal.p_ww, 0.0f));
	st->ambient_temp = m->temp.thermal.tamb;
	st->flux_ratio = m->temp.resist.psi / m->cfg->seq.psi;
	st->derate = m->temp.derate;
	st->temp_updates = m->temp.resist.updates;
#endif
	motor_unlock(dev);
	return 0;
}

int motor_temp_reset(const struct device *dev, float ambient)
{
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	struct motor_num *m = motor_num_of(dev);

	if (!(ambient >= FOC_THERMAL_T_MIN && ambient <= FOC_THERMAL_T_MAX)) {
		return -EINVAL;
	}
	motor_lock(dev);
	(void)foc_temp_reset(&m->temp, ambient);
	motor_unlock(dev);
	return 0;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(ambient);
	return -ENOTSUP;
#endif
}

int motor_excite_start_at(const struct device *dev, motor_excite_fn fn, void *user, float offset)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct motor_num *m = motor_num_of(dev);
	struct foc_status st;
	int ret;

	if (fn == NULL || !isfinite(offset)) {
		return -EINVAL;
	}

	motor_lock(dev);
	motor_status_now(dev, &st);
	if (motor_excite_on(dev)) {
		ret = -EALREADY;
	} else if (m->seq.state == FOC_STATE_FAULT) {
		ret = -EIO;
	} else if (m->seq.run != 0U || m->seq.state != FOC_STATE_STOP ||
		   st.state != FOC_STATE_STOP) {
		ret = -EBUSY;
	} else if (!rotor_still(m)) {
		ret = -EAGAIN;
	} else {
		ret = power_stage_calibrate_offsets(motor_ps(dev));
		if (ret == 0) {
			m->ex_fn = fn;
			m->ex_user = user;
			/* Frozen PLL angle in STOP: the last d-axis estimate (0 at boot). */
			m->ex_theta = foc_wrap_pi(st.theta + foc_wrap_pi(offset));
			foc_current_reset(&m->ex_cur);
			motor_excite_arm(dev);
		} else {
			LOG_ERR("%s: offset calibration failed (%d)", dev->name, ret);
		}
	}
	motor_unlock(dev);
	return ret;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(fn);
	ARG_UNUSED(user);
	ARG_UNUSED(offset);
	return -ENOTSUP;
#endif
}

float motor_cycle_period(const struct device *dev)
{
	const struct power_stage_info *info = power_stage_get_info(motor_ps(dev));

	return (float)(MOTOR_EX_DIV(CLAMP(info->control_div, 1U, FOC_DIV_MAX)) * info->ts_ns) *
	       1e-9f;
}

/*
 * The two configurations are built in their own functions (not inlined), so
 * only one copy is on the stack at a time: device init runs on the main
 * thread's stack (1 KiB by default; LOG.md "v8 Main stack").
 */
static __noinline void init_cycle(struct motor_num *m, const struct power_stage_info *info)
{
	struct foc_cycle_cfg cc = m->cfg->cycle;
	float ts_pwm = (float)info->ts_ns * 1e-9f;
	unsigned int div = CLAMP(info->control_div, 1U, FOC_DIV_MAX);

	/*
	 * Controller period N T_PWM. Split cycle: a pair computed from window
	 * k is written from the end of window k + 1 on and acts delay periods
	 * later, centred N / 2 periods after that: (1.5 N + delay) T_PWM.
	 */
	cc.ts = (float)div * ts_pwm;
	cc.div = div;
	cc.max_duty = foc_duty_from_q16(info->max_duty);
	cc.delay = info->duty_delay;
	cc.t_adv = (div > 1U) ? (1.5f * (float)div + (float)cc.delay) * ts_pwm
			      : FOC_ADVANCE_PERIODS * cc.ts;

	m->i_lsb = (float)info->current_lsb_ua * 1e-6f;
	m->v_lsb = (float)info->vbus_lsb_uv * 1e-6f;
	foc_cycle_init(&m->cycle, &cc);
	foc_speed_init(&m->speed, &cc);
#if MOTOR_SPLIT && defined(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)
	foc_fast_init(&m->fast, &m->cycle);
#endif
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	/*
	 * Every PWM period in the per-cycle callback; with the split cycle's
	 * window callback once per window (motor_cycle_period()).
	 */
	float ts_ex = (float)MOTOR_EX_DIV(div) * ts_pwm;

	foc_current_init(&m->ex_cur, foc_gains_current(cc.rs, cc.ls, m->cfg->ex_bw_hz), ts_ex,
			 cc.max_duty, FOC_ADVANCE_PERIODS * ts_ex);
	m->ex_i_trip = cc.i_trip;
	m->ex_vbus_min = cc.vbus_min;
	m->ex_vbus_max = cc.vbus_max;
#endif
}

static __noinline void init_seq(struct motor_num *m)
{
	struct foc_seq_cfg sc = m->cfg->seq;

	sc.ts = SEQ_TS;
	foc_seq_init(&m->seq, &sc);
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	m->ex_i_max = sc.i_max;
#endif
}

#if defined(CONFIG_PMSM_MOTOR_TEMP)
/*
 * The estimator's settings from the devicetree; tuning scaled from the
 * motor (docs/LOG.md, W4.2): prior R +-10 %, psi +-5 %, random walks
 * 1e-3 R and 1e-4 psi per sqrt(s), 20 ms blocks of two periods per thread
 * step, steady within the smallest current and 30 rad/s electrical.
 */
static __noinline void init_temp(struct motor_num *m, const struct power_stage_info *info)
{
	const struct motor_temp_dt *d = &m->cfg->temp;
	float ts = (float)info->ts_ns * 1e-9f;
	float r0 = (float)d->r0_uohm * 1e-6f;
	float psi = (float)d->psi_uwb * 1e-6f;
	float ld = (float)d->ld_nh * 1e-9f;
	float lq = (float)d->lq_nh * 1e-9f;
	float i_min = (float)d->i_min_ma * 1e-3f;
	float r_hs = (float)d->r_hs_uohm * 1e-6f;
	float r_ls = (float)d->r_ls_uohm * 1e-6f;
	float r_sh = (float)d->r_shunt_uohm * 1e-6f;
	float t_dead = (float)d->t_dead_ns * 1e-9f;
	struct foc_temp_params p = {
		.bridge = {.t_dead = {t_dead, t_dead, t_dead},
			   .i_dead = (float)d->i_dead_ua * 1e-6f,
			   .r_hs = {r_hs, r_hs, r_hs},
			   .r_ls = {r_ls, r_ls, r_ls},
			   .r_shunt = {r_sh, r_sh, r_sh},
			   .alpha = (float)d->br_alpha_ppm * 1e-6f,
			   .t_ref = (float)d->br_t_ref_mc * 1e-3f,
			   .ld = ld,
			   .lq = lq,
			   .rs = (float)d->rs_uohm * 1e-6f,
			   .ts = ts},
		.resist = {.r0 = r0,
			   .psi0 = psi,
			   .r_sigma0 = 0.1f * r0,
			   .psi_sigma0 = 0.05f * psi,
			   .r_rate = 1e-3f * r0,
			   .psi_rate = 1e-4f * psi,
			   .v_floor = 2e-3f,
			   .i_min = i_min,
			   .di_max = i_min,
			   .dw_max = 30.0f,
			   .t_block = MOTOR_TEMP_BLOCK_MS * 1e-3f,
			   .n_block = FOC_REC_N *
				      (MOTOR_TEMP_BLOCK_MS * 1000U / CONFIG_PMSM_MOTOR_PERIOD_US),
			   .ld = ld,
			   .lq = lq,
			   .ts = ts},
		.thermal = {.r_ref = r0,
			    .t_ref = (float)d->t0_mc * 1e-3f,
			    .alpha = (float)d->alpha_ppm * 1e-6f,
			    .c_th = (float)d->c_mj_k * 1e-3f,
			    .r_th = (float)d->r_th_mk_w * 1e-3f,
			    .t0 = (float)d->t_pcb_mc * 1e-3f,
			    .t_sigma0 = 5.0f,
			    .w_rate = 0.1f,
			    .amb_rate = 0.05f},
		.t_pcb = (float)d->t_pcb_mc * 1e-3f,
		.t_limit = (float)d->t_limit_mc * 1e-3f,
		.t_band = (d->t_limit_mc != 0) ? (float)d->t_band_mk * 1e-3f : 0.0f,
	};

	if (!foc_temp_init(&m->temp, &p)) {
		LOG_ERR("temperature estimate: settings rejected");
	}
	foc_rec_request(&m->cycle.rec);
}
#endif

void motor_num_init(const struct device *dev, struct foc_cmd *cmd0)
{
	struct motor_num *m = motor_num_of(dev);

	m->cfg = motor_num_cfg_of(dev);
	init_cycle(m, power_stage_get_info(motor_ps(dev)));
	init_seq(m);
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	init_temp(m, power_stage_get_info(motor_ps(dev)));
#endif
	*cmd0 = m->seq.cmd;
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

#define MOTOR_NUM_DEFINE(n)                                                                        \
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
	MOTOR_TEMP_ASSERTS(n);                                                                     \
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
	const struct motor_num_cfg MOTOR_NUM_CFG(n) = {                                            \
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
		IF_ENABLED(CONFIG_PMSM_MOTOR_TEMP, (.temp = MOTOR_TEMP_DT(n),)) };                    \
	struct motor_num MOTOR_NUM_INST(n) = {0};

DT_INST_FOREACH_STATUS_OKAY(MOTOR_NUM_DEFINE)
