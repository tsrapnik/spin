/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device, numeric part of the fixed-point build (CONFIG_PMSM_FOC_FIXED):
 * devicetree values in per unit (pmsm/scale.h), foc_cycle and foc_seq
 * (pmsm/foc_fixed.h), the per-cycle sample conversion, the excitation current
 * loop, the rotor-still check and the motor.h functions in milli-SI int32_t.
 * Integers only. The kernel glue is in motor.c; the interface in motor_num.h.
 *
 * Conversions: per unit -> milli-SI by gains (foc_q_gmul(), a multiply and a
 * shift, also in the interrupt); milli-SI -> per unit by foc_q_gain_ratio()
 * at the call (thread context). Speeds at the API are mechanical, in the
 * core electrical: the pole pairs are in the conversion.
 */

#define DT_DRV_COMPAT pmsm_motor

#include <errno.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc_fixed.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>
#include <pmsm/scale.h>

#include "motor_num.h"

LOG_MODULE_DECLARE(pmsm_motor, CONFIG_PMSM_MOTOR_LOG_LEVEL);

/* Bases (pmsm/scale.h) as signed 64-bit values. */
#define BASE_I ((int64_t)PMSM_BASE_CURRENT_UA)
#define BASE_V ((int64_t)PMSM_BASE_VOLTAGE_MV)
#define BASE_W ((int64_t)PMSM_BASE_SPEED_MRAD_S)

/* 2^28: one per unit. */
#define Q_ONE ((int64_t)FOC_Q_ONE)

/* Hz -> mrad/s (2 pi 1000), rounded; integer constant expression. */
#define HZ_MRAD(f)  (((uint64_t)(f) * 6283185307ULL + 500000ULL) / 1000000ULL)
/* rpm -> mrad/s (2 pi 1000 / 60), rounded; integer constant expression. */
#define RPM_MRAD(r) (((uint64_t)(r) * 104719755ULL + 500000ULL) / 1000000ULL)
/* An angular frequency of f Hz per unit. */
#define BW_PU(f)    PMSM_PU_SPEED(HZ_MRAD(f))

/* a / b rounded to nearest for b > 0 and either sign of a; integer constant expression. */
#define DIVS(a, b)    (((a) >= 0) ? ((a) + (b) / 2) / (b) : -((-(a) + (b) / 2) / (b)))
/* x (either sign) in units of base as Q3.28; |x| < 2^35. */
#define Q28S(x, base) ((foc_q)DIVS((int64_t)(x) * Q_ONE, (int64_t)(base)))

/* 2^32 / (2 pi 1000): angle units per mrad, integer and millionths. */
#define ANG_PER_MRAD      683565LL
#define ANG_PER_MRAD_FRAC 275761LL

/* Motor-thread period, us. */
#define SEQ_US CONFIG_PMSM_MOTOR_PERIOD_US

/* Devicetree values in per unit; the timing parts are set at init from the power stage. */
struct motor_num_cfg {
	/* Without ts, max_duty, t_adv, delay, hfi_fade_cycles (power-stage timing). */
	struct foc_cycle_cfg cycle;
	/* Without ts, ts_us, k_acc. */
	struct foc_seq_cfg seq;
	uint32_t hfi_fade_ms;
	uint32_t inertia_nkgm2;
	uint32_t psi_uwb;
	foc_q ex_bw; /* Excitation current-loop bandwidth. */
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
	int32_t i_lsb, v_lsb; /* Power-stage counts per unit, Q3.28; set at init. */

	/* Per unit to milli-SI (status, trace): mrad/s mechanical. */
	struct foc_q_gain w_mech;

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	/* Excitation: written by the thread while it is off, used by the interrupt while on. */
	motor_excite_fn ex_fn;
	void *ex_user;
	foc_ang ex_theta;
	struct foc_current ex_cur;
	struct foc_q_gain ex_ma_q; /* mA to per unit. */
	foc_q ex_i_max, ex_i_trip, ex_vbus_min, ex_vbus_max;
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
	int64_t off_speed; /* Mechanical mrad/s, magnitude. */
	/* PLL angle while on, see motor_float.c. */
	foc_pos sp_last, sp_new, sp_old;
	int64_t sp_t_last, sp_t_new, sp_t_old;
	enum foc_state sp_state;
#endif
};

/*
 * Per unit to milli-SI, the same for every motor (global bases), set once at
 * the first init: electrical mrad/s, mV, mA, and thousandths of a per-unit
 * ratio (per mille, mrad of a Q3.28 angle).
 */
static struct foc_q_gain g_w_el, g_mv, g_ma, g_milli;

/* ---- Integer conversions ---- */

/* Rounded a / b for b > 0, either sign of a. */
static int64_t div_round(int64_t a, int64_t b)
{
	return DIVS(a, b);
}

/* num / den (den > 0) as Q3.28, rounded and saturated. */
static foc_q q_of(int64_t num, int64_t den)
{
	return foc_q_gmul(foc_q_gain_ratio(num, den), FOC_Q_ONE);
}

/* a b with both pre-shifted right until the product fits 62 bits; *sh counts the shifts. */
static uint64_t mul_fit(uint64_t a, uint64_t b, unsigned int *sh)
{
	while (a != 0U && b != 0U && a > (UINT64_C(1) << 62) / b) {
		if (a > b) {
			a >>= 1;
		} else {
			b >>= 1;
		}
		(*sh)++;
	}
	return a * b;
}

/* Gain n1 n2 / (d1 d2) without overflow (all > 0). */
static struct foc_q_gain gain4(uint64_t n1, uint64_t n2, uint64_t d1, uint64_t d2)
{
	unsigned int sn = 0U;
	unsigned int sd = 0U;
	uint64_t n = mul_fit(n1, n2, &sn);
	uint64_t d = mul_fit(d1, d2, &sd);

	/* Value n 2^sn / (d 2^sd): move the difference to one side. */
	if (sn > sd) {
		d = (sn - sd < 63U) ? d >> (sn - sd) : 0U;
	} else {
		n = (sd - sn < 63U) ? n >> (sd - sn) : 0U;
	}
	return foc_q_gain_ratio((int64_t)n, (int64_t)d);
}

/* Mechanical mrad/s to electrical per unit. */
static foc_q speed_q(const struct motor_num *m, int32_t mrad_s)
{
	return q_of((int64_t)mrad_s * m->seq.pp, BASE_W);
}

/* Electrical per unit to mechanical mrad/s. */
static int32_t speed_m(const struct motor_num *m, foc_q w)
{
	return foc_q_gmul(m->w_mech, w);
}

/* mHz to an angular frequency per unit; < 0 stays < 0. */
static foc_q freq_q(int32_t mhz)
{
	/* 2 pi mHz = mrad/s; 2 pi to 1e-7. */
	return q_of((int64_t)mhz * 6283185, BASE_W * 1000000);
}

/* Mechanical mrad to an electrical position, clamped to +-FOC_SEQ_POS_MAX. */
static foc_pos pos_q(const struct motor_num *m, int32_t mrad)
{
	/* 2^50 units = 2^18 electrical turns = 1.65e9 electrical mrad. */
	int64_t p = CLAMP((int64_t)mrad * m->seq.pp, -1650000000LL, 1650000000LL);

	return p * ANG_PER_MRAD + div_round(p * ANG_PER_MRAD_FRAC, 1000000);
}

/* Electrical position to mechanical mrad, saturated. */
static int32_t pos_m(const struct motor_num *m, int64_t p)
{
	/* Beyond 2^20 turns any pole count leaves int32 mrad... except many poles: clamp. */
	int64_t c = CLAMP(p, -((int64_t)1 << 52), (int64_t)1 << 52);
	int64_t frac = (int64_t)((uint64_t)c & 0xFFFFFFFFU); /* [0, 2^32). */
	int64_t turns = (c - frac) / ((int64_t)1 << 32);     /* Floor. */
	/* Electrical mrad x 1e6: turns 2 pi 1e6 + frac 2 pi 1e6 / 2^32 (frac / 256: 2^56 range). */
	int64_t e = turns * 6283185307LL + (((frac >> 8) * 6283185307LL) >> 24);
	int64_t r = div_round(e, 1000000LL * m->seq.pp);

	return (int32_t)CLAMP(r, INT32_MIN, INT32_MAX);
}

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/* Electrical mrad to an angle, wrapped. */
static foc_ang ang_q(int32_t mrad)
{
	int64_t a = (int64_t)mrad * ANG_PER_MRAD +
		    div_round((int64_t)mrad * ANG_PER_MRAD_FRAC, 1000000);

	return (foc_ang)(uint64_t)a;
}

/* An angle as electrical mrad in [-pi, pi). */
static int32_t ang_m(foc_ang a)
{
	/* 2 pi 1000 / 2^32 = 62831853 / (2^32 1e4). */
	return (int32_t)div_round((int64_t)foc_ang_diff(a, 0U) * 62831853LL,
				  ((int64_t)1 << 32) * 10000);
}
#endif /* CONFIG_PMSM_MOTOR_EXCITE */

/* ---- Interrupt side ---- */

/* Phase currents of \p s per unit (a shift when the stage has the largest full scale). */
/* In SRAM like its callers: GCC at -Os emits it out of line (three callers when split). */
MOTOR_HOT static struct foc_abc sample_current(const struct motor_num *m,
					       const struct power_stage_sample *s)
{
	return (struct foc_abc){
		.a = foc_q_sat((int64_t)s->ia * m->i_lsb),
		.b = foc_q_sat((int64_t)s->ib * m->i_lsb),
		.c = foc_q_sat((int64_t)s->ic * m->i_lsb),
	};
}

static ALWAYS_INLINE foc_q sample_vbus(const struct motor_num *m,
				       const struct power_stage_sample *s)
{
	return foc_q_sat((int64_t)s->vbus * m->v_lsb);
}

static inline struct motor_duty to_duty(struct foc_duty_q16 d)
{
	return (struct motor_duty){.a = d.a, .b = d.b, .c = d.c};
}

MOTOR_HOT bool motor_num_cycle(struct motor_num *m, const struct power_stage_sample *s,
			       const struct foc_cmd *cmd, struct foc_status *st,
			       struct motor_duty *duty)
{
	struct foc_abc i = sample_current(m, s);

	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_cycle_trip(&m->cycle, FOC_FAULT_EXT);
	}

	struct foc_duty_q16 d = foc_cycle_step(&m->cycle, cmd, i, sample_vbus(m, s), st);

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
	return foc_cycle_fast(&m->fast, p, sample_current(m, s), sample_vbus(m, s));
}

#endif

MOTOR_HOT void motor_num_win(struct motor_num *m, const struct foc_cmd *cmd,
			     const struct power_stage_sample *s, unsigned int n,
			     struct foc_status *st, struct foc_pair *p)
{
	struct foc_abc i[FOC_DIV_MAX];
	unsigned int fl = 0U;

	int32_t lsb = m->i_lsb;

	n = MIN(n, FOC_DIV_MAX);
	/* Inline, not sample_current(): that is a call per sample. */
	for (unsigned int k = 0U; k < n; k++) {
		i[k].a = foc_q_sat((int64_t)s[k].ia * lsb);
		i[k].b = foc_q_sat((int64_t)s[k].ib * lsb);
		i[k].c = foc_q_sat((int64_t)s[k].ic * lsb);
		fl |= s[k].flags;
	}
	if ((fl & POWER_STAGE_FLAG_BREAK) != 0U) {
		foc_cycle_trip(&m->cycle, FOC_FAULT_EXT);
	}
	foc_cycle_win(&m->cycle, cmd, i, n, ((s[0].flags & POWER_STAGE_FLAG_SET_B) != 0U) ? 1U : 0U,
		      sample_vbus(m, &s[n - 1U]), st, p);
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
		.omega = foc_q_gmul(g_w_el, st->omega),
		.omega_f = foc_q_gmul(g_w_el, st->omega_f),
		.e_mag = foc_q_gmul(g_mv, st->e_mag),
		.id = foc_q_gmul(g_ma, st->i.d),
		.iq = foc_q_gmul(g_ma, st->i.q),
		.hf_eps = foc_q_gmul(g_milli, st->hf_eps),
		.hf_w = foc_q_gmul(g_milli, st->hf_w),
	};
}

MOTOR_HOT unsigned int motor_num_excite(struct motor_num *m, const struct power_stage_sample *s,
					struct motor_duty *duty)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct foc_abc i = sample_current(m, s);
	foc_q vbus = sample_vbus(m, s);
	unsigned int f = 0U;

	if (foc_q_abs(i.a) > m->ex_i_trip || foc_q_abs(i.b) > m->ex_i_trip ||
	    foc_q_abs(i.c) > m->ex_i_trip) {
		f |= FOC_FAULT_OC;
	}
	if (vbus > m->ex_vbus_max) {
		f |= FOC_FAULT_OV;
	}
	if (vbus < m->ex_vbus_min) {
		f |= FOC_FAULT_UV;
	}
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		f |= FOC_FAULT_EXT;
	}
	if (f == 0U) {
		/* mA to per unit: one multiply and shift. */
		foc_q id = foc_q_clamp(foc_q_gmul(m->ex_ma_q, m->ex_fn(m->ex_user)), -m->ex_i_max,
				       m->ex_i_max);

		*duty = to_duty(foc_current_step(&m->ex_cur, i, vbus, m->ex_theta, 0,
						 (struct foc_dq){.d = id, .q = 0}));
	}
	return f;
#else
	ARG_UNUSED(m);
	ARG_UNUSED(s);
	ARG_UNUSED(duty);
	return FOC_FAULT_CFG;
#endif
}

/* ---- Thread side ---- */

#if defined(CONFIG_PMSM_MOTOR_EXCITE)
/* Window of the mean speed at the stop, ms (see motor_float.c). */
#define SPEED_WIN_MS 50

/* Track the PLL angle while on; at the stop, the mean speed over the last 50..100 ms. */
static void still_track(struct motor_num *m, const struct foc_status *st, bool on)
{
	int64_t now = k_uptime_get();
	foc_pos p = foc_pos_make(st->turns, st->theta);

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
		int64_t d = foc_pos_sub(m->sp_last, m->sp_old);

		m->off_ms = now;
		/* On for under a period: no angle history, the filtered speed instead. */
		m->off_speed = (span > 0)
				       ? div_round((int64_t)pos_m(m, (d < 0) ? -d : d) * 1000, span)
				       : (int64_t)speed_m(m, foc_q_abs(st->omega_f));
	}
	m->was_on = on;
	m->ran = m->ran || on;
}

/* The rotor is taken as still, see motor_excite_start(). Called with the lock held. */
static bool rotor_still(const struct motor_num *m)
{
	if (!m->ran || m->off_speed <= (int64_t)RPM_MRAD(CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM)) {
		return true;
	}
	return k_uptime_get() - m->off_ms >= CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS;
}
#endif

#if defined(CONFIG_PMSM_MOTOR_TEMP)
/* Winding temperature, as motor_float.c. With the lock held. */
static void temp_step(struct motor_num *m, const struct foc_status *s, uint32_t n)
{
	struct foc_rec *r = &m->cycle.rec;
	bool ready = foc_rec_ready(r);
	int64_t i2 = motor_state_on(s->state)
			     ? ((int64_t)s->i.d * s->i.d + (int64_t)s->i.q * s->i.q) >> FOC_Q_FRAC
			     : 0;

	foc_temp_step(&m->temp, ready ? r : NULL, s->omega_f, foc_q_sat(i2), n * SEQ_US);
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

int motor_start(const struct device *dev, motor_value speed)
{
	struct motor_num *m = motor_num_of(dev);
	struct foc_status st;
	int ret = 0;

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
			foc_seq_start(&m->seq, speed_q(m, speed));
		} else {
			LOG_ERR("%s: offset calibration failed (%d)", dev->name, ret);
		}
	}
	motor_unlock(dev);
	return ret;
}

int motor_set_speed(const struct device *dev, motor_value speed)
{
	struct motor_num *m = motor_num_of(dev);

	motor_lock(dev);
	foc_seq_set_speed(&m->seq, speed_q(m, speed));
	motor_unlock(dev);
	return 0;
}

int motor_set_position(const struct device *dev, motor_value position, motor_value speed)
{
	struct motor_num *m = motor_num_of(dev);
	int ret = 0;

	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else if (m->seq.run == 0U || m->seq.state == FOC_STATE_FAULT) {
		ret = -EAGAIN;
	} else {
		(void)foc_seq_set_position(&m->seq, pos_q(m, position), speed_q(m, speed));
	}
	motor_unlock(dev);
	return ret;
}

int motor_set_torque(const struct device *dev, motor_value torque)
{
	struct motor_num *m = motor_num_of(dev);
	/* i_q = torque / (1.5 pp psi): uNm 2e6 / (3 pp uWb) = uA. */
	int64_t ua = div_round((int64_t)torque * 2000000,
			       3LL * m->cfg->seq.pole_pairs * m->cfg->psi_uwb);
	int ret = 0;

	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else if (m->seq.run == 0U || m->seq.state == FOC_STATE_FAULT) {
		ret = -EAGAIN;
	} else {
		/* psi, pp > 0: the binding requires them. */
		(void)foc_seq_set_current(&m->seq, q_of(ua, BASE_I));
	}
	motor_unlock(dev);
	return ret;
}

/* A frequency setter of the position loop: >= 0 mHz, -ENOTSUP without one. */
static int set_hz(const struct device *dev, motor_value mhz, void (*set)(struct foc_seq *, foc_q))
{
	struct motor_num *m = motor_num_of(dev);
	int ret = 0;

	if (mhz < 0) {
		return -EINVAL;
	}
	motor_lock(dev);
	if (!foc_seq_has_position(&m->seq)) {
		ret = -ENOTSUP;
	} else {
		set(&m->seq, freq_q(mhz));
	}
	motor_unlock(dev);
	return ret;
}

int motor_set_speed_filter(const struct device *dev, motor_value hz)
{
	return set_hz(dev, hz, foc_seq_set_speed_filter);
}

int motor_set_observer(const struct device *dev, motor_value hz)
{
	return set_hz(dev, hz, foc_seq_set_observer);
}

int motor_set_observer_loop(const struct device *dev, motor_value hz)
{
	return set_hz(dev, hz, foc_seq_set_observer_feedback);
}

int motor_set_gains(const struct device *dev, motor_value speed_hz, motor_value position_hz)
{
	struct motor_num *m = motor_num_of(dev);

	if (!(speed_hz > 0 && speed_hz <= 1000000 && position_hz >= 0 && position_hz <= speed_hz)) {
		return -EINVAL;
	}
	motor_lock(dev);
	foc_seq_set_gains(
		&m->seq, freq_q(speed_hz),
		freq_q((position_hz > 0) ? position_hz : (int32_t)((int64_t)speed_hz * 4 / 5)));
	motor_unlock(dev);
	return 0;
}

int motor_align_detent(const struct device *dev, motor_value sweep, motor_value speed,
		       motor_value *corr)
{
	struct motor_num *m = motor_num_of(dev);
	struct foc_harm h[FOC_SEQ_MECH_MAX];
	bool any = false;
	int32_t p0;
	int ret = 0;

	/* (0, 2 pi] mrad, (0, 3.2] rad/s. */
	if (!(sweep > 0 && sweep <= 6283 && speed > 0 && speed <= 3200)) {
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
	p0 = pos_m(m, m->seq.pos);
	motor_unlock(dev);
	if (ret != 0) {
		return ret;
	}

	/* Start a little behind (3 degrees), so the sweep begins at constant speed. */
	int t_ms = (int)((int64_t)sweep * 1000 / speed);
	int32_t back = 52;
	foc_q c = 0;

	(void)motor_set_position(dev, p0 - back, speed);
	k_msleep(back * 1000 / speed + 300);
	motor_lock(dev);
	foc_seq_mech_align_start(&m->seq, h);
	motor_unlock(dev);
	(void)motor_set_speed(dev, speed);
	k_msleep(t_ms);
	(void)motor_set_speed(dev, -speed);
	k_msleep(t_ms + 300);
	motor_lock(dev);
	ret = foc_seq_mech_align_stop(&m->seq, &c);
	motor_unlock(dev);
	if (corr != NULL) {
		*corr = foc_q_gmul(g_milli, c);
	}
	/* Back to the start (from back + 0.3 s of the sweep behind it). */
	(void)motor_set_position(dev, p0, speed);
	k_msleep(back * 1000 / speed + 600);
	return (ret >= 0) ? ret : -EIO;
}

int motor_get_status(const struct device *dev, struct motor_status *st)
{
	struct motor_num *m = motor_num_of(dev);

	motor_lock(dev);

	const struct foc_status *s = motor_status_latest(dev);
	bool on = motor_state_on(s->state);
	bool org = m->seq.origin_set != 0U;

	*st = (struct motor_status){
		.state = m->seq.state,
		.faults = (m->seq.state == FOC_STATE_FAULT) ? m->seq.faults : 0U,
		.speed = on ? speed_m(m, s->omega_f) : 0,
		.speed_pll = on ? speed_m(m, s->omega) : 0,
		.speed_ref = speed_m(m, m->seq.w_ref),
		.speed_target = speed_m(m, m->seq.target),
		.i = {.d = foc_q_gmul(g_ma, s->i.d), .q = foc_q_gmul(g_ma, s->i.q)},
		.v = {.d = foc_q_gmul(g_mv, s->v.d), .q = foc_q_gmul(g_mv, s->v.q)},
		.vbus = foc_q_gmul(g_mv, s->vbus),
		.emf = foc_q_gmul(g_mv, s->e_mag),
		.late = motor_late(dev),
		.hfi = m->seq.hfi != 0U,
		.hfi_level = on ? foc_q_gmul(g_milli, s->hf_level) : 0,
		.hfi_weight = on ? foc_q_gmul(g_milli, s->hf_w) : 0,
		.pol_ratio = foc_q_gmul(g_milli, m->seq.pol_ratio),
		.pol_flipped = m->seq.pol_flipped != 0U,
		.position_loop = foc_seq_has_position(&m->seq),
		.position_mode = m->seq.mode == FOC_SEQ_POSITION,
		.torque_mode = m->seq.mode == FOC_SEQ_CURRENT,
		.position = org ? pos_m(m, m->seq.pos) : 0,
		.position_speed = org ? speed_m(m, m->seq.w_meas) : 0,
		.observer_speed = org ? speed_m(m, m->seq.w_obs) : 0,
		.position_ref = org ? pos_m(m, m->seq.pos_ref) : 0,
		.position_target = pos_m(m, m->seq.pos_target),
		.excite = motor_excite_on(dev),
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
		.excite_faults = motor_excite_faults(dev),
		.excite_axis = ang_m(m->ex_theta),
#endif
	};
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	const struct foc_temp *t = &m->temp;

	st->temp = t->ok;
	/* Per unit to milli-ohm: r R_base (uohm) / 1000 / 2^28. */
	st->winding_resistance =
		(motor_value)(((int64_t)t->resist.r * (int64_t)PMSM_BASE_RESISTANCE_UOHM / 1000) >>
			      FOC_Q_FRAC);
	st->winding_temp = (motor_value)(t->thermal.tw_uc / 1000);
	st->winding_temp_sigma = (motor_value)(foc_i64_sqrt(t->thermal.p_ww) / 1000U);
	st->ambient_temp = (motor_value)(t->thermal.tamb_uc / 1000);
	st->flux_ratio = (t->resist.p.psi0 > 0)
				 ? (motor_value)((int64_t)t->resist.psi * 1000 / t->resist.p.psi0)
				 : 0;
	st->derate = foc_q_gmul(g_milli, t->derate);
	st->temp_updates = t->resist.updates;
#endif
	motor_unlock(dev);
	return 0;
}

int motor_temp_reset(const struct device *dev, motor_value ambient)
{
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	struct motor_num *m = motor_num_of(dev);

	if (!(ambient >= (motor_value)(FOC_THERMAL_T_MIN_UC / 1000) &&
	      ambient <= (motor_value)(FOC_THERMAL_T_MAX_UC / 1000))) {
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

int motor_excite_start_at(const struct device *dev, motor_excite_fn fn, void *user,
			  motor_value offset)
{
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	struct motor_num *m = motor_num_of(dev);
	struct foc_status st;
	int ret;

	if (fn == NULL) {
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
			m->ex_theta = st.theta + ang_q(offset);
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

motor_value motor_cycle_period(const struct device *dev)
{
	const struct power_stage_info *info = power_stage_get_info(motor_ps(dev));

	return (motor_value)(MOTOR_EX_DIV(CLAMP(info->control_div, 1U, FOC_DIV_MAX)) * info->ts_ns);
}

/*
 * The two configurations are built in their own functions (not inlined), so
 * only one copy is on the stack at a time: device init runs on the main
 * thread's stack (1 KiB by default), and both copies plus foc_cycle_init()
 * took 1056 B there (boot fault, LOG.md "v8 Main stack").
 */
static __noinline void init_cycle(struct motor_num *m, const struct power_stage_info *info)
{
	struct foc_cycle_cfg cc = m->cfg->cycle;
	uint32_t ts_ns = (info->ts_ns > 0U) ? info->ts_ns : 1U;
	uint32_t div = CLAMP(info->control_div, 1U, FOC_DIV_MAX);
	/* Controller period N T_PWM, ns. */
	uint32_t tc_ns = div * ts_ns;

	/* Periods per unit: ns 1e-9 speed base mrad/s 1e-3. */
	cc.ts = foc_q_gmul(gain4(tc_ns, (uint64_t)BASE_W, 1000000000000ULL, 1U), FOC_Q_ONE);
	cc.div = div;
	cc.max_duty = info->max_duty;
	cc.delay = info->duty_delay;
	/* Split cycle: (1.5 N + delay) T_PWM, as motor_float.c. */
	cc.t_adv = (div > 1U) ? foc_q_gmul(gain4(ts_ns * (3U * div + 2U * cc.delay),
						 (uint64_t)BASE_W, 2000000000000ULL, 1U),
					   FOC_Q_ONE)
			      : foc_q_mul(FOC_ADVANCE_PERIODS_Q, cc.ts);
	/* Longest speed-average window: 6.4 ms (FOC_OMEGA_AVG_T_MAX of the float core). */
	cc.omega_avg_n_max = CLAMP((6400000U + tc_ns / 2U) / tc_ns, 1U, FOC_OMEGA_AVG_MAX);
	cc.hfi_fade_cycles =
		(uint32_t)(((uint64_t)m->cfg->hfi_fade_ms * 1000000U + tc_ns / 2U) / tc_ns);

	m->i_lsb = q_of(info->current_lsb_ua, BASE_I);
	m->v_lsb = q_of(info->vbus_lsb_uv, BASE_V * 1000);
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
	uint32_t ex_ns = MOTOR_EX_DIV(div) * ts_ns;
	foc_q ts_pwm = foc_q_gmul(gain4(ex_ns, (uint64_t)BASE_W, 1000000000000ULL, 1U), FOC_Q_ONE);

	foc_current_init(&m->ex_cur, foc_gains_current(cc.rs, cc.ls, m->cfg->ex_bw, ts_pwm),
			 cc.max_duty, foc_q_mul(FOC_ADVANCE_PERIODS_Q, ts_pwm));
	m->ex_ma_q = foc_q_gain_ratio(1000 * Q_ONE, BASE_I);
	m->ex_i_trip = cc.i_trip;
	m->ex_vbus_min = cc.vbus_min;
	m->ex_vbus_max = cc.vbus_max;
#endif
}

static __noinline void init_seq(struct motor_num *m)
{
	struct foc_seq_cfg sc = m->cfg->seq;

	/* Step period per unit; k_acc = 1.5 pp^2 psi I_base ts / (J speed_base). */
	sc.ts = gain4(SEQ_US, (uint64_t)BASE_W, 1000000000ULL, 1U);
	sc.ts_us = SEQ_US;
	sc.k_acc = (m->cfg->inertia_nkgm2 > 0U)
			   ? gain4(3ULL * sc.pole_pairs * sc.pole_pairs * m->cfg->psi_uwb * SEQ_US,
				   (uint64_t)BASE_I, 2ULL * m->cfg->inertia_nkgm2 * 1000000U,
				   (uint64_t)BASE_W)
			   : FOC_Q_GAIN_ZERO;
	foc_seq_init(&m->seq, &sc);
	m->w_mech = foc_q_gain_ratio(BASE_W, Q_ONE * m->seq.pp);
#if defined(CONFIG_PMSM_MOTOR_EXCITE)
	m->ex_i_max = sc.i_max;
#endif
}

#if defined(CONFIG_PMSM_MOTOR_TEMP)
/* The estimator's settings, as motor_float.c, per unit (64-bit, init only). */
static __noinline void init_temp(struct motor_num *m, const struct power_stage_info *info)
{
	const struct motor_temp_dt *d = &m->cfg->temp;
	uint32_t ts_ns = (info->ts_ns > 0U) ? info->ts_ns : 1U;
	foc_q ts = foc_q_gmul(gain4(ts_ns, (uint64_t)BASE_W, 1000000000000ULL, 1U), FOC_Q_ONE);
	int64_t base_r = (int64_t)PMSM_BASE_RESISTANCE_UOHM;
	int64_t base_l = (int64_t)PMSM_BASE_INDUCTANCE_NH;
	foc_q r0 = q_of(d->r0_uohm, base_r);
	foc_q psi = q_of((int64_t)d->psi_uwb * 1000, (int64_t)PMSM_BASE_FLUX_NWB);
	foc_q ld = q_of(d->ld_nh, base_l);
	foc_q lq = q_of(d->lq_nh, base_l);
	foc_q i_min = q_of((int64_t)d->i_min_ma * 1000, BASE_I);
	foc_q r_hs = q_of(d->r_hs_uohm, base_r);
	foc_q r_ls = q_of(d->r_ls_uohm, base_r);
	foc_q r_sh = q_of(d->r_shunt_uohm, base_r);
	foc_q t_dead = q_of(d->t_dead_ns, (int64_t)PMSM_BASE_TIME_NS);
	/* R_th per unit of power (V_base I_base = mV uA 1e-9 W), mK. */
	uint64_t r_th = (uint64_t)d->r_th_mk_w * (uint64_t)BASE_V * (uint64_t)BASE_I / 1000000000U;
	struct foc_temp_params p = {
		.bridge = {.t_dead = {t_dead, t_dead, t_dead},
			   .i_dead = q_of(d->i_dead_ua, BASE_I),
			   .r_hs = {r_hs, r_hs, r_hs},
			   .r_ls = {r_ls, r_ls, r_ls},
			   .r_shunt = {r_sh, r_sh, r_sh},
			   .alpha_ppm = d->br_alpha_ppm,
			   .t_ref_mc = d->br_t_ref_mc,
			   .ld = ld,
			   .lq = lq,
			   .rs = q_of(d->rs_uohm, base_r),
			   .ts = ts},
		.resist = {.r0 = r0,
			   .psi0 = psi,
			   .r_sigma0 = r0 / 10,
			   .psi_sigma0 = psi / 20,
			   .r_rate = r0 / 1000,
			   .psi_rate = psi / 10000,
			   .v_floor = q_of(2, BASE_V),
			   .i_min = i_min,
			   .di_max = i_min,
			   .dw_max = q_of(30000, BASE_W),
			   .t_block_us = MOTOR_TEMP_BLOCK_MS * 1000U,
			   .n_block = FOC_REC_N *
				      (MOTOR_TEMP_BLOCK_MS * 1000U / CONFIG_PMSM_MOTOR_PERIOD_US),
			   .ld = ld,
			   .lq = lq,
			   .ts = ts},
		.thermal = {.r_ref = r0,
			    .t_ref_mc = d->t0_mc,
			    .alpha_ppm = d->alpha_ppm,
			    /* C R_th: mJ/K mK/W = 1e-6 s, so 1e-3 ms. */
			    .tau_ms = (uint32_t)MIN((uint64_t)d->c_mj_k * d->r_th_mk_w / 1000U,
						    (uint64_t)UINT32_MAX),
			    .r_th_mk = (int32_t)MIN(r_th, (uint64_t)INT32_MAX),
			    .t0_mc = d->t_pcb_mc,
			    .t_sigma0_mk = 5000,
			    .w_rate_mk = 100,
			    .amb_rate_mk = 50},
		.t_pcb_mc = d->t_pcb_mc,
		.t_limit_mc = d->t_limit_mc,
		.t_band_mk = (d->t_limit_mc != 0) ? (int32_t)d->t_band_mk : 0,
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

	/* Per unit to milli-SI, global. */
	g_w_el = foc_q_gain_ratio(BASE_W, Q_ONE);
	g_mv = foc_q_gain_ratio(BASE_V, Q_ONE);
	g_ma = foc_q_gain_ratio(BASE_I, 1000 * Q_ONE);
	g_milli = foc_q_gain_ratio(1000, Q_ONE);

	init_cycle(m, power_stage_get_info(motor_ps(dev)));
	init_seq(m);
#if defined(CONFIG_PMSM_MOTOR_TEMP)
	init_temp(m, power_stage_get_info(motor_ps(dev)));
#endif
	*cmd0 = m->seq.cmd;
}

/* ---- Devicetree ---- */

/* zero-speed = "hfi" (enum index 1). */
#define IS_HFI(n)         (DT_INST_ENUM_IDX(n, zero_speed) == 1)
#define PP(n)             DT_INST_PROP(n, pole_pairs)
/* Mechanical rpm (or rpm/s) to electrical mrad/s. */
#define RPM_E(n, prop)    RPM_MRAD((uint64_t)DT_INST_PROP(n, prop) * PP(n))
/* Electrical speed per unit of a mechanical rpm property. */
#define SPEED_PU(n, prop) PMSM_PU_SPEED(RPM_E(n, prop))
/* Speed change per motor-thread step per unit of a mechanical rpm/s property. */
#define ACCEL_PU(n, prop) PMSM_PU_Q28(RPM_E(n, prop) * SEQ_US, PMSM_BASE_SPEED_MRAD_S * 1000000U)
/* ms to motor-thread steps, rounded. */
#define MS_STEPS(n, prop) ((DT_INST_PROP(n, prop) * 1000U + SEQ_US / 2U) / SEQ_US)
#define MA_PU(n, prop)    PMSM_PU_CURRENT((uint64_t)DT_INST_PROP(n, prop) * 1000U)
#define MV_PU(n, prop)    PMSM_PU_VOLTAGE(DT_INST_PROP(n, prop))
#define HZ_PU(n, prop)    BW_PU(DT_INST_PROP(n, prop))
/* Position-loop gain: the property, or 0.8 of the speed bandwidth (as motor_float.c). */
#define POS_BW_PU(n)                                                                               \
	PMSM_PU_SPEED((DT_INST_PROP(n, position_bandwidth_hz) > 0)                                 \
			      ? HZ_MRAD(DT_INST_PROP(n, position_bandwidth_hz))                    \
			      : HZ_MRAD(DT_INST_PROP(n, speed_bandwidth_hz)) * 4U / 5U)
/* Mechanical degrees to an electrical position (the core clamps to 2^50). */
#define DEG_POS(n, prop)                                                                           \
	((foc_pos)(MIN((uint64_t)DT_INST_PROP(n, prop) * PP(n), 94371840ULL) * 4294967296ULL /     \
		   360U))
/* Degrees (0..360) to an angle; 180 and above: half a turn (the core's limit). */
#define DEG_ANG(n, prop)                                                                           \
	((DT_INST_PROP(n, prop) >= 180)                                                            \
		 ? FOC_ANG_HALF                                                                    \
		 : (foc_ang)(((uint64_t)DT_INST_PROP(n, prop) << 32) / 360U))
/* Millidegrees (either sign) to an angle, wrapped: mdeg 2^32 / 360000 = mdeg 2^27 / 11250. */
#define MDEG_ANG(x) ((foc_ang)(uint64_t)DIVS((int64_t)(x) * 134217728LL, 11250LL))
/* Millidegrees to radians, Q3.28: pi 2^28 / 180000 = 4685.0825. */
#define MDEG_Q(x)   ((foc_q)DIVS((int64_t)(x) * 46850825LL, 10000LL))
/*
 * Cross-saturation, mdeg/A, to the axis turn in rad per unit of i_q:
 * mdeg I_base(mA) pi / (180 1e3 1e3) = mdeg I_base(mA) / 57295780.
 */
#define K_CROSS(n)                                                                                 \
	Q28S((int64_t)DT_INST_PROP(n, hfi_cross_saturation_millidegrees_per_amp) *                 \
		     (int64_t)(PMSM_BASE_CURRENT_UA / 1000U),                                      \
	     57295780LL)
/* uA (either sign) per unit. */
#define UA_Q(x) Q28S(x, PMSM_BASE_CURRENT_UA)

#define LD_NH(n)        ((int64_t)DT_INST_PROP(n, d_inductance_nano_henries))
#define LQ_NH(n)        ((int64_t)DT_INST_PROP(n, q_inductance_nano_henries))
/* |k_s| in [FOC_HFI_KS_MIN, FOC_HFI_KS_MAX] = [1 %, 90 %], in integers. */
#define KS_ABS_X1000(n) ((LQ_NH(n) > LD_NH(n) ? LQ_NH(n) - LD_NH(n) : LD_NH(n) - LQ_NH(n)) * 1000)

/* <order a b> triplets of an optional array property, converted by cv; absent: zeros. */
#define HARM_AT(inst, prop, i0, i1, i2, cv)                                                        \
	COND_CODE_1(DT_INST_PROP_HAS_IDX(inst, prop, i2),                                          \
		    ({.n = DT_INST_PROP_BY_IDX(inst, prop, i0),                                    \
		      .a = cv(DT_INST_PROP_BY_IDX(inst, prop, i1)),                                \
		      .b = cv(DT_INST_PROP_BY_IDX(inst, prop, i2))}),                              \
		    ({0}))
#define HFI_MAP(n)                                                                                 \
	{HARM_AT(n, hfi_angle_harmonics, 0, 1, 2, MDEG_Q),                                         \
	 HARM_AT(n, hfi_angle_harmonics, 3, 4, 5, MDEG_Q),                                         \
	 HARM_AT(n, hfi_angle_harmonics, 6, 7, 8, MDEG_Q),                                         \
	 HARM_AT(n, hfi_angle_harmonics, 9, 10, 11, MDEG_Q)}
#define HARM8(n, prop)                                                                             \
	{HARM_AT(n, prop, 0, 1, 2, UA_Q),    HARM_AT(n, prop, 3, 4, 5, UA_Q),                      \
	 HARM_AT(n, prop, 6, 7, 8, UA_Q),    HARM_AT(n, prop, 9, 10, 11, UA_Q),                    \
	 HARM_AT(n, prop, 12, 13, 14, UA_Q), HARM_AT(n, prop, 15, 16, 17, UA_Q),                   \
	 HARM_AT(n, prop, 18, 19, 20, UA_Q), HARM_AT(n, prop, 21, 22, 23, UA_Q)}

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

/* Bandwidths within the per-unit range (8 speed bases). */
#define BW_FITS(n, prop)                                                                           \
	BUILD_ASSERT(PMSM_PU_FITS(HZ_MRAD(DT_INST_PROP(n, prop)), PMSM_BASE_SPEED_MRAD_S),         \
		     #prop " exceeds 8 speed bases (2 pi x 2 max-speed-rpm x pole-pairs / 60): "   \
			   "lower it or raise max-speed-rpm")

#define MOTOR_NUM_DEFINE(n)                                                                        \
	BUILD_ASSERT(DT_INST_PROP(n, position_bandwidth_hz) >= 0 &&                                \
			     DT_INST_PROP(n, position_bandwidth_hz) <=                             \
				     DT_INST_PROP(n, speed_bandwidth_hz),                          \
		     "position-bandwidth-hz must be in 0..speed-bandwidth-hz");                    \
	BUILD_ASSERT(DT_INST_PROP(n, speed_mode_lag_degrees) >= 0,                                 \
		     "speed-mode-lag-degrees must be >= 0");                                       \
	BUILD_ASSERT(DT_INST_PROP(n, pole_pairs) > 0, "pole-pairs must be > 0");                   \
	BUILD_ASSERT(DT_INST_PROP(n, flux_linkage_micro_webers) > 0,                               \
		     "flux-linkage-micro-webers must be > 0");                                     \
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
	BW_FITS(n, current_bandwidth_hz);                                                          \
	BW_FITS(n, observer_bandwidth_hz);                                                         \
	BW_FITS(n, pll_bandwidth_hz);                                                              \
	BW_FITS(n, excite_bandwidth_hz);                                                           \
	BUILD_ASSERT(RPM_E(n, start_acceleration_rpm_per_s) * SEQ_US < (1ULL << 35) &&             \
			     RPM_E(n, acceleration_rpm_per_s) * SEQ_US < (1ULL << 35),             \
		     "acceleration too high for the per-unit conversion");                         \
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
	const struct motor_num_cfg MOTOR_NUM_CFG(n) =                                              \
		{.cycle =                                                                          \
			 {                                                                         \
				 .rs = PMSM_PU_RESISTANCE(DT_INST_PROP(n, resistance_micro_ohms)), \
				 .ls = PMSM_PU_INDUCTANCE(                                         \
					 DT_INST_PROP(n, inductance_nano_henries)),                \
				 .bw_current = HZ_PU(n, current_bandwidth_hz),                     \
				 .bw_obs = HZ_PU(n, observer_bandwidth_hz),                        \
				 .bw_pll = HZ_PU(n, pll_bandwidth_hz),                             \
				 .bw_omega = HZ_PU(n, speed_filter_hz),                            \
				 .omega_avg_angle = DEG_ANG(n, speed_average_degrees),             \
				 .w_max = 2 * SPEED_PU(n, max_speed_rpm),                          \
				 .e_min = MV_PU(n, emf_min_millivolts),                            \
				 .i_trip = MA_PU(n, trip_current_milliamps),                       \
				 .vbus_min = MV_PU(n, vbus_min_millivolts),                        \
				 .vbus_max = MV_PU(n, vbus_max_millivolts),                        \
				 .hfi_vh = IS_HFI(n) ? MV_PU(n, hfi_voltage_millivolts) : 0,       \
				 .hfi_ks = IS_HFI(n) ? Q28S(LQ_NH(n) - LD_NH(n),                   \
							    MAX(LQ_NH(n) + LD_NH(n), 1))           \
						     : 0,                                          \
				 .hfi_w_lo = SPEED_PU(n, hfi_blend_low_rpm),                       \
				 .hfi_w_hi = SPEED_PU(n, hfi_blend_high_rpm),                      \
				 .hfi_w_off = SPEED_PU(n, hfi_off_rpm),                            \
				 .hfi_psi =                                                        \
					 PMSM_PU_FLUX(DT_INST_PROP(n, flux_linkage_micro_webers)), \
				 .hfi_k_cross = K_CROSS(n),                                        \
				 .hfi_offset =                                                     \
					 MDEG_ANG(DT_INST_PROP(n, hfi_angle_offset_millidegrees)), \
				 .hfi_map = HFI_MAP(n),                                            \
			 },                                                                        \
		 .seq =                                                                            \
			 {                                                                         \
				 .pole_pairs = PP(n),                                              \
				 .bw_speed = HZ_PU(n, speed_bandwidth_hz),                         \
				 .i_max = MA_PU(n, max_current_milliamps),                         \
				 .i_start = MA_PU(n, start_current_milliamps),                     \
				 .t_align = MS_STEPS(n, align_time_ms),                            \
				 .accel_start = ACCEL_PU(n, start_acceleration_rpm_per_s),         \
				 .w_handover = SPEED_PU(n, handover_speed_rpm),                    \
				 .accel = ACCEL_PU(n, acceleration_rpm_per_s),                     \
				 .w_max = SPEED_PU(n, max_speed_rpm),                              \
				 .hfi = IS_HFI(n) ? 1U : 0U,                                       \
				 .t_lock = MS_STEPS(n, hf_lock_time_ms),                           \
				 .i_pol = MA_PU(n, polarity_current_milliamps),                    \
				 .t_pol_ramp = MS_STEPS(n, polarity_ramp_ms),                      \
				 .t_pol_meas = MS_STEPS(n, polarity_window_ms),                    \
				 .bw_pos = POS_BW_PU(n),                                           \
				 .lag = DEG_POS(n, speed_mode_lag_degrees),                        \
				 .bw_wfb = HZ_PU(n, position_speed_filter_hz),                     \
				 .bw_obs = HZ_PU(n, speed_observer_hz),                            \
				 .bw_obs_loop = HZ_PU(n, speed_loop_observer_hz),                  \
				 .detent = HARM8(n, detent_feedforward),                           \
				 .detent_m = HARM8(n, detent_feedforward_mech),                    \
			 },                                                                        \
		 .hfi_fade_ms = DT_INST_PROP(n, hfi_fade_ms),                                      \
		 .inertia_nkgm2 = DT_INST_PROP(n, inertia_nano_kg_m2),                             \
		 .psi_uwb = DT_INST_PROP(n, flux_linkage_micro_webers),                            \
		 .ex_bw = HZ_PU(n, excite_bandwidth_hz),                                           \
		 IF_ENABLED(CONFIG_PMSM_MOTOR_TEMP, (.temp = MOTOR_TEMP_DT(n),)) };                   \
	struct motor_num MOTOR_NUM_INST(n) = {0};

DT_INST_FOREACH_STATUS_OKAY(MOTOR_NUM_DEFINE)
