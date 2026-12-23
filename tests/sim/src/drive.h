/*
 * SPDX-License-Identifier: MIT
 *
 * Full drive on the plant: foc_cycle every PWM cycle (the ISR), foc_seq every
 * div cycles (the 1 kHz motor thread), exchanging foc_cmd and foc_status as
 * in the motor device. Deterministic: no threads or timers.
 *
 * The tests talk to the drive in SI units (the float core's): settings
 * drive_cc_t / drive_sc_t, commands drive_*(), and the fields of c, s, st
 * and cmd they read. With the float core these are the core's own structs.
 * With the fixed-point core (CONFIG_PMSM_FOC_FIXED) the drive converts the
 * settings to per unit on the test bases below, runs foc_cycle_step() on
 * phase currents in ADC counts and applies its Q16 duties (as motor_fixed.c
 * does), and c, s, st, cmd are SI views of the core state refreshed after
 * every cycle and command.
 */

#ifndef PMSM_SIM_DRIVE_H_
#define PMSM_SIM_DRIVE_H_

/*
 * Split cycle (CONFIG_TEST_DRIVE_DIV > 1): the PWM runs DRIVE_SPLIT times
 * faster than the controller period drive_cc_t.ts. As a power stage with
 * the window callback: the samples of a window are stored, the held pair's
 * sets written in turn, and at the window's end foc_cycle_win() runs; its
 * pair is taken at the next window's end. Cycle counts (k, div) and plant
 * time (p.ts) are PWM periods.
 */
#define DRIVE_SPLIT CONFIG_TEST_DRIVE_DIV

/** \brief PWM cycles in \p n periods of 50 us (the tests' controller period). */
#define DRIVE_CYCLES(n) ((n) * DRIVE_SPLIT)

/**
 * \brief Tolerance \p x of a result limited by the HF noise, wider with the
 *        split cycle. The PWM runs DRIVE_SPLIT times faster at the same sense
 *        noise per sample, so the HF response per period (v_h T_PWM / L) is
 *        that much smaller; the controller sums DRIVE_SPLIT of them per step.
 *        Net: the HF angle noise grows by sqrt(DRIVE_SPLIT) (1.4 at 2); the
 *        mean is unchanged (LOG.md, S3.2).
 */
#define DRIVE_HF_TOL(x) ((DRIVE_SPLIT > 1) ? 1.5 * (x) : (x))

/**
 * \brief Skip a test whose result is a statistic of the HF noise at 1..2 rpm
 *        (stick-slip, cogging fits) above a divider of 2: at 60 kHz the HF
 *        noise is sqrt(3) times that of the 20 kHz baseline the bounds are from.
 */
#define DRIVE_SKIP_NOISY()                                                                         \
	do {                                                                                       \
		if (DRIVE_SPLIT > 2) {                                                             \
			ztest_test_skip();                                                         \
		}                                                                                  \
	} while (0)

#include <stdbool.h>
#include <stdint.h>
#include <pmsm/plant.h>

#if defined(CONFIG_PMSM_FOC_FIXED)
#include <pmsm/foc_fixed.h>
#else
#include <pmsm/foc.h>
#endif

/** \brief The power stage's side of the window callback (split cycle). */
struct drive_win {
	struct foc_abc i[FOC_DIV_MAX]; /**< The window's samples so far. */
	unsigned int k;                /**< Of them. */
	unsigned int set;              /**< Set written next. */
	unsigned int set0;             /**< Set written in the window's first period. */
	struct foc_duty_q16 pair[2];   /**< Pair being written. */
	struct foc_duty_q16 pend[2];   /**< Taken at the next window's end. */
	bool pend_new;
};

/**
 * \brief The driver side for one PWM period: store sample \p i, the duty to
 *        write now in \p q (the pair taken at a window's end first).
 *
 * \return true at a window's end: run foc_cycle_win() on w->i, then
 *         drive_win_put().
 */
static inline bool drive_win_period(struct drive_win *w, struct foc_abc i, struct foc_duty_q16 *q)
{
	bool end = w->k + 1U >= (unsigned int)DRIVE_SPLIT;

	if (w->k == 0U) {
		w->set0 = w->set;
	}
	w->i[w->k] = i;
	if (end && w->pend_new) {
		w->pair[0] = w->pend[0];
		w->pair[1] = w->pend[1];
		w->pend_new = false;
	}
	*q = w->pair[w->set & 1U];
	w->set ^= 1U;
	w->k = end ? 0U : w->k + 1U;
	return end;
}

/** \brief The step's pair \p p to the driver side; off: both sets at 50 % at once. */
static inline void drive_win_put(struct drive_win *w, const struct foc_pair *p)
{
	const struct foc_duty_q16 half = {32768U, 32768U, 32768U};

	if (p->on != 0U) {
		w->pend[0] = p->d[0];
		w->pend[1] = p->d[1];
		w->pend_new = true;
	} else {
		w->pair[0] = half;
		w->pair[1] = half;
		w->pend_new = false;
	}
}

#if defined(CONFIG_PMSM_FOC_FIXED)

#include <pmsm/foc_fixed.h>

#define DRIVE_FIXED 1

/**
 * \name Test bases of the fixed build (FIT1036 + IHM16M1, as pmsm/scale.h
 *       derives them from a devicetree): current 2048 ADC counts of 1598 uA,
 *       voltage 30 V, speed from 950 rpm x 11 pole pairs x 2 (electrical).
 * \{
 */
#define DRIVE_I_LSB  1.598e-3 /**< Current count, A. */
#define DRIVE_V_LSB  1e-3     /**< Bus-voltage count, V (sim power-stage default). */
#define DRIVE_I_BASE (2048.0 * DRIVE_I_LSB)
#define DRIVE_V_BASE 30.0
#define DRIVE_W_BASE (950.0 * 11.0 * 2.0 * 2.0 * 3.14159265358979323846 / 60.0)
/** \} */

#define DRIVE_PI_F  3.14159265f
#define DRIVE_2PI_F 6.28318531f
#define DRIVE_ADV   1.5f

/** \brief A harmonic in SI units (A, or rad for angle maps), as the float foc_harm. */
struct drive_harm {
	unsigned int n;
	float a, b;
};

/** \brief SI settings of the per-cycle controller: the fields of the float foc_cycle_cfg. */
struct drive_cc {
	float ts, rs, ls, max_duty, t_adv;
	unsigned int delay, div;
	float bw_current_hz, bw_obs_hz, bw_pll_hz, bw_omega_hz, omega_avg_angle;
	float w_max, e_min, i_trip, vbus_min, vbus_max;
	float hfi_vh, hfi_ks, hfi_w_lo, hfi_w_hi, hfi_w_off, hfi_t_fade, hfi_psi;
	float hfi_k_cross, hfi_offset;
	struct drive_harm hfi_map[FOC_HFI_MAP_MAX];
};

/** \brief SI settings of the sequencer: the fields of the float foc_seq_cfg. */
struct drive_sc {
	float ts;
	unsigned int pole_pairs;
	float j, psi, bw_speed_hz, i_max, i_start, t_align, accel_start, w_handover, accel, w_max;
	unsigned char hfi;
	float t_lock, i_pol, t_pol_ramp, t_pol_meas;
	float bw_pos_hz, lag, bw_wfb_hz, bw_obs_hz, bw_obs_loop_hz;
	struct drive_harm detent[FOC_HARM_MAX];
	struct drive_harm detent_m[FOC_SEQ_MECH_MAX];
};

/** \brief Command in SI units, as the float foc_cmd. */
struct drive_cmd {
	enum foc_state state;
	struct {
		float d, q;
	} i_ref;
	float w_forced;
	unsigned char pll_hold, hf_meas, flip;
};

typedef struct drive_cc drive_cc_t;
typedef struct drive_sc drive_sc_t;
typedef struct drive_harm drive_harm_t;
typedef struct drive_cmd drive_cmd_t;

/** \brief SI view of foc_cycle. */
struct drive_c_view {
	float hfi_level, hfi_w;
};

/** \brief SI view of foc_seq (speeds and positions mechanical, as the float core). */
struct drive_s_view {
	enum foc_state state;
	unsigned int faults;
	float pol_ratio;
	unsigned char pol_flipped, origin_set;
	float w_ref, w_obs, w_meas, pos, pos_ref, i_det, mech_off;
	struct {
		float integ;
	} speed;
	drive_cmd_t cmd;
};

/** \brief SI view of foc_status (electrical rad, rad/s). */
struct drive_st_view {
	enum foc_state state;
	unsigned int faults;
	float theta, omega, omega_f, delta;
	struct {
		float d, q;
	} i;
};

struct drive {
	struct plant p;
	struct foc_cycle fc; /**< The fixed core. */
	struct foc_speed fsp;
	struct drive_win w; /**< Split cycle: the window callback's driver side. */
	struct foc_seq fs;
	struct foc_status fst;
	struct foc_cmd fcmd;
	struct drive_c_view c; /**< SI views, read only. */
	struct drive_s_view s;
	struct drive_st_view st;
	drive_cmd_t cmd; /**< Latest command (SI); written by the test when manual. */
	unsigned int div;
	unsigned int k;
	double theta_smp;
	bool pwm;
	struct plant_abc i_add;
	float i_noise;
	uint32_t rng;
	bool manual;
};

/** \brief Tolerance: \p f with the float core, \p x with the fixed one. */
#define DRIVE_TOL(f, x) (x)

float drive_torque_constant(float psi, unsigned int pole_pairs);
float drive_wrap_pi(float x);

void drive_trip(struct drive *d, unsigned int bits);
void drive_start(struct drive *d, float w);
void drive_set_speed(struct drive *d, float w);
void drive_stop(struct drive *d);
bool drive_set_position(struct drive *d, float pos, float w);
bool drive_set_current(struct drive *d, float iq);
void drive_set_detent(struct drive *d, const drive_harm_t *h);
void drive_set_detent_mech(struct drive *d, const drive_harm_t *h);
void drive_fit_start(struct drive *d, const unsigned int *n);
void drive_fit_stop(struct drive *d, drive_harm_t *h, unsigned int *count);
void drive_fit_start_mech(struct drive *d, const unsigned int *n);
void drive_fit_stop_mech(struct drive *d, drive_harm_t *h, unsigned int *count);
void drive_mech_align_start(struct drive *d, const drive_harm_t *h);
int drive_mech_align_stop(struct drive *d, float *corr);
void drive_set_observer(struct drive *d, float hz);
void drive_set_observer_feedback(struct drive *d, float hz);
void drive_set_gains(struct drive *d, float bw_speed_hz, float bw_pos_hz);
/** \brief Move the mechanical frame back by \p k electrical periods (a new power-up). */
void drive_mech_shift(struct drive *d, unsigned int k);

#else /* float core */

#include <pmsm/foc.h>

#define DRIVE_FIXED 0
#define DRIVE_PI_F  FOC_PI_F
#define DRIVE_2PI_F FOC_2PI_F
#define DRIVE_ADV   FOC_ADVANCE_PERIODS

typedef struct foc_cycle_cfg drive_cc_t;
typedef struct foc_seq_cfg drive_sc_t;
typedef struct foc_harm drive_harm_t;
typedef struct foc_cmd drive_cmd_t;

struct drive {
	struct plant p;
	struct foc_cycle c;
	struct foc_speed sp; /**< The thread's speed average (before each sequencer step). */
	struct drive_win w;  /**< Split cycle: the window callback's driver side. */
	struct foc_seq s;
	struct foc_status st;
	struct foc_cmd cmd;     /**< Latest command, as the ISR sees it. */
	unsigned int div;       /**< PWM cycles per sequencer step. */
	unsigned int k;         /**< PWM cycle count. */
	double theta_smp;       /**< True angle at the sample the status refers to. */
	bool pwm;               /**< Power stage on (state ALIGN, IF or RUN). */
	struct plant_abc i_add; /**< Added to the sampled currents (fault injection). */
	float i_noise;          /**< Rms of Gaussian noise on each sampled current, A. */
	uint32_t rng;           /**< Noise generator state (deterministic). */
	bool manual;            /**< The test writes cmd; the sequencer does not run. */
};

#define DRIVE_TOL(f, x) (f)

static inline float drive_torque_constant(float psi, unsigned int pole_pairs)
{
	return foc_torque_constant(psi, pole_pairs);
}

static inline float drive_wrap_pi(float x)
{
	return foc_wrap_pi(x);
}

static inline void drive_trip(struct drive *d, unsigned int bits)
{
	foc_cycle_trip(&d->c, bits);
}

static inline void drive_start(struct drive *d, float w)
{
	foc_seq_start(&d->s, w);
}

static inline void drive_set_speed(struct drive *d, float w)
{
	foc_seq_set_speed(&d->s, w);
}

static inline void drive_stop(struct drive *d)
{
	foc_seq_stop(&d->s);
}

static inline bool drive_set_position(struct drive *d, float pos, float w)
{
	return foc_seq_set_position(&d->s, pos, w);
}

static inline bool drive_set_current(struct drive *d, float iq)
{
	return foc_seq_set_current(&d->s, iq);
}

static inline void drive_set_detent(struct drive *d, const drive_harm_t *h)
{
	foc_seq_set_detent(&d->s, h);
}

static inline void drive_set_detent_mech(struct drive *d, const drive_harm_t *h)
{
	foc_seq_set_detent_mech(&d->s, h);
}

static inline void drive_fit_start(struct drive *d, const unsigned int *n)
{
	foc_seq_fit_start(&d->s, n);
}

static inline void drive_fit_stop(struct drive *d, drive_harm_t *h, unsigned int *count)
{
	foc_seq_fit_stop(&d->s, h, count);
}

static inline void drive_fit_start_mech(struct drive *d, const unsigned int *n)
{
	foc_seq_fit_start_mech(&d->s, n);
}

static inline void drive_fit_stop_mech(struct drive *d, drive_harm_t *h, unsigned int *count)
{
	foc_seq_fit_stop_mech(&d->s, h, count);
}

static inline void drive_mech_align_start(struct drive *d, const drive_harm_t *h)
{
	foc_seq_mech_align_start(&d->s, h);
}

static inline int drive_mech_align_stop(struct drive *d, float *corr)
{
	return foc_seq_mech_align_stop(&d->s, corr);
}

static inline void drive_set_observer(struct drive *d, float hz)
{
	foc_seq_set_observer(&d->s, hz);
}

static inline void drive_set_observer_feedback(struct drive *d, float hz)
{
	foc_seq_set_observer_feedback(&d->s, hz);
}

static inline void drive_set_gains(struct drive *d, float bw_speed_hz, float bw_pos_hz)
{
	foc_seq_set_gains(&d->s, bw_speed_hz, bw_pos_hz);
}

static inline void drive_mech_shift(struct drive *d, unsigned int k)
{
	d->s.mech_off = foc_wrap_pi(d->s.mech_off - (float)k * FOC_2PI_F / (float)d->s.pp);
}

#endif /* CONFIG_PMSM_FOC_FIXED */

/** \brief FIT1036 on the IHM16M1 (pmsm/motors/fit1036.h), 24 V, 20 kHz, delay 1. */
extern const struct plant_params sim_motor;
/**
 * \brief Steady-speed tolerance, rad/s mechanical. The fixed drive samples the
 *        currents in ADC counts (1.6 mA): the speed ripples by +-0.016 rad/s
 *        around the exact mean (float drive, unquantised: +-3e-4).
 */
#define DRIVE_WM_TOL DRIVE_TOL(1e-3, 3e-2)

/** \brief Controller settings for the FIT1036 (see sim_motor). */
extern const drive_cc_t drive_cycle_cfg;
extern const drive_sc_t drive_seq_cfg;

void drive_init(struct drive *d, const struct plant_params *prm, const drive_cc_t *cc,
		const drive_sc_t *sc);
/** \brief One PWM cycle; with the PWM off the plant sees open phases (no current). */
void drive_cycle(struct drive *d);
void drive_run(struct drive *d, float t);
/**
 * \brief Run until the sequencer is in \p st, at most \p t_max; returns the time
 *        taken or -1. With the split cycle it runs on to the end of the window,
 *        so the controller status is that of the new command.
 */
double drive_until(struct drive *d, enum foc_state st, float t_max);
/** \brief PLL angle minus true angle at the latest sample, wrapped. */
double drive_angle_err(const struct drive *d);
/** \brief Approximately standard normal noise sample (deterministic). */
float drive_gauss(uint32_t *s);

#endif /* PMSM_SIM_DRIVE_H_ */
