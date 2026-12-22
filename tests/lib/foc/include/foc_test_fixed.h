/*
 * SPDX-License-Identifier: MIT
 *
 * Test adapter for the fixed-point core: SI values (float) to per unit
 * Q3.28 and back, with the test bases below. The bases are chosen so that
 * every test value lies well inside +-8 per unit (the observer bandwidth,
 * 2 pi 2 kHz = 3.1 per unit, needs the speed base above 1600 rad/s).
 */

#ifndef PMSM_TEST_FOC_TEST_FIXED_H_
#define PMSM_TEST_FOC_TEST_FIXED_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <pmsm/foc_fixed.h>

#define FT_FIXED 1

#define FT_PI_F 3.14159265358979323846f

/** \brief Tolerance: \p f for the float core, \p x for the fixed one. */
#define FT_TOL(f, x) (x)

/** Bases: current, voltage, electrical speed; time = 1 / speed. */
#define FT_I_BASE 10.0
#define FT_V_BASE 24.0
#define FT_W_BASE 4000.0
#define FT_T_BASE (1.0 / FT_W_BASE)
#define FT_R_BASE (FT_V_BASE / FT_I_BASE)
#define FT_L_BASE (FT_R_BASE * FT_T_BASE)

#define FT_TWO_PI 6.28318530717958647692

typedef foc_q ft_q;
typedef foc_ang ft_angle;
typedef struct foc_q_sincos ft_sincos_t;

/** \brief Per unit (double) to Q3.28, rounded and saturated. */
static inline foc_q ft_q_of(double x)
{
	double r = round(x * 268435456.0);

	if (!(r < 2147483647.0)) {
		return (r == r) ? INT32_MAX : 0;
	}
	return (r <= -2147483648.0) ? INT32_MIN : (foc_q)r;
}

static inline double ft_d_of(foc_q x)
{
	return (double)x / 268435456.0;
}

/** \brief Gain of the value \p x (double), for test-built gains. */
static inline struct foc_q_gain ft_gain(double x)
{
	return foc_q_gain_ratio((int64_t)llround(x * 0x1p40), (int64_t)1 << 40);
}

static inline foc_q ft_pu(float x)
{
	return ft_q_of((double)x);
}

static inline foc_q ft_i(float x)
{
	return ft_q_of((double)x / FT_I_BASE);
}

static inline foc_q ft_v(float x)
{
	return ft_q_of((double)x / FT_V_BASE);
}

static inline foc_q ft_w(float x)
{
	return ft_q_of((double)x / FT_W_BASE);
}

static inline foc_q ft_t(double x)
{
	return ft_q_of(x / FT_T_BASE);
}

static inline foc_q ft_r(double x)
{
	return ft_q_of(x / FT_R_BASE);
}

static inline foc_q ft_l(double x)
{
	return ft_q_of(x / FT_L_BASE);
}

/** \brief Angular frequency per unit of \p hz. */
static inline foc_q ft_bw(double hz)
{
	return ft_q_of(FT_TWO_PI * hz / FT_W_BASE);
}

/** \brief Angle (rad, any value) to turns, rounded and wrapped. */
static inline foc_ang ft_ang(float rad)
{
	double t = (double)rad / FT_TWO_PI;

	t -= floor(t);
	return (foc_ang)(uint64_t)llround(t * 4294967296.0);
}

static inline struct foc_q_sincos ft_sincos(float rad)
{
	return foc_q_sincos(ft_ang(rad));
}

static inline float ft_si_pu(foc_q x)
{
	return (float)ft_d_of(x);
}

static inline float ft_si_i(foc_q x)
{
	return (float)(ft_d_of(x) * FT_I_BASE);
}

static inline float ft_si_v(foc_q x)
{
	return (float)(ft_d_of(x) * FT_V_BASE);
}

static inline float ft_si_w(foc_q x)
{
	return (float)(ft_d_of(x) * FT_W_BASE);
}

/** \brief Angle in rad, in [-pi, pi). */
static inline float ft_si_ang(foc_ang a)
{
	return (float)((double)(int32_t)a * (FT_TWO_PI / 4294967296.0));
}

/* Duties. */
typedef struct foc_duty_q16 ft_duty_t;

struct ft_duty {
	float a, b, c;
};

static inline struct ft_duty ft_duty_si(struct foc_duty_q16 d)
{
	return (struct ft_duty){(float)d.a / 65536.0f, (float)d.b / 65536.0f,
				(float)d.c / 65536.0f};
}

static inline uint16_t ft_q16(float d)
{
	double r = round((double)d * 65536.0);

	return (uint16_t)((r < 0.0) ? 0.0 : ((r > 65535.0) ? 65535.0 : r));
}

static inline struct foc_duty_q16 ft_duty_core(float a, float b, float c)
{
	return (struct foc_duty_q16){ft_q16(a), ft_q16(b), ft_q16(c)};
}

static inline uint16_t ft_max_duty(float d)
{
	return ft_q16(d);
}

/* Init helpers in SI. */
static inline void ft_pi_init(struct foc_pi *pi, float kp, float ki, float ts)
{
	foc_pi_init(pi, ft_gain((double)kp), ft_gain((double)ki * (double)ts));
}

/** \brief Current loop with \p kp in V/A, \p ki in V/(A s). */
static inline void ft_current_init(struct foc_current *c, float kp, float ki, float ts,
				   float max_duty, float t_adv)
{
	const double k = FT_I_BASE / FT_V_BASE;
	struct foc_pi_gains g = {
		.kp = ft_gain((double)kp * k),
		.ki_ts = ft_gain((double)ki * (double)ts * k),
	};

	foc_current_init(c, g, ft_max_duty(max_duty), ft_t((double)t_adv));
}

static inline double ft_gain_d(struct foc_q_gain g)
{
	return ldexp((double)g.m, -(int)g.sh);
}

static inline void ft_obs_init(struct foc_obs *o, double rs, double ls, double ts, float bw_hz,
			       float i_lim, float v_lim)
{
	foc_obs_init(o, ft_r(rs), ft_l(ls), ft_t(ts), ft_bw((double)bw_hz), ft_i(i_lim),
		     ft_v(v_lim));
}

/* Observer coefficients in SI: a, b (A/V), g_i, g_e (V/A). */
static inline double ft_obs_a(const struct foc_obs *o)
{
	return ft_gain_d(o->a);
}

static inline double ft_obs_b(const struct foc_obs *o)
{
	return ft_gain_d(o->b) / FT_R_BASE;
}

static inline double ft_obs_gi(const struct foc_obs *o)
{
	return ft_gain_d(o->g_i);
}

static inline double ft_obs_ge(const struct foc_obs *o)
{
	return ft_gain_d(o->g_e) * FT_R_BASE;
}

static inline void ft_pll_init(struct foc_pll *p, float bw_hz, double ts, float w_max, float e_min)
{
	foc_pll_init(p, foc_gains_pll(ft_bw((double)bw_hz), ft_t(ts)), ft_t(ts), ft_w(w_max),
		     ft_v(e_min));
}

/** \brief Controller settings as the float adapter's ft_cycle_cfg(), per unit. */
static inline struct foc_cycle_cfg ft_cycle_cfg(double ts_pwm, unsigned int div, bool hfi)
{
	double ts = ts_pwm * (double)div;
	struct foc_cycle_cfg c = {
		.ts = ft_t(ts),
		.rs = ft_r(3.6),
		.ls = ft_l(1.5e-3),
		.max_duty = ft_max_duty(0.95f),
		.t_adv = ft_t((div > 1U) ? (1.5 * (double)div + 1.0) * ts_pwm : 1.5 * ts_pwm),
		.delay = 1U,
		.div = div,
		.bw_current = ft_bw(500.0),
		.bw_obs = ft_bw(2000.0),
		.bw_pll = ft_bw(150.0),
		.bw_omega = ft_bw(300.0),
		.omega_avg_angle = FOC_ANG_TURNS(1.0 / 6.0),
		.omega_avg_n_max = 128U,
		.w_max = ft_w(3000.0f),
		.e_min = ft_v(0.1f),
		.i_trip = ft_i(3.0f),
		.vbus_min = ft_v(10.0f),
		.vbus_max = ft_v(30.0f),
	};

	if (hfi) {
		c.hfi_vh = ft_v(1.5f);
		c.hfi_ks = ft_pu(0.2f);
		c.hfi_w_lo = ft_w(100.0f);
		c.hfi_w_hi = ft_w(200.0f);
		c.hfi_w_off = ft_w(300.0f);
		c.hfi_fade_cycles = (uint32_t)(0.01 / ts + 0.5);
	}
	return c;
}

#endif /* PMSM_TEST_FOC_TEST_FIXED_H_ */
