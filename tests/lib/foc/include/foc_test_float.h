/*
 * SPDX-License-Identifier: MIT
 *
 * Test adapter for the float32 core: SI units are the core's own, so every
 * conversion is the identity and the float tests run unchanged.
 */

#ifndef PMSM_TEST_FOC_TEST_FLOAT_H_
#define PMSM_TEST_FOC_TEST_FLOAT_H_

#include <pmsm/foc.h>

#define FT_FIXED 0

#define FT_PI_F FOC_PI_F

/** \brief Tolerance: \p f for the float core, \p x for the fixed one. */
#define FT_TOL(f, x) (f)

/** Core scalar, angle and sin/cos types. */
typedef float ft_q;
typedef float ft_angle;
typedef struct foc_sincos ft_sincos_t;

/* SI (and plain per-unit numbers) to core values. */
static inline float ft_pu(float x)
{
	return x;
}

static inline float ft_i(float x)
{
	return x;
}

static inline float ft_v(float x)
{
	return x;
}

static inline float ft_w(float x)
{
	return x;
}

static inline float ft_ang(float rad)
{
	return rad;
}

static inline struct foc_sincos ft_sincos(float rad)
{
	return foc_sincos(rad);
}

/* Core values to SI. */
static inline float ft_si_pu(float x)
{
	return x;
}

static inline float ft_si_i(float x)
{
	return x;
}

static inline float ft_si_v(float x)
{
	return x;
}

static inline float ft_si_w(float x)
{
	return x;
}

/** \brief Angle in rad (the float core keeps it in [-pi, pi)). */
static inline float ft_si_ang(float a)
{
	return a;
}

/* Duties. */
typedef struct foc_abc ft_duty_t;

struct ft_duty {
	float a, b, c;
};

static inline struct ft_duty ft_duty_si(struct foc_abc d)
{
	return (struct ft_duty){d.a, d.b, d.c};
}

static inline struct foc_abc ft_duty_core(float a, float b, float c)
{
	return (struct foc_abc){a, b, c};
}

static inline float ft_max_duty(float d)
{
	return d;
}

/* Init helpers in SI. */
static inline void ft_pi_init(struct foc_pi *pi, float kp, float ki, float ts)
{
	foc_pi_init(pi, (struct foc_pi_gains){.kp = kp, .ki = ki}, ts);
}

static inline void ft_current_init(struct foc_current *c, float kp, float ki, float ts,
				   float max_duty, float t_adv)
{
	foc_current_init(c, (struct foc_pi_gains){.kp = kp, .ki = ki}, ts, max_duty, t_adv);
}

static inline void ft_obs_init(struct foc_obs *o, double rs, double ls, double ts, float bw_hz,
			       float i_lim, float v_lim)
{
	foc_obs_init(o, (float)rs, (float)ls, (float)ts, bw_hz, i_lim, v_lim);
}

/* Observer coefficients in SI: a, b (A/V), g_i, g_e (V/A). */
static inline double ft_obs_a(const struct foc_obs *o)
{
	return (double)o->a;
}

static inline double ft_obs_b(const struct foc_obs *o)
{
	return (double)o->b;
}

static inline double ft_obs_gi(const struct foc_obs *o)
{
	return (double)o->g_i;
}

static inline double ft_obs_ge(const struct foc_obs *o)
{
	return (double)o->g_e;
}

static inline void ft_pll_init(struct foc_pll *p, float bw_hz, double ts, float w_max, float e_min)
{
	foc_pll_init(p, foc_gains_pll(bw_hz), (float)ts, w_max, e_min);
}

/**
 * \brief Controller settings for a 3.6 ohm, 1.5 mH motor at PWM period
 *        \p ts_pwm, one step every \p div periods (split cycle above 1), duty
 *        delay 1; with HF injection (1.5 V, k_s 0.2) if \p hfi.
 */
static inline struct foc_cycle_cfg ft_cycle_cfg(double ts_pwm, unsigned int div, bool hfi)
{
	float tp = (float)ts_pwm;
	struct foc_cycle_cfg c = {
		.ts = tp * (float)div,
		.rs = 3.6f,
		.ls = 1.5e-3f,
		.max_duty = 0.95f,
		.t_adv = (div > 1U) ? (1.5f * (float)div + 1.0f) * tp : 1.5f * tp,
		.delay = 1U,
		.div = div,
		.bw_current_hz = 500.0f,
		.bw_obs_hz = 2000.0f,
		.bw_pll_hz = 150.0f,
		.bw_omega_hz = 300.0f,
		.omega_avg_angle = FOC_PI_F / 3.0f,
		.w_max = 3000.0f,
		.e_min = 0.1f,
		.i_trip = 3.0f,
		.vbus_min = 10.0f,
		.vbus_max = 30.0f,
	};

	if (hfi) {
		c.hfi_vh = 1.5f;
		c.hfi_ks = 0.2f;
		c.hfi_w_lo = 100.0f;
		c.hfi_w_hi = 200.0f;
		c.hfi_w_off = 300.0f;
		c.hfi_t_fade = 0.01f;
	}
	return c;
}

#endif /* PMSM_TEST_FOC_TEST_FLOAT_H_ */
