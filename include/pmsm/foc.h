/*
 * SPDX-License-Identifier: MIT
 *
 * Portable FOC math core. Plain C99, float32, no Zephyr dependencies.
 *
 * Conventions:
 * - Amplitude-invariant Clarke transform: a balanced set of amplitude A
 *   maps to an alpha/beta vector of magnitude A.
 * - Park: d axis at electrical angle theta, q leads d by 90 degrees.
 * - Angles in electrical radians; speeds in rad/s; SI units throughout.
 * - Duties are 0..1, 0.5 = zero phase voltage; the power stage takes them
 *   as Q16 (foc_duty_q16()).
 *
 * The small transforms are static inline so they cost nothing in the
 * per-PWM-cycle ISR. Small aggregates of up to four floats are passed and
 * returned in FPU registers under the ARM hard-float ABI.
 *
 * Non-finite values (NaN, +-Inf) and overflow:
 * - Functions that keep state, set limits or produce duties never return
 *   NaN or Inf: foc_wrap_pi(), foc_sincos(), foc_limit_circle(),
 *   foc_q_limit(), foc_svpwm_vmax(), foc_svpwm(), foc_pi_init(),
 *   foc_pi_step(), the gain functions, foc_current_init(),
 *   foc_current_step(), the duty history, the observer and the PLL.
 *   Inputs that are NaN map to the neutral value (0, or zero voltage),
 *   +-Inf saturates. See each function.
 * - foc_torque_constant() is a plain product and propagates NaN;
 *   foc_gains_speed() rejects a non-finite or non-positive Kt.
 * - The linear transforms (Clarke, Park, their inverses, foc_duty_to_ab())
 *   propagate NaN and Inf on purpose. A NaN there comes from a broken
 *   measurement, and replacing it with 0 would hide the fault (a current
 *   read as 0 A makes the current loop raise the voltage). The per-cycle
 *   fault checks must catch it instead; write them so that NaN fails,
 *   e.g. `!(vbus >= min && vbus <= max)`, or use isfinite().
 */

#ifndef PMSM_FOC_H_
#define PMSM_FOC_H_

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Helpers used in the per-cycle path. Forced inline: at -Os (Zephyr's
 * default) GCC otherwise keeps some of them as out-of-line calls.
 */
#if defined(__GNUC__) || defined(__clang__)
#define FOC_INLINE static inline __attribute__((always_inline))
#else
#define FOC_INLINE static inline
#endif

#define FOC_PI_F        3.14159265f
#define FOC_2PI_F       6.28318531f
#define FOC_INV_2PI_F   0.159154943f
#define FOC_SQRT3_F     1.73205081f
#define FOC_INV_SQRT3_F 0.577350269f
#define FOC_SQRT3_2_F   0.866025404f

/** \brief Three-phase quantity (currents, voltages or duties). */
struct foc_abc {
	float a;
	float b;
	float c;
};

/** \brief Stationary-frame vector. */
struct foc_ab {
	float alpha;
	float beta;
};

/** \brief Rotating-frame vector. */
struct foc_dq {
	float d;
	float q;
};

/** \brief Sine and cosine of one angle. */
struct foc_sincos {
	float sin;
	float cos;
};

/**
 * \brief Clamp \p x to [\p lo, \p hi].
 *
 * Compiles to VMAXNM + VMINNM on FPv5 (Cortex-M33/M55/M7), branch-free.
 * A NaN \p x yields \p lo (IEEE 754 maxNum semantics).
 *
 * \pre lo <= hi, neither is NaN
 */
FOC_INLINE float foc_clampf(float x, float lo, float hi)
{
	return fminf(fmaxf(x, lo), hi);
}

/**
 * \brief Replace NaN with 0 and clamp to [-\p lim, \p lim].
 *
 * \pre lim >= 0, not NaN
 */
FOC_INLINE float foc_sanitizef(float x, float lim)
{
	return (x == x) ? foc_clampf(x, -lim, lim) : 0.0f;
}

/**
 * \brief Difference a - b of two unwrapped angles, each given as whole turns
 *        (modulo 2^32) plus an angle, rad (foc_status.turns and theta).
 *
 * The turn difference is exact across the 2^32 wrap as long as it is below
 * 2^31 turns; the float result has a resolution of about 1e-7 of its size.
 * Linear: NaN or Inf in an angle propagates.
 */
FOC_INLINE float foc_pos_diff(uint32_t turns_a, float theta_a, uint32_t turns_b, float theta_b)
{
	/* Modular difference, read as signed (two's complement, as on every target). */
	int32_t n = (int32_t)(turns_a - turns_b);

	return (float)n * FOC_2PI_F + (theta_a - theta_b);
}

/**
 * \brief Unwrapped angle as whole turns (modulo 2^32) plus an angle in
 *        [-pi, pi], rad: no float ever holds a large absolute angle.
 */
struct foc_pos {
	uint32_t turns;
	float theta;
};

/** \brief a - b, see foc_pos_diff(). */
FOC_INLINE float foc_pos_sub(struct foc_pos a, struct foc_pos b)
{
	return foc_pos_diff(a.turns, a.theta, b.turns, b.theta);
}

/**
 * \brief Wrap an angle to [-pi, pi].
 *
 * The error grows with |x| / 2pi (about 1e-6 rad per turn removed), so this
 * is meant for angles that are wrapped every cycle and are therefore at most
 * a little outside the range. Always returns a value in [-pi, pi]; NaN and
 * +-Inf give 0. roundf() compiles to VRINTA on FPv5.
 */
FOC_INLINE float foc_wrap_pi(float x)
{
	float r = x - FOC_2PI_F * roundf(x * FOC_INV_2PI_F);

	return foc_sanitizef(r, FOC_PI_F);
}

/** \brief Number of harmonics in a foc_harm table (detent feedforward). */
#define FOC_HARM_MAX 8U

/** \brief Highest order a foc_harm table may hold (the slot cogging of 24N22P is 24). */
#define FOC_HARM_ORDER_MAX 64U

/**
 * \brief One harmonic of a periodic function of the electrical angle:
 *        a cos(n theta) + b sin(n theta). n = 0: unused.
 */
struct foc_harm {
	unsigned int n;
	float a, b;
};

/**
 * \brief Sum of the harmonics \p h[0..FOC_HARM_MAX) at \p theta (rad).
 *
 * Non-finite coefficients count as 0 (the table is sanitised where it is
 * set, this is a second guard); a non-finite \p theta gives 0.
 */
float foc_harm_eval(const struct foc_harm *h, float theta);

/** \brief As foc_harm_eval() over the first \p count entries of \p h only. */
float foc_harm_eval_n(const struct foc_harm *h, unsigned int count, float theta);

/**
 * \brief Least-squares fit of the harmonics of a signal sampled at angles
 *        spread evenly over whole periods (e.g. at constant speed).
 *
 * foc_harm_fit_add() sums x cos(n theta) and x sin(n theta) per order;
 * foc_harm_fit_get() returns a = 2 / N sum x cos, b = 2 / N sum x sin.
 * Textbook Fourier coefficients: exact when the samples cover whole
 * periods evenly, otherwise an approximation.
 */
struct foc_harm_fit {
	unsigned int n[FOC_HARM_MAX]; /**< Orders; 0: unused. */
	float sc[FOC_HARM_MAX], ss[FOC_HARM_MAX];
	unsigned int count;
};

/** \brief Start a fit for the orders \p n[0..FOC_HARM_MAX) (0: unused). */
void foc_harm_fit_init(struct foc_harm_fit *f, const unsigned int *n);
/** \brief Add one sample; non-finite samples are skipped. */
void foc_harm_fit_add(struct foc_harm_fit *f, float theta, float x);
/** \brief The fitted harmonics (all 0 before the first sample). */
void foc_harm_fit_get(const struct foc_harm_fit *f, struct foc_harm *h);

/** \brief Largest angle foc_pos_add() adds in one call, rad (2^24 turns). */
#define FOC_POS_ADD_MAX 1.0e8f

/**
 * \brief Unwrapped angle \p p plus \p d, rad.
 *
 * \p d is clamped to +-#FOC_POS_ADD_MAX, NaN counts as 0; \p p.theta is
 * wrapped first (NaN as 0). The result's angle is in [-pi, pi], its
 * resolution that of a float of the size of \p d.
 */
FOC_INLINE struct foc_pos foc_pos_add(struct foc_pos p, float d)
{
	float x = foc_wrap_pi(p.theta) + foc_sanitizef(d, FOC_POS_ADD_MAX);
	float n = roundf(x * FOC_INV_2PI_F);

	/* |n| <= 2^24: exact in float and in int32. */
	p.turns += (uint32_t)(int32_t)n;
	p.theta = foc_wrap_pi(x - n * FOC_2PI_F);
	return p;
}

/**
 * \brief Sine and cosine of \p x, computed together.
 *
 * Range reduction to [-pi/4, pi/4] plus Taylor polynomials. Absolute error
 * below 1e-6 for |x| <= #FOC_SINCOS_MAX_ARG. No libm calls, no tables.
 * Both results are always in [-1, 1]. NaN, +-Inf and |x| above
 * #FOC_SINCOS_MAX_ARG are treated as 0 (sin = 0, cos = 1).
 */
struct foc_sincos foc_sincos(float x);

/** \brief Largest |x| that foc_sincos() reduces exactly. */
#define FOC_SINCOS_MAX_ARG 3000.0f

/** \brief Largest |x| for foc_sincos_small(), pi/4 rounded down. */
#define FOC_SINCOS_SMALL_MAX 0.785f

/**
 * \brief Sine and cosine of a small angle: the polynomials of foc_sincos()
 *        without the range reduction (same result for |x| < pi/4).
 *
 * Taylor polynomials; on |x| <= pi/4 the truncation error is < 3e-8.
 *
 * \pre |x| <= #FOC_SINCOS_SMALL_MAX (larger |x| lose accuracy; the caller
 *      clamps). NaN propagates.
 */
FOC_INLINE struct foc_sincos foc_sincos_small(float x)
{
	const float s3 = -1.0f / 6.0f;
	const float s5 = 1.0f / 120.0f;
	const float s7 = -1.0f / 5040.0f;
	const float s9 = 1.0f / 362880.0f;
	const float c2 = -1.0f / 2.0f;
	const float c4 = 1.0f / 24.0f;
	const float c6 = -1.0f / 720.0f;
	const float c8 = 1.0f / 40320.0f;
	float x2 = x * x;

	return (struct foc_sincos){
		.sin = x + x * x2 * (s3 + x2 * (s5 + x2 * (s7 + x2 * s9))),
		.cos = 1.0f + x2 * (c2 + x2 * (c4 + x2 * (c6 + x2 * c8))),
	};
}

/**
 * \brief Clarke transform (amplitude-invariant), three-input form.
 *
 * Any common-mode part of \p x is ignored, so this also turns duties into
 * line-neutral voltages.
 */
FOC_INLINE struct foc_ab foc_clarke(struct foc_abc x)
{
	return (struct foc_ab){
		.alpha = (2.0f * x.a - x.b - x.c) * (1.0f / 3.0f),
		.beta = (x.b - x.c) * FOC_INV_SQRT3_F,
	};
}

/** \brief Inverse Clarke transform; the result has zero common mode. */
FOC_INLINE struct foc_abc foc_inv_clarke(struct foc_ab x)
{
	float h = -0.5f * x.alpha;
	float k = FOC_SQRT3_2_F * x.beta;

	return (struct foc_abc){.a = x.alpha, .b = h + k, .c = h - k};
}

/** \brief Park transform: stationary to rotating frame. */
FOC_INLINE struct foc_dq foc_park(struct foc_ab x, struct foc_sincos sc)
{
	return (struct foc_dq){
		.d = x.alpha * sc.cos + x.beta * sc.sin,
		.q = x.beta * sc.cos - x.alpha * sc.sin,
	};
}

/** \brief Inverse Park transform: rotating to stationary frame. */
FOC_INLINE struct foc_ab foc_inv_park(struct foc_dq x, struct foc_sincos sc)
{
	return (struct foc_ab){
		.alpha = x.d * sc.cos - x.q * sc.sin,
		.beta = x.d * sc.sin + x.q * sc.cos,
	};
}

/**
 * \brief Limit a dq voltage to a circle of radius \p vmax, d axis first.
 *
 * d is clamped to +-vmax, q gets what is left. Use the same split for the
 * output limits of the d and q current PIs (see foc_q_limit()) so their
 * anti-windup sees the real limit.
 *
 * A NaN component becomes 0, +-Inf saturates. A NaN or negative \p vmax
 * counts as 0.
 */
struct foc_dq foc_limit_circle(struct foc_dq v, float vmax);

/**
 * \brief Room left for the q component once d is set: sqrt(vmax^2 - d^2).
 *
 * Returns 0 when |\p d| >= \p vmax, or when either argument is NaN.
 * Never Inf: the result is capped at FLT_MAX.
 */
FOC_INLINE float foc_q_limit(float d, float vmax)
{
	return fminf(sqrtf(fmaxf(vmax * vmax - d * d, 0.0f)), FLT_MAX);
}

/**
 * \brief Largest phase-voltage vector magnitude SVPWM can produce linearly.
 *
 * \param vbus DC-bus voltage.
 * \param max_duty Highest allowed duty (below 1 to leave a low-side window
 *        for current sampling); the lowest duty is 1 - max_duty.
 * \return Limit in [0, FLT_MAX]; NaN or negative inputs give 0.
 */
FOC_INLINE float foc_svpwm_vmax(float vbus, float max_duty)
{
	float m = foc_clampf(max_duty, 0.5f, 1.0f);

	return foc_clampf((2.0f * m - 1.0f) * vbus * FOC_INV_SQRT3_F, 0.0f, FLT_MAX);
}

/**
 * \brief Space-vector PWM via min/max zero-sequence injection.
 *
 * Duties are centred on 0.5 and clamped to [1 - max_duty, max_duty].
 * Inside the circle given by foc_svpwm_vmax() no clamping occurs and
 * foc_duty_to_ab() returns \p v exactly.
 *
 * Always returns duties in [0, 1]:
 * - a NaN component of \p v counts as 0, +-Inf saturates;
 * - \p vbus below #FOC_SVPWM_VBUS_MIN (or NaN) gives 0.5 on all phases,
 *   i.e. zero voltage;
 * - \p max_duty is clamped to [0.5, 1]; NaN gives 0.5 (zero voltage).
 */
struct foc_abc foc_svpwm(struct foc_ab v, float vbus, float max_duty);

/** \brief Lowest bus voltage foc_svpwm() modulates with, in volts. */
#define FOC_SVPWM_VBUS_MIN 0.1f

/** \brief Duties in Q16 (value / 65536), as the power stage takes them. */
struct foc_duty_q16 {
	uint16_t a;
	uint16_t b;
	uint16_t c;
};

/**
 * \brief One duty 0..1 as Q16, rounded to nearest.
 *
 * Saturates to [0, 65535]; NaN gives 32768 (0.5, zero voltage).
 */
FOC_INLINE uint16_t foc_q16_from_duty(float d)
{
	float x = d * 65536.0f + 0.5f;

	if (!(x >= 0.5f)) {
		return (x < 0.5f) ? 0U : 32768U;
	}
	return (x < 65535.0f) ? (uint16_t)x : 65535U;
}

/** \brief Duties 0..1 as Q16 for power_stage_set_duty(); see foc_q16_from_duty(). */
FOC_INLINE struct foc_duty_q16 foc_duty_q16(struct foc_abc d)
{
	return (struct foc_duty_q16){
		.a = foc_q16_from_duty(d.a),
		.b = foc_q16_from_duty(d.b),
		.c = foc_q16_from_duty(d.c),
	};
}

/** \brief A Q16 duty as 0..1 (exact). */
FOC_INLINE float foc_duty_from_q16(uint16_t q)
{
	return (float)q * (1.0f / 65536.0f);
}

/**
 * \brief Applied alpha/beta voltage for given duties: Clarke(d) * Vbus.
 *
 * Equals v_x = (d_x - mean(d)) * Vbus followed by Clarke, since Clarke
 * ignores the common mode.
 */
FOC_INLINE struct foc_ab foc_duty_to_ab(struct foc_abc duty, float vbus)
{
	struct foc_ab v = foc_clarke(duty);

	return (struct foc_ab){.alpha = v.alpha * vbus, .beta = v.beta * vbus};
}

/**
 * \brief Discrete PI controller with clamping anti-windup.
 *
 * Forward-Euler integrator. Limits are passed on every step so they may
 * change from cycle to cycle (e.g. the q-axis voltage limit).
 */
struct foc_pi {
	float kp;    /**< Proportional gain. */
	float ki_ts; /**< Integral gain times the sample period. */
	float integ; /**< Integrator state, in output units. */
};

/** \brief Continuous-time PI gains. */
struct foc_pi_gains {
	float kp;
	float ki;
};

/**
 * \brief Set gains and clear the integrator.
 *
 * A gain or \p ts that is negative or not finite is replaced by 0, as is a
 * product ki * ts that overflows.
 *
 * \param ts Sample period in seconds.
 */
void foc_pi_init(struct foc_pi *pi, struct foc_pi_gains g, float ts);

/**
 * \brief Set the integrator, e.g. to preload the speed PI at handover.
 *
 * NaN becomes 0, +-Inf becomes +-FLT_MAX; the next foc_pi_step() clamps it
 * to its limits.
 */
FOC_INLINE void foc_pi_reset(struct foc_pi *pi, float integ)
{
	pi->integ = foc_sanitizef(integ, FLT_MAX);
}

/**
 * \brief Run one PI step.
 *
 * The integrator moves towards a limit only until the output reaches it,
 * never further; if the proportional part alone saturates the output, the
 * integrator holds. It is always kept inside [\p lo, \p hi]. Branch-free.
 *
 * A NaN \p err counts as 0 (integrator holds), +-Inf saturates. Output and
 * integrator stay finite as long as the limits are finite, which the gain
 * functions and foc_pi_init() guarantee for the gains.
 *
 * \param err Reference minus measurement.
 * \return Output clamped to [\p lo, \p hi].
 * \pre lo <= hi, neither is NaN
 */
FOC_INLINE float foc_pi_step(struct foc_pi *pi, float err, float lo, float hi)
{
	/*
	 * With finite err and finite non-negative gains, p and the new
	 * integrator have the sign of err, so p + integ cannot be Inf - Inf.
	 * An overflow to +-Inf is clamped below.
	 */
	float e = foc_sanitizef(err, FLT_MAX);
	float p = pi->kp * e;
	float integ = pi->integ + pi->ki_ts * e;

	/*
	 * Anti-windup: the integrator may move towards a limit only until the
	 * output reaches it (integ <= hi - p), and never moves away from where
	 * it was because of that rule (if p alone already saturates, it holds).
	 */
	integ = fminf(integ, fmaxf(pi->integ, hi - p));
	integ = fmaxf(integ, fminf(pi->integ, lo - p));

	/* Also covers limits that shrank since the last step. */
	pi->integ = foc_clampf(integ, lo, hi);

	return foc_clampf(p + pi->integ, lo, hi);
}

/**
 * \brief Current PI gains by pole cancellation: Kp = L*wc, Ki = R*wc.
 *
 * The PI zero cancels the R/L pole, leaving a first-order closed loop with
 * bandwidth \p bw_hz. Keep \p bw_hz well below the PWM frequency (about
 * 1/20) for the loop delay to stay negligible.
 *
 * \param rs Phase resistance in ohm.
 * \param ls Phase inductance in henry.
 * \param bw_hz Closed-loop bandwidth in Hz.
 * \return Gains; both 0 if an input is negative or not finite, or a result
 *         overflows.
 */
struct foc_pi_gains foc_gains_current(float rs, float ls, float bw_hz);

/** \brief Ratio of speed-loop crossover to PI zero (phase margin ~76 deg). */
#define FOC_SPEED_PI_ZERO_RATIO 4.0f

/**
 * \brief Speed PI gains for the plant Kt / (J*s), output in amperes q-axis.
 *
 * Kp = J*wc/Kt puts the crossover at wc; the PI zero sits at
 * wc / #FOC_SPEED_PI_ZERO_RATIO. The input is mechanical speed in rad/s.
 * Keep \p bw_hz well below the current-loop bandwidth (about 1/10).
 *
 * \param j Rotor (plus load) inertia in kg*m^2.
 * \param kt Torque constant in Nm/A, see foc_torque_constant().
 * \param bw_hz Crossover frequency in Hz.
 * \return Gains; both 0 if \p kt is not positive, an input is negative or
 *         not finite, or a result overflows.
 */
struct foc_pi_gains foc_gains_speed(float j, float kt, float bw_hz);

/**
 * \brief Torque constant of a surface PMSM: Kt = 1.5 * p * psi.
 *
 * \param psi Permanent-magnet flux linkage in Wb (peak, per phase).
 * \param pole_pairs Number of pole pairs.
 * \return Kt in Nm/A (peak phase current); NaN or Inf if \p psi is.
 */
FOC_INLINE float foc_torque_constant(float psi, unsigned int pole_pairs)
{
	return 1.5f * (float)pole_pairs * psi;
}

/**
 * \brief d/q current controller: Park, two PIs, voltage limit, SVPWM.
 *
 * The d PI is limited to +-vmax and the q PI to foc_q_limit(vd, vmax), with
 * vmax = foc_svpwm_vmax(vbus, max_duty), so both anti-windups see the real
 * circle and d has priority. No decoupling feed-forward: the PI treats the
 * cross-coupling and the back-EMF as disturbances.
 *
 * The inverse Park uses the angle advanced by omega * t_adv. The duty
 * written now acts during the next PWM period, whose centre lies 1.5
 * periods after the sample, so t_adv = 1.5 * ts compensates the rotation
 * during that delay.
 */
struct foc_current {
	struct foc_pi d;        /**< d-axis PI, output in volts. */
	struct foc_pi q;        /**< q-axis PI, output in volts. */
	float max_duty;         /**< Highest duty, see foc_svpwm(). */
	float t_adv;            /**< Angle advance time for the inverse Park, s. */
	struct foc_dq i;        /**< Measured current of the last step (may be NaN). */
	struct foc_dq v;        /**< Voltage command of the last step, always finite. */
	float theta_v;          /**< Advanced angle of the last inverse Park, rad (not wrapped). */
	struct foc_sincos sc_v; /**< foc_sincos(theta_v). */
};

/** \brief Angle advance for a one-period duty delay, in PWM periods. */
#define FOC_ADVANCE_PERIODS 1.5f

/**
 * \brief Set gains, limits and advance; clear the integrators.
 *
 * \param g Current PI gains, see foc_gains_current(); used for d and q.
 * \param ts Sample period in seconds.
 * \param max_duty Highest duty, clamped to [0.5, 1]; NaN gives 0.5 (no
 *        voltage).
 * \param t_adv Angle advance time in seconds, usually
 *        #FOC_ADVANCE_PERIODS * \p ts; negative or not finite gives 0.
 */
void foc_current_init(struct foc_current *c, struct foc_pi_gains g, float ts, float max_duty,
		      float t_adv);

/** \brief Clear both integrators, e.g. when the PWM is switched off. */
FOC_INLINE void foc_current_reset(struct foc_current *c)
{
	foc_pi_reset(&c->d, 0.0f);
	foc_pi_reset(&c->q, 0.0f);
	c->v = (struct foc_dq){0};
}

/**
 * \brief Run one current-loop step.
 *
 * Always returns duties in [1 - max_duty, max_duty]. A NaN current makes
 * the PIs hold (the per-cycle fault check must catch it, see the header
 * comment); a NaN or too low \p vbus gives zero voltage. A NaN speed
 * counts as 0 (no advance); the advance omega * t_adv is clamped to
 * +-pi. \p theta is expected wrapped to [-pi, pi]: beyond
 * #FOC_SINCOS_MAX_ARG, or NaN, it counts as 0 (foc_sincos()).
 *
 * \param i_abc Measured phase currents, A.
 * \param vbus Measured DC-bus voltage, V.
 * \param theta Electrical angle of the d axis at the sample, rad, wrapped.
 * \param omega Electrical speed, rad/s (for the angle advance).
 * \param ref Current reference, A.
 * \return Duties for the next PWM period.
 */
struct foc_abc foc_current_step(struct foc_current *c, struct foc_abc i_abc, float vbus,
				float theta, float omega, struct foc_dq ref);

/**
 * \brief Current-loop step up to the voltage vector, for callers that add to
 *        it before the SVPWM (HF injection).
 *
 * As foc_current_step(), but takes the current in alpha/beta and the
 * voltage limit \p vmax (the PI limits; negative or NaN gives 0), and
 * returns the voltage command in alpha/beta instead of duties. Stores the
 * advanced angle and its sin/cos in theta_v and sc_v.
 *
 * \return Voltage, always finite, |v| <= vmax.
 */
struct foc_ab foc_current_step_ab(struct foc_current *c, struct foc_ab i_ab, float vmax,
				  float theta, float omega, struct foc_dq ref);

/**
 * \brief As foc_current_step_ab() with \p sc = foc_sincos(\p theta) given
 *        (the PLL's, when it has the same angle).
 */
struct foc_ab foc_current_step_sc(struct foc_current *c, struct foc_ab i_ab, float vmax,
				  float theta, struct foc_sincos sc, float omega,
				  struct foc_dq ref);

/** \brief Longest duty-to-sample delay foc_duty_hist supports, in PWM periods. */
#define FOC_DUTY_DELAY_MAX 2U

/**
 * \brief Entries in the duty and HF injection histories: a ring, power of two
 *        above #FOC_DUTY_DELAY_MAX (a push moves an index, not the array).
 */
#define FOC_DUTY_RING 4U

/**
 * \brief History of written duties, to pair each sample with the duty that
 *        was applied during the PWM period before it.
 *
 * A duty written in cycle k is applied \p delay periods later (1 on the
 * hardware: latched at the next update event). The period that ends at
 * sample k therefore ran on the duty written in cycle k - 1 - delay.
 *
 * Per cycle: foc_duty_hist_applied() before the observer step, then
 * foc_duty_hist_push() with the new duty.
 */
struct foc_duty_hist {
	struct foc_abc d[FOC_DUTY_RING]; /**< Ring; d[w] is the latest push. */
	unsigned int w;                  /**< Index of the latest push. */
	unsigned int delay;              /**< The applied duty is delay pushes older. */
};

/**
 * \brief Set the delay and fill the history with 0.5 (zero voltage).
 *
 * \p delay above #FOC_DUTY_DELAY_MAX is clamped.
 */
void foc_duty_hist_init(struct foc_duty_hist *h, unsigned int delay);

/** \brief Duty applied during the PWM period that ended at the latest sample. */
FOC_INLINE struct foc_abc foc_duty_hist_applied(const struct foc_duty_hist *h)
{
	return h->d[(h->w - h->delay) & (FOC_DUTY_RING - 1U)];
}

/** \brief Record the duty written in this cycle. */
FOC_INLINE void foc_duty_hist_push(struct foc_duty_hist *h, struct foc_abc duty)
{
	h->w = (h->w + 1U) & (FOC_DUTY_RING - 1U);
	h->d[h->w] = duty;
}

/**
 * \brief Luenberger observer for current and back-EMF in the alpha/beta frame.
 *
 * Model over one PWM period (voltage v constant in the stationary frame,
 * back-EMF e rotating at the electrical speed omega):
 *
 *   i[k] = a i[k-1] + b (v - e_mid),   a = exp(-R ts / L), b = (1 - a) / R
 *   e[k] = Rot(omega ts) e[k-1],       e_mid = Rot(omega ts / 2) e[k-1]
 *
 * This is the exact zero-order-hold solution of L di/dt = v - R i - e with
 * the back-EMF taken at mid-period. Each step predicts with the model and
 * corrects with the prediction error r = i - i_pred:
 *
 *   i_hat = i_pred + g_i r,   e_hat = e_pred - g_e r
 *
 * With omega = 0 the error dynamics have the characteristic polynomial
 * z^2 - ((1 - g_i) a + 1 - g_e b) z + (1 - g_i) a; foc_obs_init() places
 * both roots at z = exp(-2 pi bw ts). The rotating EMF model removes the
 * steady-state angle lag at constant speed when omega is right.
 *
 * For a surface PMSM e = omega psi (-sin(theta), cos(theta)), so the PLL
 * (foc_pll) gets the angle from e_hat.
 *
 * All state stays finite and within the limits given to foc_obs_init().
 */
struct foc_obs {
	float a;           /**< Current-model pole exp(-R ts / L). */
	float b;           /**< Voltage-to-current gain (1 - a) / R, A/V. */
	float g_i;         /**< Current correction gain. */
	float g_e;         /**< Back-EMF correction gain, V/A. */
	float ts_half;     /**< Half the sample period, s. */
	float i_lim;       /**< Clamp for the estimated current, A. */
	float v_lim;       /**< Clamp for the voltage input and the EMF, V. */
	struct foc_ab i;   /**< Estimated current at the latest sample, A. */
	struct foc_ab e;   /**< Estimated back-EMF at the latest sample, V. */
	struct foc_ab err; /**< Prediction error i - i_pred of the latest step, A. */
};

/**
 * \brief Compute the model and gains from motor parameters; clear the state.
 *
 * Keep \p bw_hz well above R / (2 pi L) and the electrical frequency at
 * top speed, and well below 1 / (2 pi ts).
 *
 * \param rs Phase resistance in ohm (0 allowed).
 * \param ls Phase inductance in henry.
 * \param ts Sample period in seconds.
 * \param bw_hz Error-dynamics bandwidth (double pole) in Hz.
 * \param i_lim Current clamp, A; a few times the largest phase current.
 * \param v_lim Voltage clamp, V; at least the bus voltage.
 *
 * If an input is negative, zero where it must be positive, not finite, or
 * makes a coefficient non-finite, the observer is inert: all coefficients
 * are 0 and the estimates stay 0.
 */
void foc_obs_init(struct foc_obs *o, float rs, float ls, float ts, float bw_hz, float i_lim,
		  float v_lim);

/** \brief Clear the estimates, e.g. when the PWM is switched off. */
FOC_INLINE void foc_obs_reset(struct foc_obs *o)
{
	o->i = (struct foc_ab){0};
	o->e = (struct foc_ab){0};
	o->err = (struct foc_ab){0};
}

/**
 * \brief Run one observer step.
 *
 * A NaN current component counts as zero prediction error (the estimate
 * coasts on the model); the error is clamped to +-2 i_lim. NaN voltage
 * components count as 0, +-Inf saturates at v_lim. A NaN speed counts as
 * 0; the rotation per step is clamped to +-2 #FOC_SINCOS_SMALL_MAX (pi/2).
 *
 * \param i Measured current at this sample, see foc_clarke().
 * \param v Voltage applied during the period that ended at this sample,
 *        see foc_duty_hist_applied() and foc_duty_to_ab().
 * \param omega Electrical speed estimate, rad/s (usually foc_pll.omega).
 * \return Estimated back-EMF at this sample, always finite.
 */
struct foc_ab foc_obs_step(struct foc_obs *o, struct foc_ab i, struct foc_ab v, float omega);

/**
 * \brief Phase-locked loop that extracts angle and speed from the back-EMF.
 *
 * Per step the angle is advanced by omega * ts to the new sample, then the
 * EMF is turned into the rotor frame at that angle. For a surface PMSM
 * e_d = -|e| sin(theta - theta_hat) * sign(omega), so the angle error is
 *
 *   err = -e_d * sign(omega_hat) / max(|e|, e_min)  ~  sin(theta - theta_hat)
 *
 * normalised so the loop gain does not depend on speed. A PI turns it into
 * the speed estimate. Lock at theta_hat = theta + pi is unstable as long as
 * the sign of omega_hat is right.
 *
 * A phase detector alone can stay out of lock when omega_hat starts far
 * from omega (e.g. with the wrong sign), because the error then averages
 * to almost zero. A frequency detector aids it: with e_dq the EMF in the
 * frame of theta_hat, whose rotation per step is omega_hat ts,
 *
 *   f_err = (e_dq_prev x e_dq) / (max(|e|, e_min)^2 ts)
 *         ~ sin((omega - omega_hat) ts) / ts
 *
 * is the speed error whatever the angle error. It is added to the
 * integrator with the gain k_f = #FOC_PLL_FLL_RATIO * Kp. It is zero at
 * constant speed in lock (no bias), and falls off with |e|^2 below e_min
 * (no pull towards 0 without EMF). Below
 * |e| = e_min the gain falls off with |e|, which keeps noise at standstill
 * from driving the estimate.
 */
struct foc_pll {
	struct foc_pi pi;     /**< Angle error (rad) to electrical speed (rad/s). */
	float ts;             /**< Sample period, s. */
	float w_max;          /**< Speed estimate limit, rad/s electrical. */
	float e_min;          /**< EMF magnitude below which the gain is reduced, V. */
	float theta;          /**< Angle estimate at the latest sample, wrapped. */
	float omega;          /**< Speed estimate, rad/s electrical. */
	float err;            /**< Normalised angle error of the latest step, [-1, 1]. */
	float f_err;          /**< Speed error seen by the frequency aid, rad/s. */
	float k_f_ts;         /**< Frequency-aid gain times ts. */
	float inv_ts;         /**< 1 / ts, 1/s. */
	struct foc_dq e_prev; /**< EMF of the previous step, in its PLL frame. */
	struct foc_sincos sc; /**< sin/cos of sc_theta, from the latest EMF step (for reuse). */
	float sc_theta;       /**< The angle sc belongs to. */
	float e_mag;          /**< |e| of the latest EMF step, V (NaN if e was not finite). */
};

/** \brief Frequency-aid gain of the PLL relative to its Kp. */
#define FOC_PLL_FLL_RATIO 0.25f

/**
 * \brief PLL gains for a critically damped loop: Kp = 2 wn, Ki = wn^2.
 *
 * Closed loop (Kp s + Ki) / (s^2 + Kp s + Ki) with natural frequency
 * wn = 2 pi \p bw_hz. Steady-state angle error under a constant electrical
 * acceleration alpha is alpha / wn^2. Keep \p bw_hz well below the
 * observer bandwidth.
 *
 * \return Gains; both 0 if \p bw_hz is negative or not finite, or a result
 *         overflows.
 */
struct foc_pi_gains foc_gains_pll(float bw_hz);

/**
 * \brief Set gains and limits; angle, speed and integrator start at 0.
 *
 * A \p ts, \p w_max or \p e_min that is negative or not finite is replaced
 * by 0 (gains as in foc_pi_init()).
 *
 * \param w_max Speed estimate limit, rad/s electrical.
 * \param e_min EMF magnitude in volts below which the loop gain falls off.
 */
void foc_pll_init(struct foc_pll *p, struct foc_pi_gains g, float ts, float w_max, float e_min);

/**
 * \brief Preload angle and speed, e.g. from the forced angle at startup.
 *
 * \p theta is wrapped (NaN gives 0) and \p omega clamped to +-w_max (NaN
 * gives 0); the integrator takes \p omega.
 */
void foc_pll_reset(struct foc_pll *p, float theta, float omega);

/**
 * \brief Run one PLL step on the back-EMF estimate of this sample.
 *
 * Updates theta, omega and err; all stay finite. A non-finite \p e counts
 * as zero angle error (the estimate coasts at the last speed).
 */
void foc_pll_step(struct foc_pll *p, struct foc_ab e);

/**
 * \brief Run one PLL step on an angle error measured against a known axis.
 *
 * For error signals that are not an EMF, e.g. the HF-injection error of
 * foc_hfi_error(): \p err ~ (rotor angle - \p theta_ref), with \p theta_ref
 * the axis the measurement was made in (it may lag the PLL by a few
 * cycles). The loop error is err + (theta_ref - theta) after this step's
 * advance, the difference taken modulo pi (to +-pi/2, the period of an HF
 * error), limited to [-1, 1]. No frequency aid (f_err = 0), no
 * direction flip: the error has the same sign in both directions.
 *
 * Updates theta, omega and err; all stay finite. A non-finite \p err or
 * \p theta_ref counts as zero angle error (the estimate coasts).
 */
void foc_pll_step_err(struct foc_pll *p, float err, float theta_ref);

/**
 * \brief Run one PLL step on a blend of the EMF and an external angle error.
 *
 * Loop error = w * (err + wrap(theta_ref - theta)) + (1 - w) * EMF error,
 * frequency aid scaled by (1 - w). \p w = 0 is foc_pll_step(), w = 1 is
 * foc_pll_step_err() (except that the EMF history keeps updating).
 *
 * \param w Weight of the external error, clamped to [0, 1]; NaN gives 0.
 *        A non-finite \p err or \p theta_ref also gives w = 0.
 */
void foc_pll_step_mix(struct foc_pll *p, struct foc_ab e, float err, float theta_ref, float w);

/**
 * \brief Square-wave HF injection along the estimated d axis: injection
 *        sign, sample split and demodulation (one call each per cycle).
 *
 * Every period a voltage +-vh is added along the injection axis, the sign
 * alternating every period (f_h = f_PWM / 2). Each sample k is split
 * using the previous one:
 *
 * - fundamental = (i[k] + i[k-1]) / 2 while injecting (the square-wave
 *   ripple cancels), else i[k];
 * - HF response  di = s * (i[k] - i[k-1]), s the sign of the voltage
 *   applied during the period that ended at sample k (written
 *   delay + 1 cycles earlier, see foc_duty_hist).
 *
 * With the injection axis phi, the rotor's low-inductance (d) axis at
 * theta and S, D the mean and half-difference of 1/L_d and 1/L_q, the
 * response in the injection frame is (rotor at rest)
 *
 *   di_par  = vh ts S (1 + k_s cos 2(theta - phi))
 *   di_perp = vh ts D sin 2(theta - phi),   k_s = D / S = (L_q - L_d) / (L_q + L_d)
 *
 * and foc_hfi_error() returns
 *
 *   eps = (1 + k_s) / (2 k_s) * di_perp / di_par
 *       = (1 + k_s) / 2 * sin 2x / (1 + k_s cos 2x),   x = theta - phi
 *
 * which has slope 1 at x = 0 (eps ~ x, the scale of the EMF PLL error),
 * does not depend on vh or the bus voltage, and is 0 at x = +-pi/2 too:
 * the lock is ambiguous by pi (polarity is resolved separately).
 *
 * Use per cycle: foc_hfi_split() on the sample, then foc_hfi_error()
 * (when hf_valid), then foc_hfi_inject() with the axis of the voltage
 * written in this cycle.
 */
struct foc_hfi {
	/** Injections written in the last cycles: a ring, h[w] the latest. */
	struct foc_hfi_entry {
		float u;              /**< Signed amplitude, V (0: none). */
		float theta;          /**< Injection axis, rad, wrapped. */
		struct foc_sincos sc; /**< sin/cos of theta. */
	} h[FOC_DUTY_RING];
	unsigned int w;       /**< Index of the latest injection. */
	unsigned int delay;   /**< As foc_duty_hist.delay. */
	float k_eps;          /**< (1 + k_s) / (2 k_s); 0 disables the error. */
	float di_min;         /**< Smallest di_par per volt of injection for a valid error, A/V. */
	float u_prev;         /**< Amplitude applied in the period before the last one. */
	struct foc_ab i_prev; /**< Previous sample, A. */
	unsigned char have_prev; /**< i_prev is valid. */
	unsigned char pos;       /**< Sign of the next injection: 1 positive. */
};

/** \brief Largest |k_s| foc_hfi accepts; beyond it the error is disabled. */
#define FOC_HFI_KS_MAX 0.9f
/** \brief Smallest |k_s| foc_hfi accepts. */
#define FOC_HFI_KS_MIN 0.01f

/** \brief Orders in the HF angle map (foc_cycle_cfg.hfi_map), each a sin/cos per cycle. */
#define FOC_HFI_MAP_MAX 4U

/** \brief Largest |HF angle correction| the controller applies, rad electrical (30 deg). */
#define FOC_HFI_CORR_MAX 0.5236f
/** Points per electrical period of the tabulated HF angle map (linear interpolation). */
#define FOC_HFI_TAB_N    128U

/** \brief Result of foc_hfi_split(). */
struct foc_hfi_split {
	struct foc_ab fund; /**< Fundamental current, A. */
	struct foc_ab hf;   /**< HF response of the last period (sign-weighted difference), A. */
	/** hf is valid: injection on in the last period and a previous sample. */
	unsigned char hf_valid;
};

/**
 * \brief Set the saliency, delay and validity threshold; clear the history.
 *
 * \param ks Saliency ratio (L_q - L_d) / (L_q + L_d), sign included. If
 *        |k_s| is outside [#FOC_HFI_KS_MIN, #FOC_HFI_KS_MAX] or not finite,
 *        foc_hfi_error() always returns 0.
 * \param delay Duty-to-sample delay, periods; clamped to #FOC_DUTY_DELAY_MAX.
 * \param di_min Smallest along-axis response accepted per volt of the
 *        injection amplitude, A/V (e.g. a quarter of ts / L_q), so the
 *        threshold follows a fade; negative or not finite gives 0 (any
 *        positive response).
 */
void foc_hfi_init(struct foc_hfi *h, float ks, unsigned int delay, float di_min);

/** \brief Clear the history and the previous sample (e.g. leaving STOP). */
void foc_hfi_reset(struct foc_hfi *h);

/** \brief The injection applied during the period that ended at the latest sample. */
FOC_INLINE const struct foc_hfi_entry *foc_hfi_cur(const struct foc_hfi *h)
{
	return &h->h[(h->w - h->delay) & (FOC_DUTY_RING - 1U)];
}

/**
 * \brief Split the sample of this cycle into fundamental and HF response.
 *
 * NaN in \p i propagates to the outputs (as in the transforms) so the
 * fault checks see it; the stored previous sample does too until the next
 * finite one.
 */
FOC_INLINE struct foc_hfi_split foc_hfi_split(struct foc_hfi *h, struct foc_ab i)
{
	struct foc_hfi_split r = {.fund = i, .hf = {0.0f, 0.0f}, .hf_valid = 0U};
	float u = foc_hfi_cur(h)->u;

	if (h->have_prev != 0U) {
		if (u != 0.0f || h->u_prev != 0.0f) {
			r.fund.alpha = 0.5f * (i.alpha + h->i_prev.alpha);
			r.fund.beta = 0.5f * (i.beta + h->i_prev.beta);
		}
		if (u != 0.0f) {
			float s = (u > 0.0f) ? 1.0f : -1.0f;

			r.hf.alpha = s * (i.alpha - h->i_prev.alpha);
			r.hf.beta = s * (i.beta - h->i_prev.beta);
			r.hf_valid = 1U;
		}
	}
	h->u_prev = u;
	h->i_prev = i;
	h->have_prev = 1U;
	return r;
}

/**
 * \brief Normalised angle error from an HF response already in the frame of
 *        its injection axis (d along, q across), for one amplitude \p u.
 *
 * The core of foc_hfi_error(); the split cycle (foc_cycle_slow()) sums the
 * responses of a window, each in its own frame, and calls this.
 *
 * \return eps in [-1, 1]; 0 if d.d <= di_min |u| (or not finite), or the
 *         saliency was rejected.
 */
FOC_INLINE float foc_hfi_eps(const struct foc_hfi *h, struct foc_dq d, float u)
{
	/* NaN-aware: a NaN par fails the comparison. */
	if (!(d.d > h->di_min * fabsf(u) && d.d <= FLT_MAX)) {
		return 0.0f;
	}
	return foc_sanitizef(h->k_eps * d.q / d.d, 1.0f);
}

/**
 * \brief Normalised angle error from the HF response of foc_hfi_split().
 *
 * Demodulates \p hf in the axis that was injected during the period it
 * came from (kept in the history), so the result is eps ~ rotor angle
 * minus that axis; pass foc_hfi_axis() as theta_ref to foc_pll_step_err().
 *
 * \return eps in [-1, 1]; 0 if di_par < di_min |u| (or not positive), the
 *         saliency was rejected, or \p hf is not finite.
 */
FOC_INLINE float foc_hfi_error(const struct foc_hfi *h, struct foc_ab hf)
{
	const struct foc_hfi_entry *e = foc_hfi_cur(h);

	return foc_hfi_eps(h, foc_park(hf, e->sc), e->u);
}

/**
 * \brief Injection voltage applied during the period that ended at the
 *        latest sample, alpha/beta: subtract it from the applied voltage to
 *        get the fundamental.
 */
FOC_INLINE struct foc_ab foc_hfi_applied(const struct foc_hfi *h)
{
	const struct foc_hfi_entry *e = foc_hfi_cur(h);

	return (struct foc_ab){.alpha = e->u * e->sc.cos, .beta = e->u * e->sc.sin};
}

/** \brief Injection axis of the period that ended at the latest sample, rad. */
FOC_INLINE float foc_hfi_axis(const struct foc_hfi *h)
{
	return foc_hfi_cur(h)->theta;
}

/**
 * \brief This cycle's injection voltage, to add to the voltage written now.
 *
 * Alternates the sign every call and records amplitude and axis for the
 * split and the demodulation delay + 1 cycles later.
 *
 * \param theta Injection axis (the estimated d axis of the voltage written
 *        in this cycle), rad; not finite gives 0.
 * \param sc foc_sincos(theta), passed in because the caller has it.
 * \param vh Amplitude, V; 0 (or negative, not finite) injects nothing. The
 *        sign still alternates so a fade keeps the pairing.
 * \return The voltage +-vh along \p theta, in alpha/beta; always finite.
 */
FOC_INLINE struct foc_ab foc_hfi_inject(struct foc_hfi *h, float theta, struct foc_sincos sc,
					float vh)
{
	float a = (vh > 0.0f) ? fminf(vh, FLT_MAX) : 0.0f;
	float u = (h->pos != 0U) ? a : -a;

	/* sin/cos come in from the caller: guard them like theta. */
	if (!(fabsf(sc.sin) <= 1.0f && fabsf(sc.cos) <= 1.0f)) {
		sc = (struct foc_sincos){.sin = 0.0f, .cos = 1.0f};
		u = 0.0f;
	}
	h->w = (h->w + 1U) & (FOC_DUTY_RING - 1U);
	h->h[h->w].u = u;
	h->h[h->w].theta = foc_wrap_pi(theta);
	h->h[h->w].sc = sc;
	h->pos = (h->pos != 0U) ? 0U : 1U;
	return (struct foc_ab){.alpha = u * sc.cos, .beta = u * sc.sin};
}

/**
 * \brief Model of the voltage the bridge does not deliver (v5, W3.1): dead
 *        time per leg from the leg current at its two edges, and the drop
 *        across the on-resistances and the shunt.
 *
 * The voltage at the motor is
 *
 *   v = Clarke(d) vbus + foc_bridge_dead_time() + foc_bridge_drop()
 *
 * Use it to correct the voltage an estimator sees (the resistance estimator
 * of v5); the drive does not compensate its duties with it.
 *
 * Timing as on the hardware and in the plant: the period starts at the
 * current sample in the middle of the all-low time; leg x rises at
 * (1 - d_x) / 2 and falls at (1 + d_x) / 2 of the period. While both
 * switches of a leg are off the current picks the node: a current out of
 * the leg delays the rise by t_dead, a current into the leg delays the fall,
 * linearly in between within +-i_dead. The leg so loses
 *
 *   vbus t_dead / ts (g(i_rise) + g(i_fall)) / 2,   g(i) = clamp(i / i_dead, -1, 1)
 *
 * and the whole pulse if it is shorter than the rise delay. The currents at
 * the edges follow from the samples at the start and the end of the period
 * and the switching pattern: within the period the flux changes by the
 * instantaneous phase voltage, with the nodes as they switched (delays
 * included), minus R i and the EMF: e + R i0 is taken constant over the
 * period and set so the current ends at the second sample, R (i - i0)
 * enters to first order. The flux goes to currents through L_d and L_q in
 * the rotor frame. The edges are walked
 * in time order, twice: the second pass has this period's dead-time
 * voltage in the balance. Near zero current the HF and PWM ripple put the
 * two edges of a leg on opposite sides, and the loss fades: the dead time
 * then looks like a resistance. The leg with the lowest duty switches
 * around the all-high zero vector, where the current is flat: its edges
 * see the same current, so it gets no smoothing from the ripple, only
 * from i_dead.
 *
 * Not modelled: the EMF changing within the period, the saturation of L_d
 * and L_q, a low-side pulse shorter than the dead time (duty near 1; the
 * maximum duty prevents it).
 */
struct foc_bridge {
	float k[3];       /**< t_dead / ts per leg. */
	float t_dead[3];  /**< Dead time per leg, s. */
	float inv_i_dead; /**< 1 / i_dead, 1/A; 0 = hard sign. */
	float r_hs[3];    /**< High-side on-resistance per leg at t_ref, ohm. */
	float r_ls[3];    /**< Low-side on-resistance per leg at t_ref, ohm. */
	float r_sh[3];    /**< Shunt per leg, ohm. */
	float alpha;      /**< Temperature coefficient of the on-resistances, 1/K. */
	float t_ref;      /**< Board temperature of r_hs and r_ls, deg C. */
	float rs;         /**< Phase resistance (winding and bridge) for the ripple, ohm. */
	float inv_ld;     /**< 1 / L_d, 1/H; 0 = ideal bridge. */
	float inv_lq;     /**< 1 / L_q, 1/H. */
	float ts;         /**< PWM period, s. */
};

/** \brief Parameters of foc_bridge_init(), SI units. */
struct foc_bridge_params {
	/** Effective dead time per edge of legs a, b, c, s; 0 .. ts / 10. */
	float t_dead[3];
	/**
	 * Leg current up to which the node only partly follows the current
	 * during the dead time (node capacitance), A; 0 = hard sign.
	 */
	float i_dead;
	float r_hs[3];    /**< High-side on-resistance per leg at t_ref, ohm. */
	float r_ls[3];    /**< Low-side on-resistance per leg at t_ref, ohm. */
	float r_shunt[3]; /**< Low-side shunt per leg, ohm (no temperature coefficient). */
	float alpha;      /**< Temperature coefficient of r_hs and r_ls, 1/K; |alpha| <= 0.1. */
	float t_ref;      /**< Board temperature at which r_hs and r_ls hold, deg C. */
	float ld;         /**< Incremental d inductance for the ripple, H. */
	float lq;         /**< Incremental q inductance for the ripple, H. */
	/**
	 * Phase resistance, winding and bridge, for the ripple, ohm (the
	 * nominal value; 0 = ignore). rs ts < min(ld, lq) / 2.
	 */
	float rs;
	float ts; /**< PWM period, s; #FOC_BRIDGE_TS_MIN .. #FOC_BRIDGE_TS_MAX. */
};

/** \brief PWM period range foc_bridge_init() accepts, s. */
#define FOC_BRIDGE_TS_MIN   1e-7f
/** \brief See #FOC_BRIDGE_TS_MIN. */
#define FOC_BRIDGE_TS_MAX   1e-2f
/** \brief Largest resistance foc_bridge_init() accepts, ohm. */
#define FOC_BRIDGE_R_MAX    1000.0f
/** \brief Smallest inductance foc_bridge_init() accepts, H. */
#define FOC_BRIDGE_L_MIN    1e-7f
/** \brief Bus voltage limit of the bridge model, V; larger values saturate. */
#define FOC_BRIDGE_VBUS_MAX 1000.0f
/** \brief Current limit of the bridge model, A; larger values saturate. */
#define FOC_BRIDGE_I_MAX    1000.0f
/** \brief Board temperature range of foc_bridge_drop(), deg C; outside saturates. */
#define FOC_BRIDGE_T_MIN    (-60.0f)
/** \brief See #FOC_BRIDGE_T_MIN. */
#define FOC_BRIDGE_T_MAX    200.0f

/**
 * \brief Set the bridge model from its parameters.
 *
 * \return true if every parameter is finite and in range; otherwise the
 *         model is set to an ideal bridge (both functions return 0) and
 *         false is returned.
 */
bool foc_bridge_init(struct foc_bridge *b, const struct foc_bridge_params *p);

/** \brief One PWM period, the input of foc_bridge_dead_time(). */
struct foc_bridge_period {
	struct foc_abc duty;  /**< Duties applied during the period, 0..1. */
	struct foc_ab i0;     /**< Current at the start of the period (its sample), A. */
	struct foc_ab i1;     /**< Current at the end of the period (the next sample), A. */
	struct foc_sincos sc; /**< sin/cos of the rotor d axis (for L_d, L_q). */
	float vbus;           /**< Bus voltage, V. */
};

/**
 * \brief Mean voltage the dead time adds during one period, alpha/beta.
 *
 * Always finite: NaN currents and voltages count as 0, a NaN duty as a
 * leg that does not switch, +-Inf saturates (#FOC_BRIDGE_I_MAX,
 * #FOC_BRIDGE_VBUS_MAX); sin/cos out of [-1, 1] count as the axis at 0.
 * Each leg contributes at most vbus t_dead / ts, or its pulse.
 *
 * \return The voltage to add to Clarke(d) vbus, V (opposes the current).
 */
struct foc_ab foc_bridge_dead_time(const struct foc_bridge *b, const struct foc_bridge_period *in);

/**
 * \brief Mean voltage the on-resistances and shunts add, alpha/beta.
 *
 * Leg x conducts through its high side for d_x of the period and through
 * its low side and shunt for the rest:
 *
 *   -i_x (d_x r_hs (1 + alpha dT) + (1 - d_x) (r_ls (1 + alpha dT) + r_shunt))
 *
 * with dT = t_pcb - t_ref. With equal legs and one resistance r this is
 * -r i, whatever the duties.
 *
 * Always finite: a NaN current counts as 0, a NaN duty as 0.5, a NaN
 * temperature as t_ref; larger values saturate (#FOC_BRIDGE_I_MAX,
 * #FOC_BRIDGE_T_MIN, #FOC_BRIDGE_T_MAX).
 *
 * \param i Mean current of the period, A.
 * \param duty Duties of the period.
 * \param t_pcb Board temperature, deg C.
 * \return The voltage to add to Clarke(d) vbus, V.
 */
struct foc_ab foc_bridge_drop(const struct foc_bridge *b, struct foc_ab i, struct foc_abc duty,
			      float t_pcb);

/**
 * \brief Winding resistance and flux linkage from the fundamental voltage
 *        balance while the drive runs (v5, W3.2). Passive: no excitation of
 *        its own, only the operating current.
 *
 * Input: single PWM periods (best in runs of two or more consecutive ones,
 * so the HF injection's alternating errors cancel), from any state: the
 * duties applied, the samples at both ends, the drive's angle and smoothed
 * speed, the bus voltage and the board temperature. Per period, with the
 * voltage at the motor from the bridge model (foc_bridge_dead_time(),
 * foc_bridge_drop()) and the flux of the inductances
 * lambda(theta, i) = L_d i_d + j L_q i_q in the rotor frame (theta1 =
 * theta0 + omega ts):
 *
 *   z = park(v - (lambda(theta1, i1) - lambda(theta0, i0)) / ts, theta_mid)
 *   z_d = R i_d,   z_q = R i_q + omega psi       (i = (i0 + i1) / 2)
 *
 * The periods are averaged over blocks of n_block; a block passes the gates
 * (enough usable periods, |i| >= i_min, the ranges of |i| and omega within
 * di_max and dw_max: steady state) and updates a Kalman filter on
 * x = (R, psi), both random walks: the q equation always, the d equation
 * only from periods flagged #FOC_RESIST_D (an angle that does not depend
 * on R: HF weight 1) with |i_d| >= i_min. On the back-EMF observer the PLL
 * sets the d equation itself, so only the q one carries information. The
 * noise of a block mean is the spread of z within the block over its
 * count, plus v_floor squared (model error).
 *
 * Observability: at one operating point (i_q, omega) only R i_q + omega psi
 * is seen. At standstill that is R alone; at speed R and psi separate once
 * the ratio i_q / omega changes (a hold, a load or speed change); until
 * then the filter keeps the split it had. Without updates the variances
 * grow with the random walks, at most to the prior ones.
 *
 * R is what the bridge model leaves: the winding and its leads.
 */
struct foc_resist_params {
	float r0;         /**< Prior winding resistance, ohm. */
	float psi0;       /**< Prior flux linkage, Wb. */
	float r_sigma0;   /**< Prior standard deviation of R, ohm; also the cap of its variance. */
	float psi_sigma0; /**< Prior standard deviation of psi, Wb; also its cap. */
	float r_rate;     /**< Random walk of R, ohm/sqrt(s). */
	float psi_rate;   /**< Random walk of psi, Wb/sqrt(s). */
	float v_floor;    /**< Model error of a block mean, V. */
	float i_min;      /**< Smallest mean |i| of a block, A. */
	float di_max;     /**< Largest range of |i| within a block, A. */
	float dw_max;     /**< Largest range of omega within a block, rad/s electrical. */
	float t_block;    /**< Time one block spans, s (for the random walks). */
	unsigned int n_block; /**< Periods per block, 2 .. #FOC_RESIST_N_MAX. */
	float ld;             /**< d inductance for the flux, H. */
	float lq;             /**< q inductance for the flux, H. */
	float ts;             /**< PWM period, s. */
};

/** \brief Largest foc_resist_params.n_block. */
#define FOC_RESIST_N_MAX    100000U
/** \brief Largest prior resistance foc_resist_init() accepts, ohm. */
#define FOC_RESIST_R_MAX    1000.0f
/** \brief Largest prior flux linkage foc_resist_init() accepts, Wb. */
#define FOC_RESIST_PSI_MAX  10.0f
/** \brief R stays within this factor of r0 (both ways). */
#define FOC_RESIST_R_SPAN   2.0f
/** \brief psi stays within [1 / span, span] of psi0. */
#define FOC_RESIST_PSI_SPAN 1.5f

/** \brief foc_resist_period.use: the q equation holds (closed loop, RUN). */
#define FOC_RESIST_Q 1U
/** \brief foc_resist_period.use: the d equation too (the angle does not depend on R). */
#define FOC_RESIST_D 2U

/** \brief One PWM period, the input of foc_resist_period(). */
struct foc_resist_period {
	/** Duties, samples at both ends, sin/cos of the angle at i0, vbus. */
	struct foc_bridge_period b;
	float omega;       /**< Smoothed electrical speed, rad/s. */
	float t_pcb;       /**< Board temperature, deg C (bridge drop). */
	unsigned char use; /**< #FOC_RESIST_Q, #FOC_RESIST_D; 0: counts as time only. */
};

/** \brief What the last closed block did. */
enum foc_resist_gate {
	FOC_RESIST_OPEN = 0, /**< No block closed by this period. */
	FOC_RESIST_UPDATED,  /**< Gates passed, the filter took the block. */
	FOC_RESIST_FEW,      /**< Fewer than half the periods usable. */
	FOC_RESIST_LOW_I,    /**< Mean current below i_min. */
	FOC_RESIST_UNSTEADY, /**< Current or speed changed within the block. */
};

/** \brief State of the estimator; read r, psi, p_rr, p_pp, updates. */
struct foc_resist {
	float r;                   /**< Winding resistance estimate, ohm. */
	float psi;                 /**< Flux linkage estimate, Wb. */
	float p_rr;                /**< Variance of r, ohm^2. */
	float p_rp;                /**< Covariance, ohm Wb. */
	float p_pp;                /**< Variance of psi, Wb^2. */
	uint32_t updates;          /**< Blocks taken. */
	enum foc_resist_gate gate; /**< Result of the last closed block. */
	/**
	 * What the last closed block alone says about R, ohm: the measurement
	 * that, as a scalar update of the prior marginal of R, gives the
	 * posterior one. Independent of earlier blocks (the filter's own prior
	 * is taken out), so a second filter can take it as a measurement
	 * (foc_thermal_update()). Exact at standstill (the q equation then
	 * sees R alone); at speed it is the marginal of R, psi integrated out.
	 */
	float r_meas;
	/** Variance of r_meas, ohm^2; 0 = the block brought no information on R. */
	float r_meas_var;
	struct foc_bridge br;
	struct foc_resist_params p;
	float q_rr, q_pp; /**< Random-walk variance per block. */
	/* Block sums. */
	unsigned int n, nq, nd;
	float zq, zq2, iq, w, id_q, zd, zd2, id;
	float i_lo, i_hi, w_lo, w_hi;
};

/**
 * \brief Set the estimator to its prior; \p br is the bridge model (copied).
 *
 * \return true if every parameter is finite and in range (positive r0,
 *         psi0, sigmas, ld, lq, ts; non-negative rates, v_floor, i_min,
 *         di_max, dw_max, t_block; n_block in range); otherwise the
 *         estimator holds r = psi = 0, never updates, and false is returned.
 */
bool foc_resist_init(struct foc_resist *e, const struct foc_resist_params *p,
		     const struct foc_bridge *br);

/**
 * \brief Add one period; every n_block periods the block closes and, if it
 *        passes the gates, updates the estimate.
 *
 * A period with a non-finite input (currents, angle, speed, vbus, board
 * temperature) counts as time only. The estimate stays finite and within
 * #FOC_RESIST_R_SPAN of r0 and #FOC_RESIST_PSI_SPAN of psi0.
 *
 * \return #FOC_RESIST_OPEN, or the gate result of the block it closed.
 */
enum foc_resist_gate foc_resist_period(struct foc_resist *e, const struct foc_resist_period *in);

/**
 * \brief Winding temperature from a one-node thermal model, corrected by
 *        resistance measurements (v5, W3.3). Thread, any step length.
 *
 * Model, one node for the winding and an ambient that drifts:
 *
 *   c_th dT_w/dt = P - (T_w - T_amb) / r_th
 *   P = 1.5 R(T_w) |i|^2 + p_w1 |omega| + p_w2 omega^2
 *   R(T) = r_ref (1 + alpha (T - t_ref))
 *
 * (|i| amplitude-invariant, so 1.5 |i|^2 is the three phases' i^2 sum over
 * two). Kalman filter on x = (T_w, T_amb): the prediction integrates the
 * model exactly over the step with P held, plus random walks (w_rate on
 * T_w for the model error, amb_rate on T_amb); the update takes a winding
 * resistance with its variance, as T = t_ref + (R / r_ref - 1) / alpha.
 * Between updates T_w follows the model; when no estimate is possible
 * little current flows, so the copper loss the model may get wrong is
 * small.
 *
 * Start soaked (motor off long enough): T_w = T_amb = t0, both with
 * t_sigma0 and fully correlated, so the first measurement fixes both.
 * T_amb then separates through the dynamics (the winding rises above it
 * with the loss).
 *
 * The measurements must be independent of each other: feed the per-block
 * foc_resist.r_meas / r_meas_var, not foc_resist.r (a filtered value whose
 * errors are correlated from block to block).
 */
struct foc_thermal_params {
	float r_ref;    /**< Winding resistance at t_ref, ohm (calibration, R_0). */
	float t_ref;    /**< Temperature of r_ref, deg C (T_0). */
	float alpha;    /**< Temperature coefficient of the winding, 1/K (copper 3.93e-3). */
	float c_th;     /**< Heat capacity of the node, J/K. */
	float r_th;     /**< Node to ambient, K/W. */
	float p_w1;     /**< Speed-proportional loss (friction), W s/rad electrical; 0 = none. */
	float p_w2;     /**< Loss rising with the square of speed (iron), W s^2/rad^2; 0 = none. */
	float t0;       /**< Start temperature of winding and ambient, deg C (soaked). */
	float t_sigma0; /**< Its standard deviation, K. */
	float w_rate;   /**< Random walk of T_w (model error), K/sqrt(s). */
	float amb_rate; /**< Random walk of T_amb, K/sqrt(s). */
};

/** \brief Temperature range of the estimates, deg C; they saturate there. */
#define FOC_THERMAL_T_MIN     (-60.0f)
/** \brief Upper end of the estimates' range, deg C. */
#define FOC_THERMAL_T_MAX     250.0f
/** \brief Cap of the temperature variances, K^2 (100 K standard deviation). */
#define FOC_THERMAL_VAR_MAX   1e4f
/** \brief Largest current foc_thermal_predict() takes, A; larger saturates. */
#define FOC_THERMAL_I_MAX     1e3f
/** \brief Largest speed foc_thermal_predict() takes, rad/s; larger saturates. */
#define FOC_THERMAL_OMEGA_MAX 1e5f

/** \brief State of the thermal model; read tw, tamb, p_ww, p_aa, updates. */
struct foc_thermal {
	float tw;         /**< Winding temperature estimate, deg C. */
	float tamb;       /**< Ambient temperature estimate, deg C. */
	float p_ww;       /**< Variance of tw, K^2. */
	float p_wa;       /**< Covariance, K^2. */
	float p_aa;       /**< Variance of tamb, K^2. */
	float p_loss;     /**< Loss of the last prediction step, W. */
	uint32_t updates; /**< Measurements taken. */
	struct foc_thermal_params p;
};

/**
 * \brief Set the model to its soaked start.
 *
 * \return true if every parameter is finite and in range (positive r_ref,
 *         alpha, c_th, r_th, t_sigma0; non-negative p_w1, p_w2, w_rate,
 *         amb_rate; t_ref and t0 within the temperature range); otherwise
 *         the model holds tw = tamb = 0 with the variance cap, never
 *         changes, and false is returned.
 */
bool foc_thermal_init(struct foc_thermal *t, const struct foc_thermal_params *p);

/**
 * \brief Advance the model by \p dt.
 *
 * \param i2 Mean of |i|^2 over the step (d/q or alpha/beta, amplitude
 *           invariant), A^2. Use the mean of the square, not the square of
 *           the mean, so ripple counts.
 * \param omega Mean electrical speed, rad/s.
 *
 * A non-finite or negative \p dt does nothing. A non-finite \p i2 or
 * \p omega counts as the largest one (#FOC_THERMAL_I_MAX,
 * #FOC_THERMAL_OMEGA_MAX: the pessimistic side for a temperature limit);
 * a negative \p i2 as 0. The estimates stay finite and in range.
 */
void foc_thermal_predict(struct foc_thermal *t, float dt, float i2, float omega);

/**
 * \brief Take a winding resistance measurement \p r (ohm) with variance
 *        \p r_var (ohm^2), e.g. foc_resist.r_meas / r_meas_var.
 *
 * \return true if taken; false for a non-finite or non-positive \p r or
 *         \p r_var (0: no information), or an uninitialised model.
 */
bool foc_thermal_update(struct foc_thermal *t, float r, float r_var);

struct foc_rec;

/**
 * \brief Winding temperature while the drive runs (v5, W4.2): the bridge
 *        model, the resistance estimator and the thermal model together,
 *        fed by the controller's records (struct foc_rec). Thread.
 *
 * Every step: the thermal model advances by the step (the loss from the
 * record's samples, or from the caller's |i|^2 without a record), the
 * record's periods go to the resistance estimator, and a block it takes
 * (foc_resist.r_meas) corrects the thermal model. The board temperature for
 * the bridge drop is a constant until a board sensor is wired (W1.2).
 *
 * Over-temperature derating: with t_band > 0 the factor foc_temp.derate
 * falls linearly from 1 at t_limit - t_band to 0 at t_limit of the winding
 * estimate; the caller scales its current limit with it. t_band = 0: always 1.
 */
struct foc_temp_params {
	struct foc_bridge_params bridge;
	struct foc_resist_params resist;
	struct foc_thermal_params thermal;
	float t_pcb;   /**< Board temperature, deg C. */
	float t_limit; /**< Winding limit of the derating, deg C. */
	float t_band;  /**< Width of the derating ramp below it, K; 0: no derating. */
};

/** \brief State; read resist (r, psi, their variances), thermal (tw, tamb), derate. */
struct foc_temp {
	struct foc_resist resist;
	struct foc_thermal thermal;
	float t_pcb;
	float t_limit;
	float inv_band; /**< 1 / t_band, 1/K; 0: no derating. */
	float derate;   /**< Current-limit factor, 0..1. */
	uint32_t recs;  /**< Records taken. */
	bool ok;        /**< Every part accepted its parameters. */
};

/**
 * \brief Set the parts from their parameters (foc_bridge_init(),
 *        foc_resist_init(), foc_thermal_init()).
 *
 * \return true if all of them and t_pcb, t_limit (temperature ranges) and
 *         t_band (0 .. 100 K) are accepted; otherwise the parts hold
 *         their fail-safe states, foc_temp_step() does nothing and derate
 *         stays 1.
 */
bool foc_temp_init(struct foc_temp *t, const struct foc_temp_params *p);

/**
 * \brief One thread step of \p dt seconds.
 *
 * \param r A record answered since the last step, or NULL.
 * \param omega Smoothed electrical speed (foc_status.omega_f), rad/s.
 * \param i2 Mean |i|^2 over the step for the loss when \p r is NULL, A^2
 *           (amplitude invariant, e.g. |foc_status.i|^2; 0 while off).
 *
 * Non-finite inputs follow the parts' policies (a NaN dt does nothing).
 */
void foc_temp_step(struct foc_temp *t, const struct foc_rec *r, float omega, float i2, float dt);

/** \brief Range of the factor foc_temp_reset() applies to the prior resistance. */
#define FOC_TEMP_R_FACTOR_MIN 0.5f
/** \brief See #FOC_TEMP_R_FACTOR_MIN. */
#define FOC_TEMP_R_FACTOR_MAX 2.0f

/**
 * \brief Start over with the motor soaked at \p ambient deg C (after a long
 *        stop at a known temperature).
 *
 * The thermal model restarts at \p ambient (winding and ambient); the
 * resistance estimator restarts at its prior, with r0, r_sigma0 and r_rate
 * scaled by r_ref (1 + alpha (ambient - t_ref)) / r0 of the thermal
 * parameters, that factor limited to #FOC_TEMP_R_FACTOR_MIN ..
 * #FOC_TEMP_R_FACTOR_MAX. psi restarts at psi0.
 *
 * \return false and nothing changed if \p t did not initialise or
 *         \p ambient is not within #FOC_THERMAL_T_MIN .. #FOC_THERMAL_T_MAX
 *         (NaN included), or if the scaled prior is out of the estimator's
 *         range (foc_resist_init()).
 */
bool foc_temp_reset(struct foc_temp *t, float ambient);

/**
 * \brief Drive state, shared by the per-cycle controller and the sequencer.
 *
 * STOP: PWM off. ALIGN: current on d at the forced angle 0. IF: current on
 * d at a forced angle ramped open loop (I/f), observer and PLL acquiring.
 * RUN: observer angle, speed loop closed. FAULT: PWM off, latched until a
 * STOP command.
 *
 * Zero-speed start with HF injection (foc_seq_cfg.hfi) instead of ALIGN
 * and IF: HF_LOCK: full injection, PLL on the HF error only, current
 * reference from the command (0). POLARITY: as HF_LOCK, with a d-current
 * bias and measurement windows (foc_cmd.hf_meas) for the polarity test.
 * Both need foc_cycle_cfg.hfi_vh; without it they trip with FOC_FAULT_CFG.
 */
enum foc_state {
	FOC_STATE_STOP = 0,
	FOC_STATE_ALIGN,
	FOC_STATE_IF,
	FOC_STATE_RUN,
	FOC_STATE_HF_LOCK,
	FOC_STATE_POLARITY,
	FOC_STATE_FAULT, /* Keep last: commands above it count as STOP. */
};

/**
 * \name Fault bits of foc_status.faults
 * \{
 */
#define FOC_FAULT_OC   0x1U /**< A phase current beyond the trip level (or NaN). */
#define FOC_FAULT_OV   0x2U /**< Bus voltage above the maximum (or NaN). */
#define FOC_FAULT_UV   0x4U /**< Bus voltage below the minimum (or NaN). */
#define FOC_FAULT_EXT  0x8U /**< Raised by the caller, e.g. the hardware break input. */
/** HF_LOCK or POLARITY requested without HF injection configured. */
#define FOC_FAULT_CFG  0x10U
/** Polarity test without a usable result (no HF response, or contrast too small). */
#define FOC_FAULT_HFI  0x20U
/** Split cycle: the controller missed #FOC_LATE_MAX windows in a row. */
#define FOC_FAULT_LATE 0x40U
/** \} */

/**
 * \brief Command from the sequencer (thread) to the per-cycle controller
 *        (ISR). Written only by foc_seq_step().
 */
struct foc_cmd {
	enum foc_state state; /**< Requested state; FAULT means PWM off. */
	struct foc_dq i_ref;  /**< Current reference, A, in the control frame. */
	float w_forced;       /**< Forced-angle speed (ALIGN, IF), rad/s electrical. */
	/** In IF: the PLL follows the forced angle instead of the observer. */
	unsigned char pll_hold;
	/**
	 * HF measurement window id; a change restarts the window's sums, 0:
	 * none. While nonzero, foc_status.hf_par is the mean along-axis HF
	 * response per volt of the window so far.
	 */
	unsigned char hf_meas;
	/** Each change turns the PLL angle by pi (polarity correction). */
	unsigned char flip;
	/**
	 * Averaged, low-passed PLL speed from foc_speed_step() (thread), rad/s
	 * electrical; the sequencer copies foc_status.omega_f here. The cycle
	 * uses it for the HF schedule and reports it in foc_status.omega_f.
	 */
	float omega_f;
};

/**
 * \brief Status from the per-cycle controller (ISR) to the sequencer
 *        (thread). Written only by foc_cycle_step(); always finite except
 *        \p i and \p vbus, which are the measurements as they came.
 */
struct foc_status {
	enum foc_state state; /**< State the controller is in. */
	unsigned int faults;  /**< FOC_FAULT_* bits latched since the last STOP. */
	float theta;          /**< PLL angle, rad electrical, wrapped. */
	/**
	 * Electrical turns of \p theta since leaving STOP, modulo 2^32:
	 * theta + 2 pi turns is the unwrapped PLL angle (the rotor position
	 * times the pole pairs). A flip (foc_cmd.flip) turns theta by pi without
	 * counting a turn. Compare positions with foc_pos_diff().
	 */
	uint32_t turns;
	float omega; /**< PLL speed, rad/s electrical (per cycle, noisy). */
	/**
	 * PLL speed averaged over foc_cycle_cfg.omega_avg_angle, then low-passed
	 * at foc_cycle_cfg.bw_omega_hz, rad/s electrical: the speed feedback for
	 * loops sampled slower than the PWM. Computed in the thread by
	 * foc_speed_step(), which fills its copy of the status; the cycle reports
	 * foc_cmd.omega_f, the value the thread last sent.
	 */
	float omega_f;
	/** Forced angle minus PLL angle, wrapped: the rotor lag in I/f; 0 in RUN. */
	float delta;
	float e_mag;           /**< Back-EMF estimate magnitude, V. */
	struct foc_dq i;       /**< Measured current in the control frame, A. */
	struct foc_dq v;       /**< Voltage command in the control frame, V. */
	float vbus;            /**< Measured bus voltage, V. */
	unsigned int seq;      /**< Incremented on every step. */
	unsigned char hf_meas; /**< Window id the following refer to. */
	unsigned int hf_n;     /**< Valid HF samples in the window. */
	float hf_par;          /**< Mean along-axis HF response per volt, A/V; 0 if none. */
	float hf_w;            /**< Weight of the HF error in the PLL, 0..1. */
	float hf_level;        /**< Injection level 0..1 (amplitude = level * hfi_vh). */
	/** HF angle error of the last valid sample, after the HF angle correction, [-1, 1] (~ rad).
	 */
	float hf_eps;
};

/**
 * \brief Settings of the per-cycle controller, in SI units and electrical
 *        radians.
 */
struct foc_cycle_cfg {
	/** Controller period, s: the PWM period, or div PWM periods with the split cycle. */
	float ts;
	float rs;           /**< Phase resistance, ohm. */
	float ls;           /**< Phase inductance, H. */
	float max_duty;     /**< See foc_svpwm(). */
	float t_adv;        /**< Angle advance, s (#FOC_ADVANCE_PERIODS * ts; split cycle below). */
	unsigned int delay; /**< Duty-to-sample delay, PWM periods, see foc_duty_hist. */
	/**
	 * PWM periods per controller step: 0 or 1 runs foc_cycle_step() every
	 * period; 2..#FOC_DIV_MAX the split cycle (foc_cycle_fast() every period,
	 * foc_cycle_slow() every div periods). Larger values are clamped.
	 */
	unsigned int div;
	float bw_current_hz; /**< Current-loop bandwidth. */
	float bw_obs_hz;     /**< Observer bandwidth. */
	float bw_pll_hz;     /**< PLL natural frequency. */
	/**
	 * Low-pass corner of foc_status.omega_f. The PLL output carries Kp times
	 * the angle-error noise every cycle; a speed loop sampling it at 1 kHz
	 * aliases that noise into its current reference. 0: no filter.
	 */
	float bw_omega_hz;
	/**
	 * Window of the sliding speed average, rad electrical, at most
	 * #FOC_OMEGA_AVG_ANGLE_MAX. Back-EMF harmonics (5th/7th) wobble the
	 * estimated angle at six times the electrical frequency; averaging over
	 * pi/3 cancels that ripple at any speed. The window is at most
	 * #FOC_OMEGA_AVG_T_MAX and #FOC_OMEGA_AVG_MAX cycles (longer at low
	 * speed is cut). 0: off.
	 */
	float omega_avg_angle;
	float w_max;    /**< PLL and forced speed limit, rad/s electrical. */
	float e_min;    /**< PLL gain fall-off below this EMF, V. */
	float i_trip;   /**< Over-current trip level, A (peak phase). */
	float vbus_min; /**< Under-voltage trip level, V. */
	float vbus_max; /**< Over-voltage trip level, V. */
	/**
	 * \name HF injection (zero speed), see struct foc_hfi
	 *
	 * Active in RUN when hfi_vh > 0 and |hfi_ks| is accepted; otherwise
	 * the v1 path runs unchanged. Speeds are rad/s electrical, compared with
	 * the schedule speed min(|omega_f|, |e| / hfi_psi): the EMF magnitude
	 * falls with the observer bandwidth when the rotor stops, while
	 * omega_f lags by its average. Towards the injection (level and HF
	 * weight up) the schedule acts at once; towards the EMF it is
	 * rate-limited by hfi_t_fade (LOG.md, P2.4).
	 * \{
	 */
	float hfi_vh;     /**< Injection amplitude, V; 0: off. */
	float hfi_ks;     /**< Saliency (L_q - L_d) / (L_q + L_d). */
	float hfi_w_lo;   /**< Below: PLL on the HF error only. */
	float hfi_w_hi;   /**< Above: PLL on the EMF only; injection back on below it. */
	float hfi_w_off;  /**< Above: injection fades out (hysteresis to hfi_w_hi). */
	float hfi_t_fade; /**< Fade time towards the EMF (full -> 0), s; 0: immediate. */
	/** Flux linkage for the schedule speed |e| / psi, Wb; 0: |omega_f| only. */
	float hfi_psi;
	/**
	 * \name HF angle correction
	 *
	 * The low-inductance axis the HF error locks to is not exactly the
	 * magnet's d axis. Its offset, HF axis minus rotor angle (rad
	 * electrical), is modelled as
	 *
	 *   delta = hfi_k_cross * i_q + hfi_offset + h(theta)
	 *
	 * with i_q the commanded q current (cross-saturation turns the axis
	 * with the load, LOG.md, Z3.2) and h a few harmonics of the electrical
	 * angle, evaluated at the injection axis (identify them against an
	 * encoder: samples/hfi_bench, "zs hfimap"). The PLL then locks to the
	 * HF axis minus delta. All 0: no correction. The map is tabulated at
	 * init (#FOC_HFI_TAB_N points), so its orders cost nothing in the ISR.
	 * \{
	 */
	/** Axis turn per A of i_q, rad/A electrical. */
	float hfi_k_cross;
	/** Constant part, rad electrical. */
	float hfi_offset;
	/** Angle-dependent part, rad; n = 0: unused. */
	struct foc_harm hfi_map[FOC_HFI_MAP_MAX];
	/** \} */
};

/** \brief Entries of the PLL-angle ring of the speed average (power of two). */
#define FOC_SPEED_RING          256U
/**
 * \brief Longest speed-average window, PWM cycles. The thread reads the ring
 *        while the interrupt writes it: the margin to #FOC_SPEED_RING lets
 *        the interrupt run 14 cycles during one read.
 */
#define FOC_OMEGA_AVG_MAX       240U
/**
 * \brief Longest speed-average window, s: 128 cycles at 20 kHz, so the
 * window does not depend on the PWM frequency up to 40 kHz.
 */
#define FOC_OMEGA_AVG_T_MAX     6.4e-3f
/** \brief Largest foc_cycle_cfg.omega_avg_angle, rad (the angle difference must stay below pi). */
#define FOC_OMEGA_AVG_ANGLE_MAX 3.0f

/** \brief Consecutive PWM periods in one struct foc_rec. */
#define FOC_REC_N 2U

/**
 * \brief Consecutive PWM periods recorded by the controller for the thread's
 *        resistance estimator (v5, W4.2), on request.
 *
 * The thread calls foc_rec_request(); the controller fills the record from
 * its next active samples and publishes it (foc_rec_ready()); until the next
 * request it does not touch it again, so the thread reads it without a lock.
 * foc_cycle_step() takes #FOC_REC_N + 1 consecutive samples (a few stores in
 * each of them; a break in the active states restarts the record); the split
 * cycle takes the last #FOC_REC_N periods of the window its step works on,
 * in that step (nothing in the fast path).
 *
 * Period k runs from sample i[k] to i[k + 1] on duty[k]. theta[k] is the
 * controller's angle at sample i[k] (the split cycle's step has one angle
 * per window, at its end: theta[k] goes back from it at the PLL speed).
 * use[k] tells which equations of the voltage balance hold
 * (#FOC_RESIST_Q in RUN, #FOC_RESIST_D too while the HF error alone steers
 * the PLL; 0 with the outputs off in that period).
 */
struct foc_rec {
	struct foc_ab i[FOC_REC_N + 1U]; /**< Samples, alpha/beta, A. */
	struct foc_abc duty[FOC_REC_N];  /**< Duty applied during period k, 0..1. */
	float theta[FOC_REC_N];          /**< Angle at sample i[k], rad electrical. */
	unsigned char use[FOC_REC_N];    /**< #FOC_RESIST_Q, #FOC_RESIST_D, or 0. */
	float vbus;                      /**< Bus voltage at the last sample, V. */
	uint32_t req;                    /**< Requests (thread; store-release). */
	uint32_t done;                   /**< Requests answered (controller; store-release). */
	unsigned int k;                  /**< Samples taken of the record being filled. */
};

/** \brief Ask for a new record (thread). The previous one must not be read after this. */
FOC_INLINE void foc_rec_request(struct foc_rec *r)
{
	uint32_t n = __atomic_load_n(&r->req, __ATOMIC_RELAXED);

	__atomic_store_n(&r->req, n + 1U, __ATOMIC_RELEASE);
}

/** \brief The last request is answered: the record may be read (thread). */
FOC_INLINE bool foc_rec_ready(const struct foc_rec *r)
{
	return __atomic_load_n(&r->done, __ATOMIC_ACQUIRE) ==
	       __atomic_load_n(&r->req, __ATOMIC_RELAXED);
}

/**
 * \name Split cycle (foc_cycle_cfg.div > 1)
 *
 * The PWM, the current sampling and the HF injection run every PWM period
 * in foc_cycle_fast() (the ADC interrupt); the controller runs every div
 * periods in foc_cycle_slow() (a deferred interrupt at a lower priority,
 * which the fast path pre-empts). They exchange:
 *
 * - struct foc_win, fast -> slow: the div samples of a window, the sample
 *   before it, and what drove each period (struct foc_tag);
 * - struct foc_pair, slow -> fast: the duty pair A = v + v_h, B = v - v_h
 *   (v the controller's voltage, v_h the injection along its d axis). The
 *   fast path writes A and B in turn, every period, so the injection runs
 *   at f_PWM / 2 whatever the divider.
 *
 * Timing, window w ending with the sample of period k: the fast path
 * publishes the window and pends the slow step; the slow step publishes its
 * pair; the fast path takes the newest pair at the end of the next window
 * (period k + div) and writes it from there on. The slow step has div PWM
 * periods (minus the fast interrupts) to finish; a pair that is not there
 * by then is an overrun: the fast path goes on with the old pair (sampling
 * and injection continue) and counts it, and #FOC_LATE_MAX in a row trip
 * with #FOC_FAULT_LATE. Set foc_cycle_cfg.t_adv to
 * (1.5 div + delay) PWM periods (the middle of the periods the pair drives).
 *
 * The fault checks run in the fast path every period (same latency as
 * foc_cycle_step()); a fault switches the outputs off at once and is
 * reported in every window until a pair shows that the slow step has seen
 * it (foc_pair.win).
 *
 * The speed-average ring (foc_speed_step()) gets one angle per controller
 * step, so foc_speed_init() takes the controller period ts as it is.
 * \{
 */

/** \brief Largest foc_cycle_cfg.div. */
#define FOC_DIV_MAX   8U
/** \brief Overruns in a row that trip with #FOC_FAULT_LATE. */
#define FOC_LATE_MAX  3U
/** \brief Duty pairs the slow step remembers (to find what drove a period). */
#define FOC_PAIR_HIST 4U

/** \brief One write of the fast path: what drove one PWM period. */
struct foc_tag {
	uint32_t pair;     /**< foc_pair.seq of the pair written. */
	unsigned char set; /**< 0: set A (+v_h), 1: set B (-v_h). */
	unsigned char on;  /**< The outputs were on. */
};

/** \brief Samples of one window, fast -> slow. */
struct foc_win {
	/** i[0]: the last sample of the window before; i[1..n] this window's, A. */
	struct foc_abc i[FOC_DIV_MAX + 1U];
	/** tag[k]: what drove the period that ended at sample i[k]. */
	struct foc_tag tag[FOC_DIV_MAX + 1U];
	float vbus;          /**< Bus voltage at the last sample, V. */
	uint32_t seq;        /**< Window number, from 1. */
	unsigned int n;      /**< Samples in the window (the divider). */
	unsigned int faults; /**< Fault bits of the fast path not yet acknowledged. */
};

/** \brief Duty pair, slow -> fast. */
struct foc_pair {
	struct foc_duty_q16 d[2]; /**< Set A, set B. */
	uint32_t seq;             /**< Slow step that made it (foc_status.seq); 0: none yet. */
	uint32_t win;             /**< foc_win.seq of the window it answers. */
	unsigned char on;         /**< The controller wants the outputs on. */
};

/** \brief What the slow step remembers of a pair it published. */
struct foc_pair_meta {
	uint32_t seq;         /**< foc_pair.seq; matched against foc_tag.pair. */
	struct foc_abc d[2];  /**< Duties of sets A and B, 0..1. */
	float u;              /**< Injection amplitude of set A, V (B: -u). */
	float axis;           /**< Injection axis, rad. */
	struct foc_sincos sc; /**< sin/cos of axis. */
};

/** \} */

/**
 * \brief Per-PWM-cycle controller, run in the ADC interrupt.
 *
 * Owns everything that happens every cycle: fault checks, forced-angle
 * integration, observer + PLL, angle selection and the current loop. It
 * follows foc_cmd.state with these rules:
 *
 * - Leaving STOP resets the current loop, observer, PLL, duty history and
 *   the forced angle (to 0).
 * - In every active state (ALIGN, IF, RUN, HF_LOCK, POLARITY), the
 *   per-cycle checks run first. Any fault bit enters FAULT at once and the
 *   step returns zero voltage. HF_LOCK or POLARITY without HF injection
 *   configured trip with FOC_FAULT_CFG.
 * - FAULT is left only on a STOP command, which clears the fault bits.
 * - Entering RUN (the handover) rotates the current-PI integrators from the
 *   forced to the PLL frame, so the voltage vector does not jump.
 * - A change of foc_cmd.flip turns the PLL angle, the speed-average frame
 *   and the current-PI integrators by pi (polarity correction).
 * - The PLL angle's wraps are counted (foc_status.turns) for the position.
 *
 * The observer runs in every active state on the applied duty, the PLL
 * follows the forced angle while foc_cmd.pll_hold is set in ALIGN and IF.
 *
 * With HF injection configured (foc_cycle_cfg.hfi_vh): HF_LOCK and
 * POLARITY inject at full level and run the PLL on the HF error only,
 * POLARITY also sums the along-axis response per volt for the sequencer
 * (foc_cmd.hf_meas). In RUN:
 *
 * - +-level * hfi_vh is added along the advanced d axis after the current
 *   PIs, whose voltage limit shrinks by that amount. The schedule speed is
 *   min(|omega_f|, |e| / hfi_psi). The level goes to 1 at once below
 *   hfi_w_hi and fades towards 0 over hfi_t_fade above hfi_w_off; it is 0
 *   outside the HF states and RUN, and RUN continues from the full level
 *   of POLARITY.
 * - The current PIs and the observer see the fundamental (foc_hfi_split());
 *   the observer's voltage is the applied one minus the injection. The
 *   fault checks see the raw samples.
 * - The PLL runs on foc_pll_step_mix() with the HF error weighted by
 *   w = min(level, s), s following (hfi_w_hi - w_sched) / (hfi_w_hi -
 *   hfi_w_lo), clamped to [0, 1]: HF only below hfi_w_lo, EMF only above
 *   hfi_w_hi. s rises at once and falls at most at the fade rate, which
 *   keeps a PLL transient in the speed estimate (e.g. while acquiring at
 *   standstill) from switching to the EMF, which has no information at
 *   zero speed (LOG.md, P2.4).
 * - The HF error is corrected by the HF angle map (hfi_offset, hfi_map,
 *   hfi_k_cross) before it reaches the PLL.
 */
struct foc_cycle {
	struct foc_current cur;
	struct foc_obs obs;
	struct foc_pll pll;
	struct foc_duty_hist hist;
	float ts;
	float w_max;
	float i_trip, vbus_min, vbus_max;
	float theta_f; /**< Forced angle, rad electrical, wrapped. */
	float omega_f; /**< foc_cmd.omega_f of this cycle, finite, within w_max. */
	/**
	 * PLL angles minus th_rot, one per active cycle, for foc_speed_step()
	 * (thread): entry k at k mod #FOC_SPEED_RING. A flip turns th_rot
	 * instead of the whole history. Written by the interrupt only.
	 */
	float th_hist[FOC_SPEED_RING];
	uint32_t th_cnt; /**< Entries written since init (store-release after the entry). */
	/**
	 * th_cnt at the last reset: older entries do not count (not cleared:
	 * clearing 1 KiB in the first cycle took ~7400 cycles, LOG.md, PWM 36 kHz).
	 */
	uint32_t th_base;
	float th_rot;            /**< Sum of the flips, 0 or pi. */
	enum foc_state state;    /**< Current state. */
	unsigned int faults;     /**< Latched fault bits. */
	unsigned int ext;        /**< Pending bits from foc_cycle_trip(). */
	unsigned int cfg_faults; /**< Bits raised on every active cycle (bad settings). */
	unsigned int seq;        /**< Step counter. */
	/* HF injection; hfi_on false: none of these are used. */
	struct foc_hfi hfi;
	unsigned char hfi_on;  /**< Configured (hfi_vh > 0, saliency accepted). */
	unsigned char hfi_req; /**< Injection requested (hysteresis state). */
	unsigned char hfi_run; /**< The last step with injection configured was in RUN. */
	float hfi_vh;          /**< Full amplitude, V. */
	float hfi_w_lo, hfi_w_hi, hfi_w_off; /**< Sanitised speeds, rad/s electrical. */
	float hfi_k_fade;                    /**< Level change per cycle. */
	float hfi_inv_span;                  /**< 1 / (hfi_w_hi - hfi_w_lo); 0 if not positive. */
	float hfi_inv_psi;                   /**< 1 / hfi_psi, 1/Wb; 0: not used. */
	float e_mag;                         /**< |e| of the last step, V. */
	float hfi_level; /**< Injection level 0..1 (amplitude = level * hfi_vh). */
	float hfi_s;     /**< Speed part of the HF weight, rate-limited, 0..1. */
	float hfi_w;     /**< Weight of the HF error in the PLL of the last step, 0..1. */
	float hfi_eps;   /**< HF error of the last valid step, corrected, [-1, 1]. */
	/* HF angle correction (foc_cycle_cfg.hfi_k_cross ...), sanitised. */
	float hfi_k_cross, hfi_offset;
	struct foc_harm hfi_map[FOC_HFI_MAP_MAX];
	float hfi_tab[FOC_HFI_TAB_N + 1U]; /**< hfi_map over one period from -pi, rad. */
	unsigned char hfi_corr_on;         /**< Any correction term is nonzero. */
	unsigned char meas_id;             /**< Current HF measurement window. */
	unsigned int meas_n;               /**< Valid samples in it. */
	float meas_sum;                    /**< Sum of the along-axis response per volt, A/V. */
	unsigned char flip_seen;           /**< Last foc_cmd.flip acted on. */
	uint32_t turns;                    /**< Wraps of the PLL angle, see foc_status.turns. */
	float th_prev;                     /**< PLL angle the wraps were last counted at. */
	unsigned int div;                  /**< foc_cycle_cfg.div, 1..#FOC_DIV_MAX. */
	/** Split cycle: the last pairs published, indexed by seq % #FOC_PAIR_HIST. */
	struct foc_pair_meta pm[FOC_PAIR_HIST];
	struct foc_abc w_prev; /**< Window callback: the previous window's last sample. */
	/** Periods for the thread's resistance estimator, see struct foc_rec. */
	struct foc_rec rec;
};

/**
 * \brief Compute gains and limits; start in STOP.
 *
 * Non-finite or out-of-range settings make the controller fail safe: a bad
 * \p i_trip, \p vbus_min or \p vbus_max trips on the first active cycle,
 * other settings are handled as in foc_current_init(), foc_obs_init() and
 * foc_pll_init().
 */
void foc_cycle_init(struct foc_cycle *c, const struct foc_cycle_cfg *cfg);

/**
 * \brief Run one PWM cycle.
 *
 * \param cmd Latest command; a state outside enum foc_state counts as STOP.
 *        References are clamped (current to +-i_trip, forced speed to
 *        +-w_max); NaN counts as 0.
 * \param i_abc Measured phase currents, A.
 * \param vbus Measured bus voltage, V.
 * \param st Filled with the status after this step.
 * \return Duties for the next period, in [1 - max_duty, max_duty]; 0.5 on
 *         all phases in STOP and FAULT. The caller switches the PWM off
 *         when st->state is STOP or FAULT.
 */
struct foc_abc foc_cycle_step(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc,
			      float vbus, struct foc_status *st);

/**
 * \brief Raise fault bits from outside, e.g. the hardware break interrupt.
 *
 * Takes effect at the next foc_cycle_step(), in the same context as that
 * call (no locking).
 */
FOC_INLINE void foc_cycle_trip(struct foc_cycle *c, unsigned int bits)
{
	c->ext |= bits;
}

/**
 * \brief Fast path of the split cycle (foc_cycle_cfg.div > 1), run every
 *        PWM period in the ADC interrupt; see "Split cycle" above.
 */
struct foc_fast {
	float i_trip, vbus_min, vbus_max; /**< From the foc_cycle (sanitised). */
	unsigned int cfg_faults;          /**< Bits raised on every active period. */
	unsigned int n;                   /**< Divider, 1..#FOC_DIV_MAX. */
	unsigned int delay;               /**< Duty-to-sample delay, periods. */
	unsigned int k;                   /**< Samples in the window being filled. */
	unsigned char set;                /**< Set written next: 0 A, 1 B. */
	/** The last delay + 1 writes, [0] the oldest: [0] drove the period ending now. */
	struct foc_tag wr[FOC_DUTY_DELAY_MAX + 1U];
	struct foc_pair pair;  /**< Pair in use. */
	struct foc_win win;    /**< Window being filled; complete when foc_fast_out.done. */
	unsigned int faults;   /**< Latched fault bits, reported until acknowledged. */
	uint32_t trip_win;     /**< First window that reports them. */
	unsigned int ext;      /**< Pending bits from foc_fast_trip(). */
	uint32_t late;         /**< Windows without a new pair in time, since init. */
	unsigned int late_run; /**< Of them in a row. */
};

/** \brief Result of foc_cycle_fast(). */
struct foc_fast_out {
	struct foc_duty_q16 duty; /**< Duties for the next period (32768 when off). */
	unsigned char on;         /**< The outputs are to be on. */
	/** A window is complete: publish foc_fast.win and pend foc_cycle_slow(). */
	unsigned char done;
};

/**
 * \brief Set up the fast path for the controller \p c (after
 *        foc_cycle_init()): divider, delay and fault limits; outputs off.
 */
void foc_fast_init(struct foc_fast *f, const struct foc_cycle *c);

/**
 * \brief Run the fast path for one PWM period.
 *
 * Stores the sample, runs the fault checks while the pair in use is on, and
 * returns the next duty of the pair (A and B in turn). At the end of a
 * window it takes \p p if it is newer than the pair in use and sets
 * foc_fast_out.done.
 *
 * \param p The newest pair foc_cycle_slow() published; NULL: none.
 * \param i Measured phase currents, A.
 * \param vbus Measured bus voltage, V.
 */
struct foc_fast_out foc_cycle_fast(struct foc_fast *f, const struct foc_pair *p, struct foc_abc i,
				   float vbus);

/** \brief Raise fault bits from outside (hardware break); act in the next foc_cycle_fast(). */
FOC_INLINE void foc_fast_trip(struct foc_fast *f, unsigned int bits)
{
	f->ext |= bits;
}

/**
 * \brief Slow path of the split cycle: one controller step on a window.
 *
 * As foc_cycle_step() (same states, rules and status), on the window \p w
 * instead of one sample: the HF response is the sum over the window's
 * consecutive-sample differences, each demodulated in the axis of the pair
 * that drove its period (the error and the polarity measurement are
 * ratios, so the sum over n periods weighs like the mean); the fundamental
 * is the mean of the last two samples while injecting, else the last; the
 * observer gets the mean fundamental voltage of the window's periods. The
 * fault bits of \p w count while the controller was active in the step
 * before.
 *
 * \param p Set to the pair for the fast path.
 */
void foc_cycle_slow(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_win *w,
		    struct foc_status *st, struct foc_pair *p);

/**
 * \brief Split cycle with the power stage's window callback: one controller
 *        step on the samples of one window, as if it ran at f_PWM / n.
 *
 * Replaces foc_cycle_fast() and foc_cycle_slow() (no fast path): the
 * driver holds the pair and writes its sets alternately, so the pair and
 * set behind each sample follow from the pipeline: the pair published by
 * the step of window w is written in the last period of window w + 1 and
 * the first n - 1 of window w + 2; a sample shows the write foc_cycle_cfg's
 * duty delay + 1 periods before it. The inputs are then built as in
 * foc_cycle_slow(). Over-current is checked on every sample, the bus
 * voltage once (as foc_cycle_step()); the outputs follow foc_pair.on, at
 * once.
 *
 * \param i The window's samples, oldest first: phase currents, A.
 * \param n Number of samples in \p i; anything but foc_cycle_cfg.div raises
 *          #FOC_FAULT_CFG.
 * \param set0 Set the driver wrote in the window's first period: 0 A, 1 B.
 * \param vbus Bus voltage at the window's end, V.
 * \param st Written with this step's status.
 * \param p Set to the pair for the driver (foc_pair.win is unused).
 */
void foc_cycle_win(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_abc *i,
		   unsigned int n, unsigned int set0, float vbus, struct foc_status *st,
		   struct foc_pair *p);

/**
 * \brief Speed average, run in the thread (speed.c).
 *
 * The PLL speed averaged over the last foc_cycle_cfg.omega_avg_angle of
 * rotation, then low-passed at foc_cycle_cfg.bw_omega_hz. The PLL angle
 * advances by omega * ts per cycle, so the mean over x cycles is the angle
 * difference over x * ts; x is fractional (interpolated) and follows from
 * the filtered speed, so periodic angle wobble with period x * ts (the
 * 6 f_e ripple of 5th/7th back-EMF harmonics at pi/3) cancels exactly.
 * foc_cycle_step() only stores the angle of every cycle in a ring; the
 * average runs at the sequencer's rate from that ring (v8: out of the
 * interrupt). Owned by the thread; reads struct foc_cycle only.
 */
struct foc_speed {
	float ts;
	float w_max;
	float bw_hz;     /**< Low-pass corner; 0: none. */
	float avg_angle; /**< Window, rad electrical; 0: off (the newest PLL speed). */
	float avg_n_max; /**< Longest window, cycles, 1..#FOC_OMEGA_AVG_MAX. */
	float omega_f;   /**< The result, rad/s electrical. */
	float k;         /**< Low-pass coefficient for k_n cycles. */
	uint32_t k_n;    /**< Cycles \p k belongs to; 0: not computed. */
	uint32_t cnt;    /**< foc_cycle.th_cnt at the last step. */
	uint32_t base;   /**< foc_cycle.th_base at the last step. */
};

/** \brief Settings from the cycle's (\p ts, \p w_max, \p bw_omega_hz, \p omega_avg_angle). */
void foc_speed_init(struct foc_speed *sp, const struct foc_cycle_cfg *cfg);

/**
 * \brief Update from the angles \p c pushed since the last call (thread).
 *
 * Safe against foc_cycle_step() running meanwhile (lock-free: retried if
 * the interrupt overwrote what was read). A reset of the cycle (leaving
 * STOP) restarts at 0; no new angles (STOP, FAULT) keep the value.
 *
 * \return The averaged, low-passed speed, finite, within +-w_max: put it in
 *         foc_status.omega_f before foc_seq_step(), which forwards it to
 *         the cycle in foc_cmd.omega_f.
 */
float foc_speed_step(struct foc_speed *sp, const struct foc_cycle *c);

/** \brief Orders of the mechanical-order detent feedforward. */
#define FOC_SEQ_MECH_MAX       8U
/** \brief Highest order per turn of the mechanical-order detent feedforward. */
#define FOC_SEQ_MECH_ORDER_MAX 256U
/**
 * \brief Low-pass of the alignment's signal and candidates, s (the same
 *        filter on both keeps their phase; it takes out the HF noise).
 */
#define FOC_SEQ_ALIGN_TAU_S    0.01f
/** \brief Most pole pairs foc_seq_mech_align_start() can tell apart. */
#define FOC_SEQ_ALIGN_MAX      32U

/**
 * \brief Startup and speed sequencer, run in the motor thread.
 *
 * STOP --start--> ALIGN --t_align--> IF --|w| >= w_handover--> RUN, and
 * back to STOP on stop. A FAULT seen in the status latches until stop.
 *
 * - ALIGN: d current ramps 0 -> i_start over the first half of t_align,
 *   then holds, at the forced angle 0.
 * - IF: the forced speed ramps at accel_start in the start direction with
 *   i_start on d. The rotor lags the current vector by delta, with
 *   Kt i_start sin(delta) = load torque. The PLL follows the forced angle
 *   below w_handover / 2, then runs on the observer to lock before the
 *   switch.
 * - Handover at w_handover: the speed PI integrator is preloaded with the
 *   torque-producing part i_start sin(delta), the speed reference starts
 *   at the forced speed and d goes to 0.
 * - RUN: the speed reference ramps at accel towards the target; the speed
 *   PI sets i_q within +-i_max.
 *
 * Speeds here are mechanical rad/s. With this start (hfi = 0) the direction
 * is fixed at start: a target of the other sign, or below w_handover, runs
 * at w_handover (reversal needs stop and start). The target is clamped to
 * +-w_max.
 *
 * With hfi = 1 the start is HF_LOCK -> POLARITY -> RUN instead (see the
 * group below), and with bw_pos_hz > 0 RUN runs the position loop around
 * the speed PI (speed, position or current mode, enum foc_seq_mode).
 */
struct foc_seq_cfg {
	float ts;                /**< Step period, s. */
	unsigned int pole_pairs; /**< Number of pole pairs. */
	float j;                 /**< Inertia, kg*m^2 (speed-PI gains). */
	float psi;               /**< Flux linkage, Wb (speed-PI gains). */
	float bw_speed_hz;       /**< Speed-loop crossover. */
	float i_max;             /**< Speed-PI q-current limit, A. */
	float i_start;           /**< ALIGN and IF current, A. */
	float t_align;           /**< ALIGN duration, s. */
	float accel_start;       /**< IF ramp, rad/s^2. */
	float w_handover;        /**< Switch to the observer, rad/s. */
	float accel;             /**< RUN reference ramp, rad/s^2. */
	float w_max;             /**< Largest target speed, rad/s. */
	/**
	 * \name Zero-speed start with HF injection
	 *
	 * hfi = 0: the ALIGN/IF start above. hfi = 1: STOP -> HF_LOCK
	 * (t_lock) -> POLARITY -> RUN, no motion needed, no fixed direction:
	 * the target may be anywhere in [-w_max, w_max], also 0, and
	 * foc_seq_set_speed() may cross zero. POLARITY: a window of t_pol_meas
	 * at i_d = 0, ramp to +i_pol (t_pol_ramp), a window at +i_pol, ramp back
	 * to 0; a smaller response with the bias than without means the PLL
	 * locked on -d: flip. The foc_cycle needs foc_cycle_cfg.hfi_vh.
	 * \{
	 */
	unsigned char hfi;
	float t_lock;     /**< HF_LOCK duration, s. */
	float i_pol;      /**< Polarity-test d bias, A. */
	float t_pol_ramp; /**< Bias ramp time (up and down each), s. */
	float t_pol_meas; /**< Each measurement window, s. */
			  /** \} */
	/**
	 * \name Position loop (hfi = 1 only; docs/PLAN.md v3)
	 *
	 * bw_pos_hz > 0: RUN closes a position loop around the speed PI. The
	 * position reference (turns + angle, 0 where RUN began) follows an
	 * online trapezoid (speed and acceleration limited) to the target of
	 * foc_seq_set_position(), or integrates the ramped speed reference in
	 * speed mode. Speed reference to the PI = profile speed + sign(e)
	 * min(K e, sqrt(2 accel |e|), v_lim) for the position error e, K =
	 * 2 pi bw_pos_hz; i_q gets the acceleration feedforward J a / K_t. A
	 * position error is never limited in position mode or while holding a
	 * speed target of 0 (the rotor returns from any distance); with a
	 * speed target != 0 the reference is dragged to within \p lag of the
	 * rotor (no catch-up after a stall). bw_pos_hz = 0: the v2 speed loop.
	 * \{
	 */
	float bw_pos_hz; /**< Position-loop gain K / 2 pi, Hz; 0: off. */
	float lag;       /**< Speed mode: largest position error, rad mechanical. */
	/**
	 * First-order low-pass on the speed feedback of the position loop (the
	 * angle difference over each step), Hz; 0: off. The difference turns
	 * the HF angle noise into broadband i_q noise (150..400 Hz, audible
	 * hiss) through the speed-PI gain; the filter trades it for lag at the
	 * speed-loop crossover (LOG.md, position speed filter).
	 */
	float bw_wfb_hz;
	/**
	 * Speed observer of the position loop, Hz (all three poles); 0: off.
	 * A model of the rotor, J dw/dt = K_t (i_q - i_det + d), driven by
	 * the current it was given and corrected by the measured position; d
	 * (in A) takes the hand, friction and the rest. Its speed does not wait
	 * for the angle noise to be filtered: what the drive does itself shows
	 * at once (foc_seq.w_obs, for torque-mode applications).
	 */
	float bw_obs_hz;
	/**
	 * The speed PI of the position loop on the observer's speed, with the
	 * observer's poles at this frequency while it runs (speed and position
	 * mode; bw_obs_hz in current mode), Hz; 0: off, the PI on w_fb. Quieter
	 * at hold, room for a higher bw_speed_hz (LOG.md, speed loop on the
	 * observer).
	 */
	float bw_obs_loop_hz;
	/**
	 * Detent feedforward (position loop only, also in current mode): i_q +=
	 * h(theta) at the PLL angle advanced by half a step, in A. Identify it
	 * as the i_q the loop needs at constant slow speed (foc_seq_fit_start(),
	 * LOG.md, P4.3); n = 0: none. Each order fades out with speed so the
	 * 1 kHz step does not alias it: full weight up to
	 * #FOC_SEQ_DETENT_FULL_RAD of its phase per step, none from
	 * #FOC_SEQ_DETENT_ZERO_RAD (the 24th order of the FIT1036 at about 40 /
	 * 80 rpm).
	 */
	struct foc_harm detent[FOC_HARM_MAX];
	/**
	 * Detent feedforward in orders per mechanical turn (slot and pole
	 * spread of the stator and magnets), in A, see
	 * foc_seq_set_detent_mech(); n = 0: none.
	 */
	struct foc_harm detent_m[FOC_SEQ_MECH_MAX];
	/** \} */
};

/** \brief What RUN follows (position loop on, see foc_seq_cfg.bw_pos_hz). */
enum foc_seq_mode {
	FOC_SEQ_SPEED,    /**< foc_seq_set_speed(): ramped speed, position integrated. */
	FOC_SEQ_POSITION, /**< foc_seq_set_position(): trapezoid to a position. */
	FOC_SEQ_CURRENT,  /**< foc_seq_set_current(): fixed i_q, no speed or position loop. */
};

/** \brief Detent order at full weight up to this phase advance per step, rad (16 steps a period).
 */
#define FOC_SEQ_DETENT_FULL_RAD (FOC_2PI_F / 16.0f)
/** \brief Detent order off from this phase advance per step, rad (8 steps a period). */
#define FOC_SEQ_DETENT_ZERO_RAD (FOC_2PI_F / 8.0f)
/** \brief Largest |target| of foc_seq_set_position(), rad mechanical (~16000 turns). */
#define FOC_SEQ_POS_MAX         1.0e5f

/**
 * \brief Smallest polarity contrast |ratio - 1| accepted; below it the
 *        start fails with FOC_FAULT_HFI rather than guess.
 */
#define FOC_POL_MIN_CONTRAST 0.01f

/** \brief Sequencer state, see struct foc_seq_cfg. */
struct foc_seq {
	struct foc_pi speed;
	float ts, pp, i_max, i_start, t_align, accel_start, w_handover, accel, w_max;
	float i_max_cfg; /**< foc_seq_cfg.i_max; i_max is it times the derating. */
	unsigned char hfi;
	float t_lock, i_pol, t_pol_ramp, t_pol_meas;
	float par_ref;             /**< Polarity test: response without bias, A/V. */
	float pol_ratio;           /**< Last polarity test: response with / without bias. */
	unsigned char flip;        /**< Flip counter sent in foc_cmd.flip. */
	unsigned char pol_flipped; /**< The last polarity test flipped the angle. */
	enum foc_state state;
	unsigned int faults; /**< Fault bits that caused FAULT. */
	float dir;           /**< +1 or -1, fixed at start. */
	float target;        /**< Requested speed, rad/s mechanical. */
	float w_ref;         /**< Ramped speed reference, rad/s mechanical. */
	float w_forced;      /**< Forced speed, rad/s mechanical. */
	float t;             /**< Time in the current state, s. */
	unsigned char run;   /**< Start requested and no stop since. */
	struct foc_cmd cmd;  /**< Last command written. */
	/* Position loop (k_pos > 0). Positions in rad mechanical, 0 at RUN entry. */
	float k_pos;              /**< Position gain, 1/s; 0: off. */
	float lag;                /**< Speed-mode drag distance, rad mechanical. */
	float k_ff;               /**< J / K_t: A per rad/s^2 of acceleration. */
	enum foc_seq_mode mode;   /**< What RUN follows. */
	float pos_target;         /**< Position mode: target. */
	float w_move;             /**< Position mode: speed limit of the move, rad/s. */
	float iq_target;          /**< Current mode: i_q, A. */
	unsigned char origin_set; /**< RUN has seen the controller in RUN: origin valid. */
	struct foc_pos origin;    /**< Electrical angle at position 0. */
	struct foc_pos ref;       /**< Position reference, electrical. */
	struct foc_pos fb_prev;   /**< Measured angle at the previous step, electrical. */
	float w_meas;             /**< Angle difference over the last step, rad/s mechanical. */
	float a_wfb;              /**< Speed-feedback low-pass weight, (0, 1]; 1: off. */
	float w_fb;               /**< Low-passed w_meas: the speed-PI feedback, rad/s. */
	float obs_g[3];           /**< Observer gains (position, speed, disturbance); 0: off. */
	float obs_gl[3];          /**< ... while the speed PI runs on it. */
	float obs_e;              /**< Observer: its position minus pos, rad. */
	float w_obs;              /**< Observer: speed, rad/s mechanical (w_fb when off). */
	float d_obs;              /**< Observer: disturbance, A of i_q (hand, friction). */
	float i_acc;              /**< Observer input: i_q - i_det of the last step, A. */
	unsigned char obs_fb;     /**< The speed PI runs on w_obs (obs_gl on). */
	float pos;                /**< Measured position at the last step. */
	float pos_ref;            /**< Position reference at the last step. */
	float i_ff;               /**< Acceleration feedforward of the last step, A. */
	struct foc_harm detent[FOC_HARM_MAX]; /**< Detent feedforward, see foc_seq_cfg. */
	float i_det;                          /**< Detent feedforward of the last step, A. */
	struct foc_harm_fit fit; /**< Detent identification, see foc_seq_fit_start(). */
	/** Detent feedforward in orders per mechanical turn, see foc_seq_set_detent_mech(). */
	struct foc_harm detent_m[FOC_SEQ_MECH_MAX];
	struct foc_harm_fit fit_m; /**< Its identification, see foc_seq_fit_start_mech(). */
	unsigned char fit_m_on;    /**< fit_m collects samples. */
	unsigned char mech_ok;     /**< The mechanical frame is set (a RUN has begun). */
	unsigned char mech_placed; /**< detent_m is in this frame: applied. */
	float mech_off;            /**< Mechanical angle at pos = 0, rad (the frame). */
	float mech_last;           /**< Mechanical angle at the last RUN step, rad. */
	float th_last;             /**< Electrical angle at the last RUN step, rad. */
	float i_det_m;             /**< Mechanical-order part of i_det, A. */
	/** Frame alignment (foc_seq_mech_align_start()): the terms to place. */
	struct foc_harm align_h[FOC_SEQ_MECH_MAX];
	float align_c[FOC_SEQ_ALIGN_MAX];  /**< Per candidate: sum of x p_k. */
	float align_p[FOC_SEQ_ALIGN_MAX];  /**< Per candidate: sum of p_k^2. */
	float align_ps[FOC_SEQ_ALIGN_MAX]; /**< Per candidate: sum of p_k. */
	float align_x;                     /**< Sum of x^2. */
	float align_xs;                    /**< Sum of x. */
	float align_n;                     /**< Number of samples. */
	float align_xf;                    /**< x low-passed. */
	float align_wait;                  /**< Steps the filters have settled. */
	float align_pf[FOC_SEQ_ALIGN_MAX]; /**< Per candidate: p_k low-passed. */
	/** Rotation by j of the candidates' steps, 2 pi j / count (set at the start). */
	struct foc_sincos align_rot[FOC_SEQ_ALIGN_MAX];
	unsigned char align_on; /**< Alignment: 1 filters settle, 2 collects. */
	unsigned char fit_on;   /**< The fit collects samples. */
	float w_cmd;            /**< Speed setpoint to the speed PI at the last step, rad/s. */
};

/**
 * \brief Compute the speed-PI gains, clamp the settings; start in STOP.
 *
 * Negative or non-finite settings are replaced by 0, which keeps the motor
 * from starting usefully but never yields non-finite commands.
 */
void foc_seq_init(struct foc_seq *s, const struct foc_seq_cfg *cfg);

/**
 * \brief Request a start towards \p w (rad/s mechanical, sign = direction).
 *
 * Ignored unless in STOP; NaN counts as 0 (positive direction). ALIGN
 * begins at the first step that sees the controller in STOP.
 */
void foc_seq_start(struct foc_seq *s, float w);

/**
 * \brief Change the target speed; see struct foc_seq_cfg for the clamping.
 *        With the position loop: speed mode, continuing from the present
 *        reference speed.
 */
void foc_seq_set_speed(struct foc_seq *s, float w);

/**
 * \brief Position mode: move to \p pos (rad mechanical, 0 where RUN began)
 *        at up to \p w (rad/s; <= 0 or NaN: w_max, at most w_max).
 *
 * Only with the position loop (foc_seq_cfg.hfi and bw_pos_hz); ignored
 * otherwise, and for a NaN \p pos. \p pos is clamped to
 * +-#FOC_SEQ_POS_MAX. Before RUN the target is kept and applies from RUN
 * entry. The profile continues from the present reference position and
 * speed (no jump).
 *
 * \return true if accepted.
 */
bool foc_seq_set_position(struct foc_seq *s, float pos, float w);

/**
 * \brief Replace the detent feedforward table (see foc_seq_cfg.detent).
 *
 * Coefficients are clamped to +-i_max, non-finite ones and orders above
 * #FOC_HARM_ORDER_MAX are dropped (n = 0).
 */
void foc_seq_set_detent(struct foc_seq *s, const struct foc_harm *h);

/**
 * \brief Start identifying the detent feedforward: from the next step, every
 *        RUN step of the position loop in speed or position mode adds the
 *        i_q it commands (speed PI plus detent feedforward, without the
 *        acceleration feedforward) at the angle the feedforward uses to a
 *        fit of the orders \p n[0..FOC_HARM_MAX) (0: unused).
 *
 * Run it at a constant slow speed over whole electrical periods, once per
 * direction, and average the two results (friction drops out); with the
 * feedforward already on, the result is the whole table again (it can be
 * refined). Without identification trials (docs/PLAN.md v3, IP). Current
 * mode adds nothing (no loop). Restarting clears the sums.
 */
void foc_seq_fit_start(struct foc_seq *s, const unsigned int *n);

/**
 * \brief Stop collecting and return the fit in \p h (all 0 without
 *        samples); \p count, if not NULL, gets the number of samples.
 */
void foc_seq_fit_stop(struct foc_seq *s, struct foc_harm *h, unsigned int *count);

/**
 * \brief Replace the detent feedforward in orders per mechanical turn:
 *        i_q += h(theta_m) at the mechanical angle theta_m (the part of
 *        the detent that is not periodic in the electrical angle, e.g. 24
 *        per turn on the FIT1036, LOG.md P4.4).
 *
 * theta_m is the sequencer's own frame: the position since the first RUN
 * after foc_seq_init(), carried across stops and restarts on the
 * assumption that the rotor moves less than half an electrical period
 * while stopped (it rests in a detent; the electrical angle at the restart
 * tells where in the period it is). A new foc_seq_init() starts a new
 * frame: identify again (foc_seq_fit_start_mech()) or place the terms
 * (foc_seq_mech_align_start()). The terms are applied only in the frame
 * they belong to: set while a frame exists (after the first RUN) they are
 * taken to be in it; set before (foc_seq_cfg.detent_m, or after
 * foc_seq_init()) they wait for foc_seq_mech_align_stop(). Up to
 * #FOC_SEQ_MECH_MAX orders up to #FOC_SEQ_MECH_ORDER_MAX per turn, clamped
 * and dropped as foc_seq_set_detent(); faded with speed the same way.
 */
void foc_seq_set_detent_mech(struct foc_seq *s, const struct foc_harm *h);

/**
 * \brief Start identifying the mechanical-order detent: as
 *        foc_seq_fit_start(), against the mechanical angle, orders
 *        \p n[0..FOC_HARM_MAX) per turn. Run over whole turns.
 */
void foc_seq_fit_start_mech(struct foc_seq *s, const unsigned int *n);

/** \brief Stop it and return the fit (see foc_seq_fit_stop()). */
void foc_seq_fit_stop_mech(struct foc_seq *s, struct foc_harm *h, unsigned int *count);

/**
 * \brief Start placing the mechanical-order terms \p h (identified in an
 *        earlier frame, e.g. stored per unit) in the present frame.
 *
 * The frame is tied to the electrical angle (theta_m pole_pairs = theta_e),
 * so after a new foc_seq_init() it is off by a whole number k of electrical
 * periods. Until foc_seq_mech_align_stop() the mechanical-order feedforward
 * is off and every RUN step of the position loop correlates what the
 * rotor needs beyond the electrical-order feedforward with \p h placed at
 * each k. Turn the rotor at constant slow speed over several slot
 * periods, both directions: 90 deg each way at 3 rpm on the FIT1036 (45
 * deg cannot tell the 24 per turn from the 25 one, LOG.md P4.4).
 */
void foc_seq_mech_align_start(struct foc_seq *s, const struct foc_harm *h);

/**
 * \brief Pick the best k, shift the frame by it and switch the terms on.
 *
 * \param corr If not NULL: normalised correlation of the best k (1: the
 *        residual is all the terms; below ~0.5 the choice is doubtful).
 * \return k (0..pole_pairs-1), the terms then applied; or -1 without
 *         samples (nothing changes, the terms back as they were).
 */
int foc_seq_mech_align_stop(struct foc_seq *s, float *corr);

/**
 * \brief Set the speed-feedback low-pass of the position loop (see
 *        foc_seq_cfg.bw_wfb_hz) at any time; its state is kept.
 *        \p hz <= 0, NaN or +Inf: off.
 */
void foc_seq_set_speed_filter(struct foc_seq *s, float hz);

/**
 * \brief Set the speed observer (see foc_seq_cfg.bw_obs_hz) at any time;
 *        its state is kept. \p hz <= 0, NaN, +Inf or above a fifth of the
 *        step rate: off.
 */
void foc_seq_set_observer(struct foc_seq *s, float hz);

/**
 * \brief Close the speed loop on the observer's speed instead of the
 *        low-passed angle difference, with the observer's poles at \p hz
 *        while it runs (see foc_seq_cfg.bw_obs_loop_hz); \p hz as in
 *        foc_seq_set_observer(), off: back to the difference.
 */
void foc_seq_set_observer_feedback(struct foc_seq *s, float hz);

/**
 * \brief Change the loop bandwidths at any time, for tuning: the speed PI
 *        as foc_seq_cfg.bw_speed_hz (from the configured J / K_t; the
 *        integrator is kept) and, with the position loop, its gain as
 *        foc_seq_cfg.bw_pos_hz. Negative or non-finite values count as 0.
 */
void foc_seq_set_gains(struct foc_seq *s, float bw_speed_hz, float bw_pos_hz);

/**
 * \brief Current mode: RUN commands i_q = \p iq (A, clamped to +-i_max, NaN
 *        as 0) with no speed or position loop, so the rotor turns freely
 *        under the resulting torque. Beyond w_max no i_q drives in the
 *        direction of motion (braking i_q stays).
 *
 * Only with the position loop (as foc_seq_set_position()); ignored
 * otherwise. The position and speed feedback keep running, and the
 * position reference, the reference speed and the speed-PI integrator
 * follow the rotor and \p iq, so a later foc_seq_set_speed() or
 * foc_seq_set_position() continues from the present state without a jump.
 *
 * \return true if accepted.
 */
bool foc_seq_set_current(struct foc_seq *s, float iq);

/**
 * \brief Scale the q-current limit (foc_seq_cfg.i_max) by \p k, 0..1, from
 *        the next step on: the over-temperature derating (foc_temp.derate).
 *        Out of range clamps, NaN counts as 0. The start currents (i_start,
 *        i_pol) are not scaled.
 */
void foc_seq_derate(struct foc_seq *s, float k);

/** \brief Whether foc_seq_set_position() is available. */
FOC_INLINE bool foc_seq_has_position(const struct foc_seq *s)
{
	return s->hfi != 0U && s->k_pos > 0.0f;
}

/** \brief Request a stop; also clears a FAULT. Takes effect at the next step. */
FOC_INLINE void foc_seq_stop(struct foc_seq *s)
{
	s->run = 0U;
}

/**
 * \brief Run one sequencer step on the latest status and write the command.
 *
 * \return The command, also kept in s->cmd; always finite.
 */
const struct foc_cmd *foc_seq_step(struct foc_seq *s, const struct foc_status *st);

#ifdef __cplusplus
}
#endif

#endif /* PMSM_FOC_H_ */
