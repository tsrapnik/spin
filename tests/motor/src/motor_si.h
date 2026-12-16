/*
 * SPDX-License-Identifier: MIT
 *
 * motor.h numbers from and to SI doubles, so the test bodies are the same in
 * both builds: motor_value is float SI (CONFIG_PMSM_FOC_FLOAT) or int32_t
 * milli-SI (CONFIG_PMSM_FOC_FIXED; torque uNm, motor_cycle_period() ns).
 */

#ifndef TESTS_MOTOR_MOTOR_SI_H_
#define TESTS_MOTOR_MOTOR_SI_H_

#include <math.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <pmsm/motor.h>

#if defined(CONFIG_PMSM_FOC_FIXED)

/** \brief motor_value has NaN and Inf (the float build). */
#define MOTOR_NONFINITE 0

/** \brief Resolution of motor_value in SI: added to tolerances finer than it. */
#define M_TOL 1e-3

/** \brief Stand-ins for NaN and Inf (only used when MOTOR_NONFINITE). */
#define M_NAN 0
#define M_INF 0

static inline motor_value m_scaled(double x, double scale)
{
	double y = round(x * scale);

	return (motor_value)((y > INT32_MAX) ? INT32_MAX : ((y < INT32_MIN) ? INT32_MIN : y));
}

/** \brief \p x (SI) as a motor_value. */
static inline motor_value mv(double x)
{
	return m_scaled(x, 1e3);
}

/** \brief A torque \p nm (Nm) as a motor_value. */
static inline motor_value mv_torque(double nm)
{
	return m_scaled(nm, 1e6);
}

/** \brief A motor_value in SI. */
static inline double si(motor_value v)
{
	return (double)v * 1e-3;
}

/** \brief motor_cycle_period() in s. */
static inline double cycle_s(const struct device *dev)
{
	return (double)motor_cycle_period(dev) * 1e-9;
}

#else

#define MOTOR_NONFINITE 1
#define M_TOL           0.0
#define M_NAN           NAN
#define M_INF           INFINITY

static inline motor_value mv(double x)
{
	return (motor_value)x;
}

static inline motor_value mv_torque(double nm)
{
	return (motor_value)nm;
}

static inline double si(motor_value v)
{
	return (double)v;
}

static inline double cycle_s(const struct device *dev)
{
	return (double)motor_cycle_period(dev);
}

#endif

#endif /* TESTS_MOTOR_MOTOR_SI_H_ */
