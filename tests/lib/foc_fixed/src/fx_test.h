/*
 * SPDX-License-Identifier: MIT
 *
 * Double references for the fixed-point tests.
 */

#ifndef PMSM_TEST_FX_TEST_H_
#define PMSM_TEST_FX_TEST_H_

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc_fixed.h>

#define FX_ONE  268435456.0
#define FX_TURN 4294967296.0

/** \brief foc_q as double (value per unit). */
static inline double fx_d(foc_q x)
{
	return (double)x / FX_ONE;
}

/** \brief Angle as turns in [0, 1). */
static inline double fx_turns(foc_ang a)
{
	return (double)a / FX_TURN;
}

/** \brief Gain value as double. */
static inline double fx_gain_d(struct foc_q_gain g)
{
	return ldexp((double)g.m, -(int)g.sh);
}

/** \brief Smallest |a - b| between two angles in turns, modulo one turn. */
static inline double fx_turn_err(double a, double b)
{
	double d = fmod(a - b, 1.0);

	if (d > 0.5) {
		d -= 1.0;
	} else if (d < -0.5) {
		d += 1.0;
	}
	return fabs(d);
}

/** \brief xorshift32 for the random sweeps. */
static inline uint32_t fx_rand(uint32_t *s)
{
	*s ^= *s << 13;
	*s ^= *s >> 17;
	*s ^= *s << 5;
	return *s;
}

/** \brief Edge values of an int32_t foc_q. */
static const int32_t fx_edge[] = {
	INT32_MIN, INT32_MIN + 1, -FOC_Q_MAX / 2, -FOC_Q_ONE - 1, -FOC_Q_ONE,    -1,        0,
	1,         FOC_Q_ONE,     FOC_Q_ONE + 1,  FOC_Q_MAX / 2,  INT32_MAX - 1, INT32_MAX,
};

#define FX_N_EDGE ARRAY_SIZE(fx_edge)

#endif /* PMSM_TEST_FX_TEST_H_ */
