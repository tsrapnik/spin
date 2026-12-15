/*
 * SPDX-License-Identifier: MIT
 *
 * SI <-> per-unit conversions for the fixed sequencer tests: the float
 * tests' settings (mechanical rad/s, A, s) on assumed bases.
 */

#ifndef PMSM_TEST_SEQ_TEST_H_
#define PMSM_TEST_SEQ_TEST_H_

#include <math.h>
#include <stdint.h>
#include <pmsm/foc_fixed.h>
#include "fx_test.h"

#define ST_PP 11U    /* pole pairs */
#define ST_IB 2.0    /* current base, A */
#define ST_WB 2000.0 /* electrical speed base, rad/s */
#define ST_TS 1e-3   /* step, s */
#define ST_PI 3.14159265358979323846

/** \brief Per-unit Q3.28 of x (runtime). */
static inline foc_q st_q(double x)
{
	return (foc_q)llround(x * FX_ONE);
}

/** \brief Gain of value x. */
static inline struct foc_q_gain st_gain(double x)
{
	return foc_q_gain_ratio(llround(x * 1099511627776.0), (int64_t)1 << 40);
}

/** \brief Mechanical rad/s to electrical per-unit speed. */
static inline foc_q st_w(double w)
{
	return st_q(w * ST_PP / ST_WB);
}

/** \brief Electrical per-unit speed to mechanical rad/s. */
static inline double st_wd(foc_q w)
{
	return fx_d(w) * ST_WB / ST_PP;
}

/** \brief Current, A to per unit. */
static inline foc_q st_i(double a)
{
	return st_q(a / ST_IB);
}

/** \brief Current, per unit to A. */
static inline double st_id(foc_q i)
{
	return fx_d(i) * ST_IB;
}

/** \brief Mechanical radians to an electrical position. */
static inline foc_pos st_pos(double x)
{
	return (foc_pos)llround(x * ST_PP / (2.0 * ST_PI) * FX_TURN);
}

/** \brief Electrical position to mechanical radians. */
static inline double st_posd(int64_t p)
{
	return (double)p / FX_TURN * 2.0 * ST_PI / ST_PP;
}

/** \brief Acceleration, mechanical rad/s^2, to speed change per step. */
static inline foc_q st_acc(double a)
{
	return st_w(a * ST_TS);
}

/** \brief Crossover in Hz to per-unit angular frequency. */
static inline foc_q st_bw(double hz)
{
	return st_q(2.0 * ST_PI * hz / ST_WB);
}

/** \brief k_acc for inertia j (kg m^2) and flux psi (V s). */
static inline struct foc_q_gain st_kacc(double j, double psi)
{
	double kt = 1.5 * ST_PP * psi;

	return st_gain(ST_PP * kt * ST_IB * ST_TS / (j * ST_WB));
}

/** \brief Common settings: step, its period in us, the rotor model. */
static inline void st_base(struct foc_seq_cfg *c, double j, double psi)
{
	c->ts = st_gain(ST_TS * ST_WB);
	c->ts_us = 1000U;
	c->pole_pairs = ST_PP;
	c->k_acc = st_kacc(j, psi);
}

#endif /* PMSM_TEST_SEQ_TEST_H_ */
