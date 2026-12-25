/*
 * SPDX-License-Identifier: MIT
 *
 * The simulated motor behind the sim power stage, for the motor tests, in
 * doubles only: pmsm/plant.h brings the float core's types (pmsm/foc.h),
 * which must not meet the fixed core's (pmsm/motor.h in the fixed build) in
 * one file. sim_plant.c is the only test file that includes plant.h.
 */

#ifndef TESTS_MOTOR_SIM_PLANT_H_
#define TESTS_MOTOR_SIM_PLANT_H_

#include <stdbool.h>

/** \brief Copy of the simulated rotor and currents, SI. */
struct sim_rotor {
	double wm;      /**< Mechanical speed, rad/s. */
	double theta_m; /**< Mechanical angle, rad, unwrapped. */
	double theta_e; /**< Electrical angle, rad. */
	double id, iq;  /**< Rotor-frame currents, A. */
	double pp;      /**< Pole pairs. */
};

/** \brief Copy of the simulated motor. */
struct sim_rotor plant_get(void);

/** \brief Rotor back to standstill at angle 0. */
void plant_reset(void);

/** \brief Rotor to electrical angle \p theta_e with Coulomb friction \p t_fric (Nm). */
void plant_rotor_at(double theta_e, double t_fric);

/** \brief Load torque \p t (Nm, positive opposes positive speed). */
void plant_load(double t);

/**
 * \brief Rotor to \p theta_e resting in the measured FIT1036 detent (second
 *        harmonic) with its friction (smoothing 0.01 rad/s).
 */
void plant_detent_rest(double theta_e);

/** \brief |i| of the simulated motor without the lock: for the excitation source (interrupt). */
double plant_current_now(void);

/**
 * \brief Split the simulated phase resistance into winding \p rw (at
 *        \p t_ref, coefficient \p alpha) and bridge \p r_bridge, and hold
 *        the winding at \p tw (no heat flow). plant_reset() does not undo it.
 */
void plant_winding(double rw, double r_bridge, double alpha, double t_ref, double tw);

/** \brief Winding resistance of the simulated motor now, ohm. */
double plant_rw_now(void);

/** \brief Hold the sim power stage's break input active or release it. */
void sim_brk(bool active);

/** \brief Current-sense offsets of the sim power stage, A. */
void sim_offset(double a, double b, double c);

/** \brief Run the slow path (split cycle) \p periods PWM periods late; 0: in time. */
void sim_deferred_delay(unsigned int periods);

#endif /* TESTS_MOTOR_SIM_PLANT_H_ */
