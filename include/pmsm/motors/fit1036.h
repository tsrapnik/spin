/*
 * SPDX-License-Identifier: MIT
 */

/**
 * \file
 * \brief DFRobot FIT1036 on the X-NUCLEO-IHM16M1: one parameter set for the
 * devicetree (integers with unit suffixes) and for C (floats, SI units).
 *
 * Measured values, docs/HARDWARE.md and the PLAN insights (M5.1, M5.2):
 * - Resistance: 1.93 ohm winding plus about 0.6 ohm per bridge leg
 *   (STSPIN830 on-resistance and shunt). The controller computes voltages
 *   from duties, so it sees the sum; the sim lumps the bridge into the
 *   winding, so plant and controller use the same value.
 * - Inductance 0.63 mH, flux linkage 9.6 mWb, 11 pole pairs.
 * - Inertia: estimate (rotor ring), not measured yet.
 *
 * Devicetree: include <pmsm/fit1036.dtsi> and expand FIT1036_DT_MOTOR in a
 * pmsm,motor or pmsm,sim-power-stage node.
 */

#ifndef PMSM_MOTORS_FIT1036_H_
#define PMSM_MOTORS_FIT1036_H_

/** \brief Winding resistance per phase, micro-ohm (measured). */
#define FIT1036_WINDING_MICRO_OHMS 1930000
/** \brief IHM16M1 bridge leg resistance in series with each phase, micro-ohm (measured). */
#define FIT1036_BRIDGE_MICRO_OHMS  600000

/** \brief Effective phase resistance (winding + bridge), micro-ohm. */
#define FIT1036_RESISTANCE_MICRO_OHMS     2530000
/** \brief Phase inductance, nano-henry. */
#define FIT1036_INDUCTANCE_NANO_HENRIES   630000
/** \brief Permanent-magnet flux linkage, micro-weber. */
#define FIT1036_FLUX_LINKAGE_MICRO_WEBERS 9600
/** \brief Pole pairs. */
#define FIT1036_POLE_PAIRS                11
/** \brief Rotor inertia, nano-kg-m^2 (estimate). */
#define FIT1036_INERTIA_NANO_KG_M2        6000

/** \brief Effective phase resistance, ohm. */
#define FIT1036_RS  (FIT1036_RESISTANCE_MICRO_OHMS * 1e-6f)
/** \brief Phase inductance, H. */
#define FIT1036_LS  (FIT1036_INDUCTANCE_NANO_HENRIES * 1e-9f)
/** \brief Flux linkage, Wb. */
#define FIT1036_PSI (FIT1036_FLUX_LINKAGE_MICRO_WEBERS * 1e-6f)
/** \brief Pole pairs. */
#define FIT1036_PP  ((unsigned int)FIT1036_POLE_PAIRS)
/** \brief Rotor inertia, kg-m^2. */
#define FIT1036_J   (FIT1036_INERTIA_NANO_KG_M2 * 1e-9f)

#endif /* PMSM_MOTORS_FIT1036_H_ */
