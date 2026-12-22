/*
 * SPDX-License-Identifier: MIT
 *
 * Per-unit bases of the fixed-point core (CONFIG_PMSM_FOC_FIXED), derived at
 * compile time from the devicetree the application already has: no Kconfig,
 * nothing new to write. With several pmsm,motor nodes each base is the
 * largest over all of them, so one set of bases fits every motor.
 *
 * Primary bases:
 * - current: full-scale current of the motor's power stage, 2048 counts
 *   (the bipolar range of a 12-bit ADC around mid-scale), so a sample count
 *   is 2^-11 of the base;
 * - voltage: vbus-max-millivolts;
 * - speed (electrical): max-speed-rpm x pole-pairs x 2 (headroom of 2).
 *
 * Derived: time T = 1 / speed, resistance R = V / I, inductance L = R x T,
 * flux linkage psi = V x T.
 *
 * Per-unit values are Q3.28 in int32_t: range +-8 bases. The BUILD_ASSERTs
 * below reject a motor whose parameters do not fit, naming the devicetree
 * property to change. docs/INTEGRATION.md, "Fixed-point scales", explains
 * each one.
 */

#ifndef PMSM_SCALE_H_
#define PMSM_SCALE_H_

#include <stdint.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>
#include <pmsm/power_stage_scale.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief Fixed-point per-unit scales
 * \defgroup pmsm_scale Fixed-point scales
 * \{
 */

/** \brief Fraction bits of the per-unit format (Q3.28). */
#define PMSM_PU_FRAC_BITS 28

/** \brief Largest per-unit magnitude the format holds, in bases. */
#define PMSM_PU_RANGE 8

/** \brief Sample counts per current base (2^11). */
#define PMSM_PU_CURRENT_COUNTS 2048U

/**
 * \brief \p x in units of \p base as Q3.28, rounded (integer constant expression).
 *
 * \p x and \p base in the same unit, \p x >= 0, \p x < 2^35, \p base > 0;
 * the result must be below #PMSM_PU_RANGE bases (check with
 * PMSM_PU_FITS()).
 */
#define PMSM_PU_Q28(x, base)                                                                       \
	((int32_t)((((uint64_t)(x) << PMSM_PU_FRAC_BITS) + (uint64_t)(base) / 2U) /                \
		   (uint64_t)(base)))

/** \brief \p x (>= 0) is below #PMSM_PU_RANGE times \p base. */
#define PMSM_PU_FITS(x, base) ((uint64_t)(x) < (uint64_t)PMSM_PU_RANGE * (uint64_t)(base))

/**
 * \name Bases of one pmsm,motor node
 * Integer constant expressions; the global bases below are their maxima.
 * \{
 */

/** \brief Current base of motor \p node: its power stage's full scale, uA. */
#define PMSM_MOTOR_BASE_CURRENT_UA(node)                                                           \
	((uint64_t)PMSM_PU_CURRENT_COUNTS * PMSM_PS_CURRENT_LSB_UA(DT_PHANDLE(node, power_stage)))

/** \brief Voltage base of motor \p node: vbus-max-millivolts, mV. */
#define PMSM_MOTOR_BASE_VOLTAGE_MV(node) ((uint64_t)DT_PROP(node, vbus_max_millivolts))

/**
 * \brief Electrical speed base of motor \p node, mrad/s, rounded:
 *        max-speed-rpm x pole-pairs x 2 x 2 pi / 60.
 */
#define PMSM_MOTOR_BASE_SPEED_MRAD_S(node)                                                         \
	(((uint64_t)DT_PROP(node, max_speed_rpm) * DT_PROP(node, pole_pairs) * 2094395102ULL +     \
	  5000000U) /                                                                              \
	 10000000U)

/** \} */

/** \cond INTERNAL_HIDDEN */
/*
 * Largest of expr(node) over the pmsm,motor nodes, as an integer constant
 * expression: the size of a union of char arrays, one per node.
 */
#define Z_PMSM_MAX_MEMBER(node, expr) char UTIL_CAT(z_m, DT_DEP_ORD(node))[expr(node)];
#define Z_PMSM_MOTOR_MAX(expr)                                                                     \
	((uint64_t)sizeof(                                                                         \
		union {DT_FOREACH_STATUS_OKAY_VARGS(pmsm_motor, Z_PMSM_MAX_MEMBER, expr)}))
/** \endcond */

#if DT_HAS_COMPAT_STATUS_OKAY(pmsm_motor) || defined(__DOXYGEN__)

/**
 * \name Global bases (largest over all pmsm,motor nodes)
 * \{
 */

/** \brief Current base, uA. */
#define PMSM_BASE_CURRENT_UA   Z_PMSM_MOTOR_MAX(PMSM_MOTOR_BASE_CURRENT_UA)
/** \brief Voltage base, mV. */
#define PMSM_BASE_VOLTAGE_MV   Z_PMSM_MOTOR_MAX(PMSM_MOTOR_BASE_VOLTAGE_MV)
/** \brief Electrical speed base, mrad/s. */
#define PMSM_BASE_SPEED_MRAD_S Z_PMSM_MOTOR_MAX(PMSM_MOTOR_BASE_SPEED_MRAD_S)

/** \brief Time base 1 / speed, ns, rounded. */
#define PMSM_BASE_TIME_NS                                                                          \
	((1000000000000ULL + PMSM_BASE_SPEED_MRAD_S / 2U) / PMSM_BASE_SPEED_MRAD_S)
/** \brief Resistance base V / I, uOhm, rounded. */
#define PMSM_BASE_RESISTANCE_UOHM                                                                  \
	((PMSM_BASE_VOLTAGE_MV * 1000000000ULL + PMSM_BASE_CURRENT_UA / 2U) / PMSM_BASE_CURRENT_UA)
/** \brief Inductance base R x T = R / speed, nH, rounded. */
#define PMSM_BASE_INDUCTANCE_NH                                                                    \
	((PMSM_BASE_RESISTANCE_UOHM * 1000000ULL + PMSM_BASE_SPEED_MRAD_S / 2U) /                  \
	 PMSM_BASE_SPEED_MRAD_S)
/** \brief Flux-linkage base V x T = V / speed, nWb, rounded. */
#define PMSM_BASE_FLUX_NWB                                                                         \
	((PMSM_BASE_VOLTAGE_MV * 1000000000ULL + PMSM_BASE_SPEED_MRAD_S / 2U) /                    \
	 PMSM_BASE_SPEED_MRAD_S)

/** \} */

/**
 * \name Conversions to per unit (Q3.28), integer constant expressions
 * \{
 */

/** \brief Current \p ua (uA, >= 0) per unit. */
#define PMSM_PU_CURRENT(ua)      PMSM_PU_Q28(ua, PMSM_BASE_CURRENT_UA)
/** \brief Voltage \p mv (mV, >= 0) per unit. */
#define PMSM_PU_VOLTAGE(mv)      PMSM_PU_Q28(mv, PMSM_BASE_VOLTAGE_MV)
/** \brief Electrical speed \p mrad_s (mrad/s, >= 0) per unit. */
#define PMSM_PU_SPEED(mrad_s)    PMSM_PU_Q28(mrad_s, PMSM_BASE_SPEED_MRAD_S)
/** \brief Resistance \p uohm (uOhm) per unit. */
#define PMSM_PU_RESISTANCE(uohm) PMSM_PU_Q28(uohm, PMSM_BASE_RESISTANCE_UOHM)
/** \brief Inductance \p nh (nH) per unit. */
#define PMSM_PU_INDUCTANCE(nh)   PMSM_PU_Q28(nh, PMSM_BASE_INDUCTANCE_NH)
/** \brief Flux linkage \p uwb (uWb) per unit. */
#define PMSM_PU_FLUX(uwb)        PMSM_PU_Q28((uint64_t)(uwb) * 1000U, PMSM_BASE_FLUX_NWB)
/** \brief A time of \p ns per unit (rounded to ns first). */
#define PMSM_PU_TIME_NS(ns)      PMSM_PU_Q28(ns, PMSM_BASE_TIME_NS)

/**
 * \brief PWM period of the power stage of motor \p node per unit:
 *        speed base / pwm-frequency-hz.
 */
#define PMSM_PU_CYCLE_TIME(node)                                                                   \
	PMSM_PU_Q28(PMSM_BASE_SPEED_MRAD_S,                                                        \
		    (uint64_t)DT_PROP(DT_PHANDLE(node, power_stage), pwm_frequency_hz) * 1000U)

/**
 * \brief Controller period of motor \p node per unit: the PWM period times
 *        the power stage's control-divider.
 */
#define PMSM_PU_CONTROL_TIME(node)                                                                 \
	PMSM_PU_Q28(DT_PROP(DT_PHANDLE(node, power_stage), control_divider) *                      \
			    (uint64_t)PMSM_BASE_SPEED_MRAD_S,                                      \
		    (uint64_t)DT_PROP(DT_PHANDLE(node, power_stage), pwm_frequency_hz) * 1000U)

/**
 * \brief Current count of the power stage of motor \p node as Q3.28 per unit
 *        (a shift when the motor has the largest full-scale current).
 */
#define PMSM_PU_CURRENT_LSB(node)                                                                  \
	PMSM_PU_CURRENT(PMSM_PS_CURRENT_LSB_UA(DT_PHANDLE(node, power_stage)))

/** \brief Bus-voltage count of the power stage of motor \p node, Q3.28 per unit. */
#define PMSM_PU_VBUS_LSB(node)                                                                     \
	PMSM_PU_Q28(PMSM_PS_VBUS_LSB_UV(DT_PHANDLE(node, power_stage)),                            \
		    PMSM_BASE_VOLTAGE_MV * 1000U)

/** \} */

/** \cond INTERNAL_HIDDEN */
/* The parameters of motor node that must fit the per-unit range. */
#define Z_PMSM_SCALE_CHECK(node)                                                                   \
	BUILD_ASSERT(                                                                              \
		PMSM_PU_FITS(DT_PROP(node, resistance_micro_ohms), PMSM_BASE_RESISTANCE_UOHM),     \
		DT_NODE_PATH(node) ": resistance-micro-ohms exceeds 8 resistance bases "           \
				   "(vbus-max-millivolts / full-scale current): raise "            \
				   "vbus-max-millivolts or lower the power stage's full-scale "    \
				   "current (docs/INTEGRATION.md, Fixed-point scales)");           \
	BUILD_ASSERT(PMSM_PU_FITS(MAX(DT_PROP(node, inductance_nano_henries),                      \
				      MAX(DT_PROP(node, d_inductance_nano_henries),                \
					  DT_PROP(node, q_inductance_nano_henries))),              \
				  PMSM_BASE_INDUCTANCE_NH),                                        \
		     DT_NODE_PATH(node) ": inductance-nano-henries (or d-/q-) exceeds 8 "          \
					"inductance bases (resistance base / speed base): lower "  \
					"max-speed-rpm, raise vbus-max-millivolts or lower the "   \
					"full-scale current (docs/INTEGRATION.md, Fixed-point "    \
					"scales)");                                                \
	BUILD_ASSERT(PMSM_PU_FITS((uint64_t)DT_PROP(node, flux_linkage_micro_webers) * 1000U,      \
				  PMSM_BASE_FLUX_NWB),                                             \
		     DT_NODE_PATH(node) ": flux-linkage-micro-webers x speed base exceeds 8 "      \
					"voltage bases: lower max-speed-rpm or raise "             \
					"vbus-max-millivolts (docs/INTEGRATION.md, Fixed-point "   \
					"scales)");                                                \
	BUILD_ASSERT(PMSM_PU_FITS(DT_PROP(node, trip_current_milliamps) * 1000ULL,                 \
				  PMSM_BASE_CURRENT_UA),                                           \
		     DT_NODE_PATH(node) ": trip-current-milliamps exceeds 8 current bases (the "   \
					"power stage's full-scale current)");                      \
	BUILD_ASSERT(                                                                              \
		PMSM_PU_FITS(PMSM_BASE_SPEED_MRAD_S,                                               \
			     (uint64_t)DT_PROP(DT_PHANDLE(node, power_stage), pwm_frequency_hz) *  \
				     1000U),                                                       \
		DT_NODE_PATH(node) ": the PWM period exceeds 8 time bases: raise "                 \
				   "pwm-frequency-hz or lower max-speed-rpm");                     \
	/* Split cycle: the angle advance, (1.5 N + 1) PWM periods, below (2 N + 1). */            \
	BUILD_ASSERT(                                                                              \
		PMSM_PU_FITS(PMSM_BASE_SPEED_MRAD_S *                                              \
				     (2U * (uint64_t)DT_PROP(DT_PHANDLE(node, power_stage),        \
							     control_divider) +                    \
				      1U),                                                         \
			     (uint64_t)DT_PROP(DT_PHANDLE(node, power_stage), pwm_frequency_hz) *  \
				     1000U),                                                       \
		DT_NODE_PATH(node) ": the controller's angle advance exceeds 8 time bases: "       \
				   "lower control-divider or max-speed-rpm");

/* Bases themselves: non-zero, and small enough for the conversions above. */
BUILD_ASSERT(
	PMSM_BASE_CURRENT_UA > 0U && PMSM_BASE_CURRENT_UA < (1ULL << 31),
	"pmsm,motor: the power stage's full-scale current (2048 counts) must be in 1 uA..2 kA");
BUILD_ASSERT(PMSM_BASE_VOLTAGE_MV > 0U, "pmsm,motor: vbus-max-millivolts must be > 0");
BUILD_ASSERT(PMSM_BASE_SPEED_MRAD_S > 0U, "pmsm,motor: max-speed-rpm and pole-pairs must be > 0");
BUILD_ASSERT(PMSM_BASE_INDUCTANCE_NH > 0U && PMSM_BASE_FLUX_NWB > 0U,
	     "pmsm,motor: speed base too high for the voltage base: lower max-speed-rpm");

DT_FOREACH_STATUS_OKAY(pmsm_motor, Z_PMSM_SCALE_CHECK)
/** \endcond */

#endif /* DT_HAS_COMPAT_STATUS_OKAY(pmsm_motor) */

/** \} */

#ifdef __cplusplus
}
#endif

#endif /* PMSM_SCALE_H_ */
