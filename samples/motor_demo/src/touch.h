/*
 * SPDX-License-Identifier: MIT
 *
 * Double tap on the motor housing (docs/PLAN.md v4, circuit B). The housing
 * is a floating electrode: the bridge's common-mode edges drive it through
 * the winding-to-housing capacitance, a touch adds the body's capacitance to
 * earth and lowers its swing. A 47 pF tap and a diode charge pump turn the
 * swing into a DC voltage v_out on an ADC input. The detector inverts the
 * front end to the divider ratio r = housing swing / V_bus, looks for short
 * dips of its 20 ms mean below the level just before, and reports two of
 * them in a row. Plain C, no Zephyr includes; integers only (both builds:
 * the fixed-point build links no float).
 *
 * Units: voltages in uV or mV, currents in uA, times in us, the ratio and
 * the pump gain in Q24 (TOUCH_ONE = 1), fractions of the reference in ppm.
 */

#ifndef MOTOR_DEMO_TOUCH_H_
#define MOTOR_DEMO_TOUCH_H_

#include <stdbool.h>
#include <stdint.h>

/** \brief A ratio of 1 (Q24). */
#define TOUCH_ONE (1 << 24)

/** Front end: load resistor (ohm), tap capacitor (pF), both diode drops (uV). */
#define TOUCH_RL_OHM 47000U
#define TOUCH_CM_PF  47U
#define TOUCH_VD_UV  500000

/** Length of the moving mean, us: one 50 Hz period. */
#define TOUCH_WIN_US         20000U
/** Most samples in it: steps down to 0.5 ms; with longer steps the mean covers fewer. */
#define TOUCH_WIN_MAX        40
/** After the bridge starts switching the pump settles for this long, us. */
#define TOUCH_SETTLE_US      100000U
/**
 * Touched below the reference by this fraction of it, released again above
 * this one, ppm (bench with R_m fitted, docs/LOG.md v4: light taps are
 * 1.7-5 % deep; hands off nothing is flagged down to 0.75 %, the level
 * varies by 0.3 %).
 */
#define TOUCH_ON_PPM         12500
#define TOUCH_OFF_PPM        6000
/** ... or once this fraction of the dip is recovered (the level may have moved), ppm. */
#define TOUCH_REC_PPM        600000
/** The reference follows the mean with this time constant while not touched, us. */
#define TOUCH_REF_US         150000U
/** A tap is a touch of this length, us (bench: 38-116 ms). */
#define TOUCH_TAP_MIN_US     20000U
#define TOUCH_TAP_MAX_US     180000U
/** A touch longer than this is the new reference level, us. */
#define TOUCH_LONG_US        (TOUCH_TAP_MAX_US + 50000U)
/**
 * The second tap starts at most this long after the first one ended, us
 * (bench: 43-165 ms; a hand spinning the rotor touches every 195 ms or
 * slower).
 */
#define TOUCH_GAP_MAX_US     190000U
/** The first tap starts after at least this long without a touch, us ... */
#define TOUCH_QUIET_US       500000U
/** ... or this long after a double tap (bench: double taps in a row, 0.43 s apart), us. */
#define TOUCH_QUIET_EVENT_US 300000U
/**
 * Above this motor current (uA) nothing is evaluated: a hand forces the
 * rotor, and the pump output rises with the current (bench: +8 % at 0.8 A).
 */
#define TOUCH_I_MAX_UA       250000
/** Bus voltage below which the reading is not evaluated, mV. */
#define TOUCH_VBUS_MIN_MV    5000
/** Pump outputs are clamped to 0..this, uV. */
#define TOUCH_VOUT_MAX_UV    10000000

/** \brief Detector state; set up with touch_init(). */
struct touch {
	/** (1 + k) / k for the pump gain k = R_L f_pwm C_m, Q24; 0: disabled. */
	int64_t g;
	int32_t vd;                 /**< Both diode drops, uV. */
	int32_t win[TOUCH_WIN_MAX]; /**< Last ratios, Q24. */
	unsigned int idx;           /**< Next slot of \p win. */
	unsigned int fill;          /**< Valid slots. */
	uint32_t dt;                /**< Mean step, ns. */
	int32_t r;                  /**< Mean ratio over the last TOUCH_WIN_US, Q24. */
	int32_t base;               /**< Reference: the level of \p r before a touch, Q24. */
	int32_t min;                /**< Lowest \p r of the running touch, Q24. */
	uint32_t t_gate;            /**< Time since the evaluation started, us. */
	uint32_t t_touch;           /**< Length of the running touch, us. */
	uint32_t t_gap; /**< Time since the last touch ended, us (at most TOUCH_QUIET_US). */
	bool have_base; /**< \p base is set. */
	bool touched;   /**< In a touch. */
	bool quiet;     /**< The running touch started after TOUCH_QUIET_US without one. */
	bool first;     /**< One tap seen, waiting for the second. */
};

/**
 * \brief Set up the detector for a PWM frequency of \p f_pwm_hz.
 *
 * \p rl_ohm, \p cm_pf and \p vd_uv describe the front end (TOUCH_RL_OHM,
 * TOUCH_CM_PF, TOUCH_VD_UV). A pump gain k = R_L f_pwm C_m below 0.001,
 * or a negative \p vd_uv, gives a detector that never reports.
 */
void touch_init(struct touch *t, uint32_t f_pwm_hz, uint32_t rl_ohm, uint32_t cm_pf,
		int32_t vd_uv);

/** \brief Forget the reference and the taps (keeps the front-end values). */
void touch_reset(struct touch *t);

/**
 * \brief The bridge stopped switching (or the steps paused): forget the
 *        window, the reference and the taps. As a step with the gate off.
 *        A first tap may follow as soon as the evaluation runs again.
 */
void touch_pause(struct touch *t);

/**
 * \brief Divider ratio (housing swing / V_bus, Q24) from the pump output
 *        \p vout_uv at the bus voltage \p vbus_mv.
 *
 * \return The ratio, at most INT32_MAX; -1 if it cannot be evaluated (bus
 *         below TOUCH_VBUS_MIN_MV, or a disabled detector).
 */
int32_t touch_ratio(const struct touch *t, int32_t vout_uv, int32_t vbus_mv);

/** \brief Inverse of touch_ratio(): the pump output for the ratio \p r (Q24), uV. */
int32_t touch_vout(const struct touch *t, int32_t r, int32_t vbus_mv);

/**
 * \brief One step, \p dt_us after the previous one (about 1 ms; the moving
 *        mean adapts to the mean step).
 *
 * \p vout_uv is the pump output, \p vbus_mv the bus voltage, \p i_ua the
 * motor current (smoothed over about 10 ms; its magnitude counts), \p gate
 * is true while the bridge switches. With \p dt_us 0 or 1 s and above, or
 * a bus below TOUCH_VBUS_MIN_MV, nothing changes. With the gate off, or
 * |\p i_ua| at TOUCH_I_MAX_UA or above, nothing is evaluated and the
 * reference is taken anew afterwards; after a high current a first tap
 * needs TOUCH_QUIET_US without a touch again.
 *
 * \return true once, when the second tap of a double tap is released. A
 *         double tap is two taps (TOUCH_TAP_MIN_US..TOUCH_TAP_MAX_US) at most
 *         TOUCH_GAP_MAX_US apart, the first after TOUCH_QUIET_US without a
 *         touch (TOUCH_QUIET_EVENT_US after a double tap).
 */
bool touch_step(struct touch *t, int32_t vout_uv, int32_t vbus_mv, int32_t i_ua, bool gate,
		uint32_t dt_us);

#endif /* MOTOR_DEMO_TOUCH_H_ */
