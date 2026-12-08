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
 * them in a row. Plain C, no Zephyr includes.
 */

#ifndef MOTOR_DEMO_TOUCH_H_
#define MOTOR_DEMO_TOUCH_H_

#include <stdbool.h>

/** Front end: load resistor (ohm), tap capacitor (F), both diode drops (V). */
#define TOUCH_RL_OHM 47.0e3f
#define TOUCH_CM_F   47.0e-12f
#define TOUCH_VD_V   0.5f

/** Length of the moving mean, s: one 50 Hz period. */
#define TOUCH_WIN_S         0.02f
/** Most samples in it: steps down to 0.5 ms; with longer steps the mean covers fewer. */
#define TOUCH_WIN_MAX       40
/** After the bridge starts switching the pump settles for this long, s. */
#define TOUCH_SETTLE_S      0.1f
/**
 * Touched below the reference by this fraction of it, released again above
 * this one (bench with R_m fitted, docs/LOG.md v4: light taps are 1.7-5 %
 * deep; hands off nothing is flagged down to 0.75 %, the level varies by
 * 0.3 %).
 */
#define TOUCH_ON_FRAC       0.0125f
#define TOUCH_OFF_FRAC      0.006f
/** ... or once this fraction of the dip is recovered (the level may have moved). */
#define TOUCH_REC_FRAC      0.6f
/** The reference follows the mean with this time constant while not touched, s. */
#define TOUCH_REF_S         0.15f
/** A tap is a touch of this length, s (bench: 38-116 ms). */
#define TOUCH_TAP_MIN_S     0.02f
#define TOUCH_TAP_MAX_S     0.18f
/** A touch longer than this is the new reference level, s. */
#define TOUCH_LONG_S        (TOUCH_TAP_MAX_S + 0.05f)
/**
 * The second tap starts at most this long after the first one ended, s (bench:
 * 43-165 ms; a hand spinning the rotor touches every 195 ms or slower).
 */
#define TOUCH_GAP_MAX_S     0.19f
/** The first tap starts after at least this long without a touch, s ... */
#define TOUCH_QUIET_S       0.5f
/** ... or this long after a double tap (bench: double taps in a row, 0.43 s apart). */
#define TOUCH_QUIET_EVENT_S 0.3f
/**
 * Above this motor current (A) nothing is evaluated: a hand forces the
 * rotor, and the pump output rises with the current (bench: +8 % at 0.8 A).
 */
#define TOUCH_I_MAX_A       0.25f
/** Bus voltage below which the reading is not evaluated, V. */
#define TOUCH_VBUS_MIN_V    5.0f

/** \brief Detector state; set up with touch_init(). */
struct touch {
	float k;                  /**< Pump gain R_L f_pwm C_m. */
	float vd;                 /**< Both diode drops, V. */
	float win[TOUCH_WIN_MAX]; /**< Last ratios. */
	unsigned int idx;         /**< Next slot of \p win. */
	unsigned int fill;        /**< Valid slots. */
	float dt;                 /**< Mean step, s. */
	float r;                  /**< Mean ratio over the last TOUCH_WIN_S. */
	float base;               /**< Reference: the level of \p r before a touch. */
	float min;                /**< Lowest \p r of the running touch. */
	float t_gate;             /**< Time since the evaluation started, s. */
	float t_touch;            /**< Length of the running touch, s. */
	float t_gap;    /**< Time since the last touch ended, s (at most TOUCH_QUIET_S). */
	bool have_base; /**< \p base is set. */
	bool touched;   /**< In a touch. */
	bool quiet;     /**< The running touch started after TOUCH_QUIET_S without one. */
	bool first;     /**< One tap seen, waiting for the second. */
};

/**
 * \brief Set up the detector for a PWM frequency of \p f_pwm Hz.
 *
 * \p rl ohm, \p cm F and \p vd V describe the front end (TOUCH_RL_OHM,
 * TOUCH_CM_F, TOUCH_VD_V). Non-finite or non-positive values give a
 * detector that never reports.
 */
void touch_init(struct touch *t, float f_pwm, float rl, float cm, float vd);

/** \brief Forget the reference and the taps (keeps the front-end values). */
void touch_reset(struct touch *t);

/**
 * \brief The bridge stopped switching (or the steps paused): forget the
 *        window, the reference and the taps. As a step with the gate off.
 *        A first tap may follow as soon as the evaluation runs again.
 */
void touch_pause(struct touch *t);

/**
 * \brief Divider ratio (housing swing / V_bus) from the pump output \p vout V
 *        at the bus voltage \p vbus V.
 */
float touch_ratio(const struct touch *t, float vout, float vbus);

/** \brief Inverse of touch_ratio(): the pump output for the ratio \p r, V. */
float touch_vout(const struct touch *t, float r, float vbus);

/**
 * \brief One step, \p dt s after the previous one (about 1 ms; the moving
 *        mean adapts to the mean step).
 *
 * \p vout is the pump output in V, \p vbus the bus voltage in V, \p i_abs
 * the magnitude of the motor current in A (smoothed over about 10 ms),
 * \p gate is true while the bridge switches. With a non-finite \p vout,
 * \p vbus, \p i_abs or \p dt nothing changes. With the gate off, or
 * \p i_abs at TOUCH_I_MAX_A or above, nothing is evaluated and the
 * reference is taken anew afterwards; after a high current a first tap
 * needs TOUCH_QUIET_S without a touch again.
 *
 * \return true once, when the second tap of a double tap is released. A
 *         double tap is two taps (TOUCH_TAP_MIN_S..TOUCH_TAP_MAX_S) at most
 *         TOUCH_GAP_MAX_S apart, the first after TOUCH_QUIET_S without a touch
 *         (TOUCH_QUIET_EVENT_S after a double tap).
 */
bool touch_step(struct touch *t, float vout, float vbus, float i_abs, bool gate, float dt);

#endif /* MOTOR_DEMO_TOUCH_H_ */
