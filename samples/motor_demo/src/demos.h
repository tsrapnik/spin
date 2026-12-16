/*
 * SPDX-License-Identifier: MIT
 *
 * The five demo applications of samples/motor_demo as plain C (no Zephyr
 * includes): pot reading and rotor position in, speed or position command
 * (or torque) out. main.c runs demo_step() every DEMO_PERIOD_MS and passes the result to
 * the motor device. Integers only, in the fixed-point build's motor units
 * (mrad, mrad/s, uNm; finer inside), so both builds run the same code and
 * the fixed one links no float.
 */

#ifndef MOTOR_DEMO_DEMOS_H_
#define MOTOR_DEMO_DEMOS_H_

#include <stdbool.h>
#include <stdint.h>

/** \brief The applications, in button order. */
enum demo_app {
	DEMO_SPEED = 0, /**< Pot centre 0 rpm, ends +-DEMO_SPEED_MAX_RPM. */
	DEMO_POSITION,  /**< The rotor follows the pot angle. */
	DEMO_MULTITURN, /**< Lower pot half: base; upper half: DEMO_TURNS further clockwise. */
	DEMO_KNOB,      /**< DEMO_DETENTS detents DEMO_DETENT_MDEG apart, end walls (torque). */
	DEMO_FREE,      /**< Zero friction: keeps any speed it is given by hand. */
	DEMO_COUNT,
};

/** \brief Settings, fixed at demo_init(). */
struct demo_cfg {
	/** +1 if positive motor positions/speeds are clockwise, else -1. */
	int32_t cw;
	/** Mechanical rotation of the pot end to end, mrad. */
	int32_t pot_range;
	/** Rotor inertia, 1e-9 kg m^2 (zero-friction gains). */
	int32_t inertia;
	/**
	 * Zero-friction feedforward: friction torque (uNm) at the speeds
	 * fric_rpm (ascending, > 0), the same for both directions; linear in
	 * between, the first value below, the last segment extended above.
	 * fric_n = 0: none.
	 */
	const int32_t *fric_rpm;
	const int32_t *fric_unm;
	unsigned int fric_n;
};

/** \brief What the motor should do after a step. */
struct demo_cmd {
	enum {
		DEMO_CMD_NONE = 0, /**< Keep the last command. */
		DEMO_CMD_SPEED,    /**< motor_set_speed(value). */
		DEMO_CMD_POSITION, /**< motor_set_position(value, speed). */
		DEMO_CMD_TORQUE,   /**< motor_set_torque(value). */
	} kind;
	int32_t value; /**< mrad/s, mrad or uNm. */
	int32_t speed; /**< Position moves: speed limit, mrad/s; 0: max-speed-rpm. */
};

/** \brief Knob damping, percent of DEMO_KNOB_ZETA_PERMILLE (bench: "demo damp"). */
extern int32_t demo_knob_damp_pct;

/** \brief State of the running application. */
struct demo {
	struct demo_cfg cfg;
	enum demo_app app;
	int32_t base;   /**< Reference position of the application, mrad. */
	int32_t last;   /**< Last commanded value (speed or position). */
	int detent;     /**< DEMO_KNOB: present detent (with hysteresis). */
	int32_t w_knob; /**< DEMO_KNOB: filtered fast speed, urad/s. */
	bool upper;     /**< DEMO_MULTITURN: at the far position. */
	int32_t w;      /**< DEMO_FREE, DEMO_KNOB: measured speed (10 ms), urad/s. */
	int32_t w_hat;  /**< DEMO_FREE: low-passed w, for the acceleration, urad/s. */
	int32_t t_hat;  /**< DEMO_FREE: residual friction estimate, nNm. */
	int32_t t_un;   /**< DEMO_FREE: J dw/dt, uNm. */
	int32_t w_set;  /**< DEMO_FREE: held speed, urad/s. */
	uint32_t calm;  /**< DEMO_FREE: free, time without a hand so far, us. */
	int32_t t_min;  /**< DEMO_FREE: ... its lowest J dw/dt, uNm. */
	int32_t t_max;  /**< DEMO_FREE: ... its highest J dw/dt, uNm. */
	bool hold;      /**< DEMO_FREE: holding w_set (else free, the hand moves it). */
	/** DEMO_KNOB: 2 sqrt(k J) of the detent spring and of the wall, 1e-9 Nm s/rad. */
	int32_t c_detent, c_wall;
};

/** \brief Step period of demo_step(), ms. */
#define DEMO_PERIOD_MS 1

/** \brief The pot reading at the end of its travel (ppm). */
#define DEMO_POT_ONE 1000000

#define DEMO_SPEED_MAX_RPM       1000
/** Pot dead band around the centre (ppm of half the travel) for 0 rpm. */
#define DEMO_SPEED_DEAD_PPM      40000
#define DEMO_TURNS               10
#define DEMO_DETENTS             4
/** Detent spacing, millidegrees (all knob angles are in millidegrees). */
#define DEMO_DETENT_MDEG         80000
/**
 * Knob: peak detent torque, uNm. Between the end detents the rotor sees only
 * this profile (plus friction compensation and damping): 0 within
 * DEMO_KNOB_DEAD_MDEG of a detent, from there rising to this peak
 * DEMO_KNOB_PEAK_PPM of the spacing further out, falling
 * to DEMO_KNOB_MID_UNM by DEMO_KNOB_FALL_PPM, flat from there and through zero at
 * the midpoint along a smooth ramp of +-DEMO_KNOB_MID_RAMP_MDEG: no point
 * between two detents is at rest but the midpoint itself.
 */
#define DEMO_KNOB_UNM            58000
/**
 * Knob: where the detent torque peaks, ppm of the spacing past the dead
 * band. DEMO_KNOB_UNM / DEMO_KNOB_PEAK_PPM sets the stiffness at the detent (and
 * with it the damping): at 0.25 Nm per unit (as 0.05 / 0.2) the rotor rests
 * quietly, at 0.33 it buzzes at many rest points (20-150 mA p-p). A stronger
 * click raises both together (LOG.md, knob: firmer detents).
 */
#define DEMO_KNOB_PEAK_PPM       232000
/** Knob: where the fall from the peak ends, ppm of the spacing past the dead band. */
#define DEMO_KNOB_FALL_PPM       350000
/**
 * Knob: torque from DEMO_KNOB_FALL_PPM to the midpoint, uNm. Above the cogging
 * (8 mNm) plus the standstill friction (2 mNm), so the rotor always snaps.
 */
#define DEMO_KNOB_MID_UNM        15000
/**
 * Knob: half width of the ramp through zero at the midpoint. A step there
 * (the torque jumping from +DEMO_KNOB_MID_UNM to -DEMO_KNOB_MID_UNM) felt like a
 * broken bearing ball; over +-6 deg it is a smooth tip over. The rotor can
 * only stop within ~0.5 deg of the midpoint (friction 2 mNm), where angle
 * noise and the cogging tip it either way.
 */
#define DEMO_KNOB_MID_RAMP_MDEG  6000
/**
 * Knob: beyond an end detent first the detent profile up to its peak, then a
 * wall rising to this torque (above max current: all of it), uNm.
 */
#define DEMO_KNOB_WALL_UNM       200000
/** Knob: ... over this distance past the peak. */
#define DEMO_KNOB_WALL_MDEG      10000
/**
 * Knob: no detent torque within this of a detent, and damping there only on
 * the smooth 10 ms speed. Above the noise of the HFI angle at rest
 * (sd <= 0.03 deg). Needed: at 0 the damping runs on the observer speed
 * through the centre and the rotor buzzes there (100-150 mA p-p); at 2 deg it
 * stopped anywhere in that play, 3 deg off after a flick (LOG.md, knob:
 * firmer detents).
 */
#define DEMO_KNOB_DEAD_MDEG      500
/**
 * Knob: the present detent changes this far past the midpoint. The
 * torque is a function of the angle alone (continuous through the
 * midpoint), so this only keeps the bookkeeping from chattering.
 */
#define DEMO_KNOB_HYST_MDEG      3000
/** Knob: damping ratio of the detent spring and of the wall, per mille ... */
#define DEMO_KNOB_ZETA_PERMILLE  700
/**
 * Knob: ... on the 1 ms speed only this far past the dead band, blended from
 * the 10 ms speed at its edge (the noisy 1 ms speed would kick a rotor resting
 * there).
 */
#define DEMO_KNOB_DAMP_FADE_MDEG 3000
/** Knob: no friction feedforward within this of a detent (it would pump an oscillation). */
#define DEMO_KNOB_FF_OFF_MDEG    4000
/**
 * Knob: above this no torque along the motion, only braking (a wrong angle
 * cannot run the rotor away). Above a snap from the midpoint (~380 rpm with
 * the rotor alone), rpm.
 */
#define DEMO_KNOB_RUN_RPM        600
/** Knob: low-pass of the 1 ms speed used for damping, us. */
#define DEMO_KNOB_TAU_US         3000
/** Zero friction: low-pass of the measured speed, us. */
#define DEMO_FREE_MEAS_TAU_US    10000
/** Zero friction: the acceleration is the speed change over this low-pass, us. */
#define DEMO_FREE_ACC_TAU_US     40000
/**
 * Zero friction, holding: a hand is a speed this far off the held speed;
 * the hold pushes back with up to DEMO_FREE_HAND_UNM until then, rpm.
 */
#define DEMO_FREE_HAND_RPM       8
/** Zero friction: ... torque of the hold at DEMO_FREE_HAND_RPM off, uNm. */
#define DEMO_FREE_HAND_UNM       1000
/** Zero friction: the hold learns the residual friction only this close to the held speed, rpm. */
#define DEMO_FREE_LEARN_RPM      3
/** Zero friction: time constant of learning the residual friction, us. */
#define DEMO_FREE_LEARN_US       1000000
/** Zero friction: largest residual friction estimate, uNm. */
#define DEMO_FREE_RES_MAX_UNM    5000
/**
 * Zero friction, free: the hand is gone once J dw/dt stays within
 * DEMO_FREE_STEADY_UNM of itself and below DEMO_FREE_SETTLE_UNM for
 * DEMO_FREE_SETTLE_US, uNm. Above the residual friction (bench: < 1 mNm),
 * below a finger that slows the rotor noticeably.
 */
#define DEMO_FREE_SETTLE_UNM     1500
/** Zero friction: ... uNm (bench noise of J dw/dt: +-0.2 mNm). */
#define DEMO_FREE_STEADY_UNM     1000
/** Zero friction: ... us. */
#define DEMO_FREE_SETTLE_US      200000
/** Zero friction: a speed is held only above this, rpm. */
#define DEMO_FREE_HOLD_MIN_RPM   30
/** Zero friction: below this no torque at all (stopped by hand stays stopped), rpm. */
#define DEMO_FREE_MIN_RPM        10

/** \brief Initialise; the application is DEMO_SPEED until demo_enter(). */
void demo_init(struct demo *d, const struct demo_cfg *cfg);

/**
 * \brief Switch to \p app (taken modulo DEMO_COUNT) from the present rotor
 *        position \p pos (mrad) and pot reading \p pot (0..DEMO_POT_ONE),
 *        without a jump.
 *
 * \return The first command (never DEMO_CMD_NONE).
 */
struct demo_cmd demo_enter(struct demo *d, enum demo_app app, int32_t pot, int32_t pos);

/** \brief Inputs of demo_step(). */
struct demo_in {
	int32_t pot;        /**< Pot reading, 0..DEMO_POT_ONE (filtered). */
	int32_t pos;        /**< Rotor position, mrad. */
	int32_t speed;      /**< Rotor speed, mrad/s (the drive's averaged estimate). */
	int32_t speed_fast; /**< Rotor speed over the last 1 ms, mrad/s (noisy, no lag). */
	int32_t speed_obs;  /**< Rotor speed from the drive's observer, mrad/s ... */
	bool has_obs;       /**< ... if it runs. */
	uint32_t dt;        /**< Time since the previous step, us. */
};

/** \brief One step of the running application, every DEMO_PERIOD_MS. */
struct demo_cmd demo_step(struct demo *d, const struct demo_in *in);

/** \brief Name of \p app for the console. */
const char *demo_name(enum demo_app app);

#endif /* MOTOR_DEMO_DEMOS_H_ */
