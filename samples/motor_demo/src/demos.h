/*
 * SPDX-License-Identifier: MIT
 *
 * The five demo applications of samples/motor_demo as plain C (no Zephyr
 * includes): pot reading and rotor position in, speed or position command
 * (or torque) out. main.c runs demo_step() every DEMO_PERIOD_S and passes the result to
 * the motor device.
 */

#ifndef MOTOR_DEMO_DEMOS_H_
#define MOTOR_DEMO_DEMOS_H_

#include <stdbool.h>

/** \brief The applications, in button order. */
enum demo_app {
	DEMO_SPEED = 0, /**< Pot centre 0 rpm, ends +-DEMO_SPEED_MAX_RPM. */
	DEMO_POSITION,  /**< The rotor follows the pot angle. */
	DEMO_MULTITURN, /**< Lower pot half: base; upper half: DEMO_TURNS further clockwise. */
	DEMO_KNOB,      /**< DEMO_DETENTS detents DEMO_DETENT_DEG apart, end walls (torque). */
	DEMO_FREE,      /**< Zero friction: keeps any speed it is given by hand. */
	DEMO_COUNT,
};

/** \brief Settings, fixed at demo_init(). */
struct demo_cfg {
	/** +1 if positive motor positions/speeds are clockwise, else -1. */
	float cw;
	/** Mechanical rotation of the pot end to end, rad. */
	float pot_range;
	/** Rotor inertia, kg m^2 (zero-friction gains). */
	float inertia;
	/**
	 * Zero-friction feedforward: friction torque (Nm) at the speeds
	 * fric_rpm (ascending, > 0), the same for both directions; linear in
	 * between, the first value below, the last segment extended above.
	 * fric_n = 0: none.
	 */
	const float *fric_rpm;
	const float *fric_nm;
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
	float value; /**< rad/s, rad or Nm. */
	float speed; /**< Position moves: speed limit, rad/s; 0: max-speed-rpm. */
};

/** \brief Scale of the knob damping, 1 = DEMO_KNOB_ZETA (bench: "demo damp"). */
extern float demo_knob_damp;

/** \brief State of the running application. */
struct demo {
	struct demo_cfg cfg;
	enum demo_app app;
	float base;   /**< Reference position of the application, rad. */
	float last;   /**< Last commanded value (speed or position). */
	int detent;   /**< DEMO_KNOB: present detent (with hysteresis). */
	float w_knob; /**< DEMO_KNOB: filtered fast speed, rad/s. */
	bool upper;   /**< DEMO_MULTITURN: at the far position. */
	float w;      /**< DEMO_FREE, DEMO_KNOB: measured speed (10 ms), rad/s. */
	float w_hat;  /**< DEMO_FREE: low-passed w, for the acceleration, rad/s. */
	float t_hat;  /**< DEMO_FREE: residual friction estimate, Nm. */
	float t_un;   /**< DEMO_FREE: J dw/dt, Nm. */
	float w_set;  /**< DEMO_FREE: held speed, rad/s. */
	float calm_s; /**< DEMO_FREE: free, time without a hand so far, s. */
	float t_min;  /**< DEMO_FREE: ... its lowest J dw/dt, Nm. */
	float t_max;  /**< DEMO_FREE: ... its highest J dw/dt, Nm. */
	bool hold;    /**< DEMO_FREE: holding w_set (else free, the hand moves it). */
};

/** \brief Step period of demo_step(), s. */
#define DEMO_PERIOD_S 0.001f

#define DEMO_SPEED_MAX_RPM      1000.0f
/** Pot dead band around the centre (fraction of half the travel) for 0 rpm. */
#define DEMO_SPEED_DEAD         0.04f
#define DEMO_TURNS              10
#define DEMO_DETENTS            4
#define DEMO_DETENT_DEG         80.0f
/**
 * Knob: peak detent torque, Nm. Between the end detents the rotor sees only
 * this profile (plus friction compensation and damping): 0 within
 * DEMO_KNOB_DEAD_DEG of a detent, from there rising to this peak
 * DEMO_KNOB_PEAK of the spacing further out, falling
 * to DEMO_KNOB_MID_NM by DEMO_KNOB_FALL, flat from there and through zero at
 * the midpoint along a smooth ramp of +-DEMO_KNOB_MID_RAMP_DEG: no point
 * between two detents is at rest but the midpoint itself.
 */
#define DEMO_KNOB_NM            0.058f
/**
 * Knob: where the detent torque peaks, fraction of the spacing past the dead
 * band. DEMO_KNOB_NM / DEMO_KNOB_PEAK sets the stiffness at the detent (and
 * with it the damping): at 0.25 Nm per unit (as 0.05 / 0.2) the rotor rests
 * quietly, at 0.33 it buzzes at many rest points (20-150 mA p-p). A stronger
 * click raises both together (LOG.md, knob: firmer detents).
 */
#define DEMO_KNOB_PEAK          0.232f
/** Knob: where the fall from the peak ends, fraction of the spacing past the dead band. */
#define DEMO_KNOB_FALL          0.35f
/**
 * Knob: torque from DEMO_KNOB_FALL to the midpoint, Nm. Above the cogging
 * (8 mNm) plus the standstill friction (2 mNm), so the rotor always snaps.
 */
#define DEMO_KNOB_MID_NM        0.015f
/**
 * Knob: half width of the ramp through zero at the midpoint, deg. A step there
 * (the torque jumping from +DEMO_KNOB_MID_NM to -DEMO_KNOB_MID_NM) felt like a
 * broken bearing ball; over +-6 deg it is a smooth tip over. The rotor can
 * only stop within ~0.5 deg of the midpoint (friction 2 mNm), where angle
 * noise and the cogging tip it either way.
 */
#define DEMO_KNOB_MID_RAMP_DEG  6.0f
/**
 * Knob: beyond an end detent first the detent profile up to its peak, then a
 * wall rising to this torque (above max current: all of it), Nm.
 */
#define DEMO_KNOB_WALL_NM       0.2f
/** Knob: ... over this distance past the peak, deg. */
#define DEMO_KNOB_WALL_DEG      10.0f
/**
 * Knob: no detent torque within this of a detent, and damping there only on
 * the smooth 10 ms speed, deg. Above the noise of the HFI angle at rest
 * (sd <= 0.03 deg). Needed: at 0 the damping runs on the observer speed
 * through the centre and the rotor buzzes there (100-150 mA p-p); at 2 deg it
 * stopped anywhere in that play, 3 deg off after a flick (LOG.md, knob:
 * firmer detents).
 */
#define DEMO_KNOB_DEAD_DEG      0.5f
/**
 * Knob: the present detent changes this far past the midpoint, deg. The
 * torque is a function of the angle alone (continuous through the
 * midpoint), so this only keeps the bookkeeping from chattering.
 */
#define DEMO_KNOB_HYST_DEG      3.0f
/** Knob: damping ratio of the detent spring and of the wall ... */
#define DEMO_KNOB_ZETA          0.7f
/**
 * Knob: ... on the 1 ms speed only this far past the dead band, blended from
 * the 10 ms speed at its edge (the noisy 1 ms speed would kick a rotor resting
 * there), deg.
 */
#define DEMO_KNOB_DAMP_FADE_DEG 3.0f
/** Knob: no friction feedforward within this of a detent (it would pump an oscillation), deg. */
#define DEMO_KNOB_FF_OFF_DEG    4.0f
/**
 * Knob: above this no torque along the motion, only braking (a wrong angle
 * cannot run the rotor away). Above a snap from the midpoint (~380 rpm with
 * the rotor alone), rpm.
 */
#define DEMO_KNOB_RUN_RPM       600.0f
/** Knob: low-pass of the 1 ms speed used for damping, s. */
#define DEMO_KNOB_TAU_S         0.003f
/** Zero friction: low-pass of the measured speed, s. */
#define DEMO_FREE_MEAS_TAU_S    0.01f
/** Zero friction: the acceleration is the speed change over this low-pass, s. */
#define DEMO_FREE_ACC_TAU_S     0.04f
/**
 * Zero friction, holding: a hand is a speed this far off the held speed;
 * the hold pushes back with up to DEMO_FREE_HAND_NM until then, rpm.
 */
#define DEMO_FREE_HAND_RPM      8.0f
/** Zero friction: ... torque of the hold at DEMO_FREE_HAND_RPM off, Nm. */
#define DEMO_FREE_HAND_NM       0.001f
/** Zero friction: the hold learns the residual friction only this close to the held speed, rpm. */
#define DEMO_FREE_LEARN_RPM     3.0f
/** Zero friction: time constant of learning the residual friction, s. */
#define DEMO_FREE_LEARN_S       1.0f
/** Zero friction: largest residual friction estimate, Nm. */
#define DEMO_FREE_RES_MAX_NM    0.005f
/**
 * Zero friction, free: the hand is gone once J dw/dt stays within
 * DEMO_FREE_STEADY_NM of itself and below DEMO_FREE_SETTLE_NM for
 * DEMO_FREE_SETTLE_S, Nm. Above the residual friction (bench: < 1 mNm),
 * below a finger that slows the rotor noticeably.
 */
#define DEMO_FREE_SETTLE_NM     0.0015f
/** Zero friction: ... Nm (bench noise of J dw/dt: +-0.2 mNm). */
#define DEMO_FREE_STEADY_NM     0.001f
/** Zero friction: ... s. */
#define DEMO_FREE_SETTLE_S      0.2f
/** Zero friction: a speed is held only above this, rpm. */
#define DEMO_FREE_HOLD_MIN_RPM  30.0f
/** Zero friction: below this no torque at all (stopped by hand stays stopped). */
#define DEMO_FREE_MIN_RPM       10.0f

/** \brief Initialise; the application is DEMO_SPEED until demo_enter(). */
void demo_init(struct demo *d, const struct demo_cfg *cfg);

/**
 * \brief Switch to \p app (taken modulo DEMO_COUNT) from the present rotor
 *        position \p pos (rad) and pot reading \p pot (0..1), without a jump.
 *
 * \return The first command (never DEMO_CMD_NONE).
 */
struct demo_cmd demo_enter(struct demo *d, enum demo_app app, float pot, float pos);

/** \brief Inputs of demo_step(). */
struct demo_in {
	float pot;        /**< Pot reading, 0..1 (filtered). */
	float pos;        /**< Rotor position, rad. */
	float speed;      /**< Rotor speed, rad/s (the drive's averaged estimate). */
	float speed_fast; /**< Rotor speed over the last 1 ms, rad/s (noisy, no lag). */
	float speed_obs;  /**< Rotor speed from the drive's observer, rad/s; NaN: none. */
	float dt;         /**< Time since the previous step, s. */
};

/** \brief One step of the running application, every DEMO_PERIOD_S. */
struct demo_cmd demo_step(struct demo *d, const struct demo_in *in);

/** \brief Name of \p app for the console. */
const char *demo_name(enum demo_app app);

#endif /* MOTOR_DEMO_DEMOS_H_ */
