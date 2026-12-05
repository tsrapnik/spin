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

/** \brief Zero friction: residual bins, DEMO_FREE_BIN_RPM apart over +-DEMO_SPEED_MAX_RPM. */
#define DEMO_FREE_BINS 21

/** \brief State of the running application. */
struct demo {
	struct demo_cfg cfg;
	enum demo_app app;
	float base;   /**< Reference position of the application, rad. */
	float last;   /**< Last commanded value (speed or position). */
	int detent;   /**< DEMO_KNOB: present detent. */
	float w_knob; /**< DEMO_KNOB: filtered fast speed, rad/s. */
	bool upper;   /**< DEMO_MULTITURN: at the far position. */
	float w;      /**< DEMO_FREE: measured speed, rad/s. */
	float w_hat;  /**< DEMO_FREE: low-passed w, for the acceleration, rad/s. */
	float t_hat;  /**< DEMO_FREE: residual friction at the present speed, Nm. */
	float t_un;   /**< DEMO_FREE: unexplained torque (hand or residual), Nm. */
	float hand_s; /**< DEMO_FREE: time left without learning after a hand, s. */
	/** DEMO_FREE: residual friction per DEMO_FREE_BIN_RPM of speed, Nm. */
	float res[DEMO_FREE_BINS];
};

/** \brief Step period of demo_step(), s. */
#define DEMO_PERIOD_S 0.001f

#define DEMO_SPEED_MAX_RPM   1000.0f
/** Pot dead band around the centre (fraction of half the travel) for 0 rpm. */
#define DEMO_SPEED_DEAD      0.04f
#define DEMO_TURNS           10
#define DEMO_DETENTS         4
#define DEMO_DETENT_DEG      80.0f
/**
 * Knob: peak detent torque, Nm. Between the end detents the rotor sees only
 * this profile (plus friction compensation and damping): 0 on a detent,
 * rising stiffly to this peak DEMO_KNOB_PEAK of the spacing away, falling
 * to DEMO_KNOB_MID_NM by DEMO_KNOB_FALL and flat from there to the midpoint,
 * where it changes sign: no point between two detents is at rest.
 */
#define DEMO_KNOB_NM         0.05f
/** Knob: where the detent torque peaks, fraction of the spacing (0.25: a sine). */
#define DEMO_KNOB_PEAK       0.1f
/** Knob: where the fall from the peak ends, fraction of the spacing (PEAK..0.5). */
#define DEMO_KNOB_FALL       0.25f
/**
 * Knob: torque from DEMO_KNOB_FALL to the midpoint, Nm. Above the cogging
 * (8 mNm) plus the standstill friction (2 mNm), so the rotor always snaps.
 */
#define DEMO_KNOB_MID_NM     0.015f
/** Knob: beyond the end detents a wall reaching this torque (above max current: all of it). */
#define DEMO_KNOB_WALL_NM    0.2f
/** Knob: ... at this distance past the end detent. */
#define DEMO_KNOB_WALL_DEG   10.0f
/** Knob: damping ratio of the detent spring and of the wall. */
#define DEMO_KNOB_ZETA       0.7f
/** Knob: low-pass of the 1 ms speed used for damping, s. */
#define DEMO_KNOB_TAU_S      0.003f
/** Zero friction: low-pass of the measured speed, s. */
#define DEMO_FREE_MEAS_TAU_S 0.01f
/** Zero friction: the acceleration is the speed change over this low-pass, s. */
#define DEMO_FREE_ACC_TAU_S  0.04f
/**
 * Zero friction: an unexplained torque above this is the hand, not
 * friction: nothing is learnt from it, Nm.
 */
#define DEMO_FREE_HAND_NM    0.001f
/** Zero friction: ... nor for this long after it, s. */
#define DEMO_FREE_HOLD_S     0.5f
/** Zero friction: time constant of learning the residual friction, s. */
#define DEMO_FREE_LEARN_S    3.0f
/** Zero friction: the residual is learnt per this much speed, rpm. */
#define DEMO_FREE_BIN_RPM    100.0f
/** Zero friction: largest residual friction estimate, Nm. */
#define DEMO_FREE_RES_MAX_NM 0.005f
/** Zero friction: below this no torque at all (stopped by hand stays stopped). */
#define DEMO_FREE_MIN_RPM    10.0f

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
	float dt;         /**< Time since the previous step, s. */
};

/** \brief One step of the running application, every DEMO_PERIOD_S. */
struct demo_cmd demo_step(struct demo *d, const struct demo_in *in);

/** \brief Name of \p app for the console. */
const char *demo_name(enum demo_app app);

#endif /* MOTOR_DEMO_DEMOS_H_ */
