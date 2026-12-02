/*
 * SPDX-License-Identifier: MIT
 *
 * Triple-twist gesture on the rotor position: from rest, three quick swings
 * by hand in the same direction, each away from where the rotor rested and
 * (part of the way) back, as recorded on the bench (docs/LOG.md): swings
 * of 30-100 deg, 0.1-0.5 s each, coming back to 15-25 deg between them, the
 * whole gesture within about 1 s. What brings the rotor back (the position
 * hold, a knob detent, the hand) does not matter, so it works in every
 * demo. A rotor snapping back after a push overshoots to the other side,
 * and does not start from rest: neither counts. Plain C, no Zephyr includes.
 */

#ifndef MOTOR_DEMO_TWIST_H_
#define MOTOR_DEMO_TWIST_H_

#include <stdbool.h>

/**
 * A swing leaves the start by more than this, rad mechanical (25 deg); the
 * next one must also rise this far above the lowest point since the last.
 */
#define TWIST_OUT_RAD     0.4363f
/** ... and ends back within this fraction of its peak ... */
#define TWIST_BACK_FRAC   0.4f
/** ... or within this of the start, rad (12 deg), whichever is larger. */
#define TWIST_BACK_RAD    0.2094f
/** Shortest and longest swing, s. */
#define TWIST_SWING_MIN_S 0.08f
#define TWIST_SWING_MAX_S 0.6f
/**
 * The swings of one gesture start within this time, and each at most
 * TWIST_GAP_S after the previous one, s (bench: 0.26-0.34 s apart; quick
 * snap-backs in a row were 0.56-0.73 s apart).
 */
#define TWIST_WINDOW_S    1.0f
#define TWIST_GAP_S       0.5f
/** Swings in the gesture. */
#define TWIST_COUNT       3U
/** Before the first swing the rotor stays within this of where it stopped, rad (5 deg) ... */
#define TWIST_STILL_RAD   0.0873f
/** ... for at least this long, s; leaving rest may take TWIST_RISE_S to reach TWIST_OUT_RAD. */
#define TWIST_STILL_S     0.5f
#define TWIST_RISE_S      0.2f

/** \brief Detector state; zero-initialised or twist_reset(). */
struct twist {
	float p0;      /**< Where the rotor rests (outside a gesture), start of the gesture, rad. */
	float dir;     /**< Direction of the gesture's swings, +-1. */
	float peak;    /**< Largest excursion of the running swing, rad. */
	float valley;  /**< Smallest excursion since the last swing ended, rad. */
	float t;       /**< Time since the gesture started, s. */
	float t_swing; /**< Time since the running swing started, s. */
	float t_still; /**< Time at rest at p0, s. */
	float t_rise;  /**< Time since the rotor left p0, s. */
	unsigned int n; /**< Swings so far. */
	bool init;      /**< p0 is set. */
	bool active;    /**< In a gesture. */
	bool out;       /**< In a swing (away from p0). */
};

/** \brief Forget everything (position origin changed, drive stopped). */
void twist_reset(struct twist *w);

/**
 * \brief One step with the rotor position \p pos (rad mechanical) \p dt s
 *        after the previous one.
 *
 * \return true once, when the third swing of a gesture starts.
 */
bool twist_step(struct twist *w, float pos, float dt);

#endif /* MOTOR_DEMO_TWIST_H_ */
