/*
 * SPDX-License-Identifier: MIT
 *
 * Triple-twist gesture, see twist.h. Outside a gesture p0 is where the
 * rotor rests: it moves to the rotor whenever the rotor has been more than
 * TWIST_STILL_RAD away for TWIST_RISE_S, and the time at rest is counted
 * from there. A gesture starts when the rotor, after resting for
 * TWIST_STILL_S, gets more than TWIST_OUT_RAD from p0 within TWIST_RISE_S
 * (the first swing); p0 and the direction then stay. A swing ends when the
 * rotor is back within max(TWIST_BACK_FRAC * peak, TWIST_BACK_RAD) of p0;
 * the next swing starts when it rises TWIST_OUT_RAD above the lowest point
 * since then, on the same side. The third swing triggers. It ends the gesture, and the present
 * position becomes the start, when: a swing is shorter than
 * TWIST_SWING_MIN_S or longer than TWIST_SWING_MAX_S (a hold, a turn to
 * another knob detent, a pot move, spinning), the rotor swings out on the
 * other side (overshoot of a snap-back), the next swing does not start
 * within TWIST_GAP_S of the last, or the gesture takes longer than
 * TWIST_WINDOW_S.
 */

#include <math.h>
#include <string.h>

#include "twist.h"

void twist_reset(struct twist *w)
{
	memset(w, 0, sizeof(*w));
}

/* End the gesture where the rotor is now; it is not at rest. */
static void restart(struct twist *w, float pos)
{
	w->active = false;
	w->out = false;
	w->n = 0U;
	w->p0 = pos;
	w->t_still = 0.0f;
	w->t_rise = 0.0f;
}

bool twist_step(struct twist *w, float pos, float dt)
{
	if (!isfinite(pos) || !(dt >= 0.0f && dt < 1.0f)) {
		twist_reset(w);
		return false;
	}
	if (!w->init) {
		w->p0 = pos;
		w->init = true;
	}

	float d = pos - w->p0;

	if (!w->active) {
		if (fabsf(d) > TWIST_OUT_RAD && w->t_still >= TWIST_STILL_S &&
		    w->t_rise <= TWIST_RISE_S) {
			w->active = true;
			w->out = true;
			w->dir = (d > 0.0f) ? 1.0f : -1.0f;
			w->n = 1U;
			w->peak = fabsf(d);
			w->t = 0.0f;
			w->t_swing = 0.0f;
			return false;
		}
		if (fabsf(d) < TWIST_STILL_RAD) {
			w->t_still += dt;
			w->t_rise = 0.0f;
		} else {
			w->t_rise += dt;
			if (w->t_rise > TWIST_RISE_S) {
				/* Moved on: rests here from now on, if it stays. */
				w->p0 = pos;
				w->t_still = 0.0f;
				w->t_rise = 0.0f;
			}
		}
		return false;
	}

	float e = d * w->dir; /* Along the gesture's direction. */

	w->t += dt;
	w->t_swing += dt;
	if (w->out) {
		w->peak = fmaxf(w->peak, e);
		if (e < fmaxf(TWIST_BACK_FRAC * w->peak, TWIST_BACK_RAD)) {
			if (w->t_swing < TWIST_SWING_MIN_S) {
				restart(w, pos);
				return false;
			}
			w->out = false;
			w->valley = e;
		} else if (w->t_swing > TWIST_SWING_MAX_S) {
			restart(w, pos);
			return false;
		}
	} else if (w->t_swing > TWIST_GAP_S) {
		restart(w, pos);
		return false;
	} else if (e > w->valley + TWIST_OUT_RAD) {
		w->out = true;
		w->peak = e;
		w->t_swing = 0.0f;
		if (++w->n >= TWIST_COUNT) {
			restart(w, pos);
			return true;
		}
	} else if (!(-e > TWIST_OUT_RAD)) {
		w->valley = fminf(w->valley, e);
	} else {
		/* Out on the other side: the overshoot of a snap-back. */
		restart(w, pos);
		return false;
	}
	if (w->t > TWIST_WINDOW_S) {
		restart(w, pos);
	}
	return false;
}
