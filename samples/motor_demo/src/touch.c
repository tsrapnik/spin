/*
 * SPDX-License-Identifier: MIT
 *
 * Double tap on the motor housing, see touch.h.
 *
 * Front end: per PWM period the tap capacitor moves the charge
 * C_m (dV_h - 2 V_f - v_out) into R_L || C_L, so
 * v_out = k (dV_h - 2 V_f) / (1 + k) with k = R_L f_pwm C_m, and
 * dV_h = v_out (1 + k) / k + 2 V_f. The ratio r = dV_h / V_bus does not
 * depend on the bus voltage.
 *
 * Detector: r is averaged over the last TOUCH_WIN_S (one mains period: hum
 * on an unearthed board cancels), that is over TOUCH_WIN_S / mean step
 * samples. The released level is not constant: it moves by a few percent
 * with the rotor angle, the motor current and the application (bench,
 * docs/LOG.md v4). So a touch is a dip against a local reference: the
 * reference follows the mean within TOUCH_REF_S and stays while touched. A
 * touch starts TOUCH_ON_FRAC below it and ends TOUCH_OFF_FRAC below it, or
 * when TOUCH_REC_FRAC of the dip is recovered. A touch longer than
 * TOUCH_LONG_S is not a tap: its level becomes the reference (a grab, a
 * level change). A touch of TOUCH_TAP_MIN_S..TOUCH_TAP_MAX_S is a tap. The
 * first tap must start after TOUCH_QUIET_S without a touch
 * (TOUCH_QUIET_EVENT_S after a double tap); a second tap starting within
 * TOUCH_GAP_MAX_S of its end reports when it is released.
 * So three or more taps in a row are one event, and a hand that turns the
 * rotor, gripping again and again, is none. Above TOUCH_I_MAX_A a hand
 * forces the rotor and the pump output rises: nothing is evaluated.
 */

#include <math.h>
#include <string.h>

#include "touch.h"

void touch_init(struct touch *t, float f_pwm, float rl, float cm, float vd)
{
	float k = rl * f_pwm * cm;

	memset(t, 0, sizeof(*t));
	/* k = 0 disables the detector: touch_ratio() returns NaN. */
	t->k = (isfinite(k) && k > 0.0f) ? k : 0.0f;
	t->vd = (isfinite(vd) && vd >= 0.0f) ? vd : 0.0f;
	t->t_gap = TOUCH_QUIET_S;
}

void touch_reset(struct touch *t)
{
	float k = t->k;
	float vd = t->vd;

	memset(t, 0, sizeof(*t));
	t->k = k;
	t->vd = vd;
	t->t_gap = TOUCH_QUIET_S;
}

float touch_ratio(const struct touch *t, float vout, float vbus)
{
	if (!(t->k > 0.0f) || !(vbus >= TOUCH_VBUS_MIN_V) || !isfinite(vbus)) {
		return NAN;
	}
	return (vout * (1.0f + t->k) / t->k + t->vd) / vbus;
}

float touch_vout(const struct touch *t, float r, float vbus)
{
	return fmaxf((r * vbus - t->vd) * t->k / (1.0f + t->k), 0.0f);
}

void touch_pause(struct touch *t)
{
	t->fill = 0U;
	t->idx = 0U;
	t->t_gate = 0.0f;
	t->have_base = false;
	t->touched = false;
	t->first = false;
	t->t_gap = TOUCH_QUIET_S;
}

bool touch_step(struct touch *t, float vout, float vbus, float i_abs, bool gate, float dt)
{
	float x = touch_ratio(t, vout, vbus);

	if (!isfinite(x) || !isfinite(i_abs) || !(dt > 0.0f && dt < 1.0f)) {
		return false;
	}
	if (!gate) {
		touch_pause(t);
		return false;
	}
	if (!(fabsf(i_abs) < TOUCH_I_MAX_A)) {
		/* A hand on the rotor: start again, and from a quiet time. */
		touch_pause(t);
		t->t_gap = 0.0f;
		return false;
	}
	if (t->t_gate < TOUCH_SETTLE_S) {
		t->t_gate += dt;
		return false;
	}

	/* Moving mean over the samples that cover TOUCH_WIN_S at the mean step. */
	t->dt = (t->dt > 0.0f) ? t->dt + 0.02f * (dt - t->dt) : dt;

	float nf = roundf(TOUCH_WIN_S / t->dt);
	unsigned int n = (nf >= (float)TOUCH_WIN_MAX) ? TOUCH_WIN_MAX
			 : (nf >= 1.0f)               ? (unsigned int)nf
						      : 1U;

	t->win[t->idx] = x;
	t->idx = (t->idx + 1U) % TOUCH_WIN_MAX;
	if (t->fill < TOUCH_WIN_MAX) {
		t->fill++;
	}
	if (t->fill < n) {
		return false;
	}

	float sum = 0.0f;

	for (unsigned int i = 0U, k = t->idx; i < n; i++) {
		k = (k + TOUCH_WIN_MAX - 1U) % TOUCH_WIN_MAX;
		sum += t->win[k];
	}
	t->r = sum / (float)n;

	if (!t->have_base) {
		t->base = t->r;
		t->have_base = true;
		return false;
	}

	if (!t->touched) {
		if (t->r < t->base * (1.0f - TOUCH_ON_FRAC)) {
			t->touched = true;
			t->t_touch = 0.0f;
			t->min = t->r;
			t->quiet = t->t_gap >= TOUCH_QUIET_S;
			return false;
		}
		t->base += fminf(dt / TOUCH_REF_S, 1.0f) * (t->r - t->base);
		t->t_gap = fminf(t->t_gap + dt, TOUCH_QUIET_S);
		if (t->t_gap > TOUCH_GAP_MAX_S) {
			t->first = false;
		}
		return false;
	}

	t->t_touch += dt;
	t->min = fminf(t->min, t->r);
	if (t->t_touch > TOUCH_LONG_S) {
		/* Not a tap: a grab, or the level moved. Go on from here. */
		t->base = t->r;
		t->touched = false;
		t->first = false;
		t->t_gap = 0.0f;
		return false;
	}
	if (!(t->r > t->base * (1.0f - TOUCH_OFF_FRAC)) &&
	    !(t->r - t->min > TOUCH_REC_FRAC * (t->base - t->min))) {
		return false;
	}

	/* Released. */
	bool tap = t->t_touch >= TOUCH_TAP_MIN_S && t->t_touch <= TOUCH_TAP_MAX_S;
	bool event = tap && t->first;

	t->touched = false;
	/* A second tap never starts a new pair: it began too soon after the first. */
	t->first = tap && t->quiet && !event;
	/* The next double tap may follow sooner than a first one after other touches. */
	t->t_gap = event ? TOUCH_QUIET_S - TOUCH_QUIET_EVENT_S : 0.0f;
	/* Released by the recovery with the level lower than before: not a new dip. */
	t->base = fminf(t->base, t->r / (1.0f - TOUCH_OFF_FRAC));
	return event;
}
