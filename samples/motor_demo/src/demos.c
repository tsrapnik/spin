/*
 * SPDX-License-Identifier: MIT
 */

#include <math.h>
#include <stddef.h>
#include "demos.h"

#define TWO_PI 6.28318530718f
#define RPM    (TWO_PI / 60.0f)
#define DEG    (TWO_PI / 360.0f)
#define PI     (0.5f * TWO_PI)

/* Position steps below this are not sent (pot noise), rad. */
#define POS_STEP_MIN   (0.1f * DEG)
/* Speed steps below this are not sent (pot noise), rad/s. */
#define SPEED_STEP_MIN (0.5f * RPM)
/* Multiturn: pot thresholds with hysteresis. */
#define POT_UP         0.55f
#define POT_DOWN       0.45f
static float clampf(float x, float lo, float hi)
{
	return fminf(fmaxf(x, lo), hi);
}

static struct demo_cmd speed_cmd(float w)
{
	return (struct demo_cmd){.kind = DEMO_CMD_SPEED, .value = w};
}

static struct demo_cmd torque_cmd(float t)
{
	return (struct demo_cmd){.kind = DEMO_CMD_TORQUE, .value = t};
}

static struct demo_cmd pos_cmd(float p, float w)
{
	return (struct demo_cmd){.kind = DEMO_CMD_POSITION, .value = p, .speed = w};
}

/* Pot 0..1 -> -1..1 with a dead band at the centre, continuous at its edges. */
static float pot_bipolar(float pot)
{
	float x = clampf(2.0f * pot - 1.0f, -1.0f, 1.0f);
	float a = fabsf(x) - DEMO_SPEED_DEAD;

	return (a <= 0.0f) ? 0.0f : copysignf(a / (1.0f - DEMO_SPEED_DEAD), x);
}

static float speed_target(const struct demo *d, float pot)
{
	return d->cfg.cw * pot_bipolar(pot) * DEMO_SPEED_MAX_RPM * RPM;
}

static float pot_angle(const struct demo *d, float pot)
{
	return d->cfg.cw * (clampf(pot, 0.0f, 1.0f) - 0.5f) * d->cfg.pot_range;
}

static float multiturn_target(const struct demo *d)
{
	return d->base + (d->upper ? d->cfg.cw * DEMO_TURNS * TWO_PI : 0.0f);
}

/* Friction torque at speed |w| from the table, Nm, sign of w. */
static float friction(const struct demo *d, float w)
{
	const float *x = d->cfg.fric_rpm;
	const float *y = d->cfg.fric_nm;
	unsigned int n = d->cfg.fric_n;
	float a = fabsf(w) / RPM;
	unsigned int k = 1;

	if (n == 0U) {
		return 0.0f;
	}
	if (n == 1U || a <= x[0]) {
		return copysignf(y[0], w);
	}
	while (k < n - 1U && a > x[k]) {
		k++;
	}
	return copysignf(y[k - 1] + (y[k] - y[k - 1]) * (a - x[k - 1]) / (x[k] - x[k - 1]), w);
}

/*
 * Zero friction (torque mode): the rotor keeps the speed the hand gave it.
 * Friction compensation alone cannot do that: any error of the friction
 * model drives the speed to where model and friction agree, and a finger
 * looks like friction. So the speed is held, and a hand overrides the hold:
 *
 * - Free (a hand on it, or just let go): the measured friction curve as
 *   feedforward plus the residual estimate, nothing else: the hand moves the
 *   rotor freely. Once J dw/dt stays steady and small for
 *   DEMO_FREE_SETTLE_S, the hand is gone: the present speed is held.
 *   Nothing is learnt from that: a steady finger looks just like friction.
 * - Hold: feedforward + residual + a proportional push back towards the
 *   held speed, DEMO_FREE_HAND_NM at DEMO_FREE_HAND_RPM off. Further off is
 *   a hand: free again. Close to the held speed the residual is learnt (an
 *   integral, DEMO_FREE_LEARN_S); not further off, so a light finger is not
 *   learnt as friction.
 * - Below DEMO_FREE_MIN_RPM the torque is 0: a rotor stopped by hand stays
 *   stopped and starts freely when pushed. Below DEMO_FREE_HOLD_MIN_RPM the
 *   speed is not held.
 */
/* Zero friction, free: time J dw/dt has been steady and small (no hand). */
static void calm_step(struct demo *d, float dt)
{
	float t = d->t_un;

	if (d->calm_s == 0.0f) {
		d->t_min = t;
		d->t_max = t;
	}
	d->t_min = fminf(d->t_min, t);
	d->t_max = fmaxf(d->t_max, t);
	if (!(fabsf(t) <= DEMO_FREE_SETTLE_NM) || d->t_max - d->t_min > DEMO_FREE_STEADY_NM) {
		d->calm_s = 0.0f;
		return;
	}
	d->calm_s += dt;
}

static struct demo_cmd free_step(struct demo *d, float speed, float dt)
{
	float j = d->cfg.inertia;
	float kp = DEMO_FREE_HAND_NM / (DEMO_FREE_HAND_RPM * RPM);

	if (dt > 0.0f && isfinite(speed)) {
		d->w += fminf(dt / DEMO_FREE_MEAS_TAU_S, 1.0f) * (speed - d->w);
	}
	d->t_un = j * (d->w - d->w_hat) / DEMO_FREE_ACC_TAU_S;
	if (dt > 0.0f) {
		d->w_hat += fminf(dt / DEMO_FREE_ACC_TAU_S, 1.0f) * (d->w - d->w_hat);
	}
	if (fabsf(d->w) < DEMO_FREE_MIN_RPM * RPM || !(j > 0.0f)) {
		d->hold = false;
		d->calm_s = 0.0f;
		return torque_cmd(0.0f);
	}

	float e = d->w_set - d->w;

	if (d->hold && !(fabsf(e) <= DEMO_FREE_HAND_RPM * RPM)) {
		d->hold = false;
		d->calm_s = 0.0f;
	}
	if (!d->hold) {
		calm_step(d, dt);
		if (d->calm_s >= DEMO_FREE_SETTLE_S &&
		    fabsf(d->w) >= DEMO_FREE_HOLD_MIN_RPM * RPM) {
			d->hold = true;
			d->w_set = d->w;
			e = 0.0f;
		}
	}
	if (!d->hold) {
		return torque_cmd(friction(d, d->w) + d->t_hat);
	}
	/* Near the top speed the drive cuts the torque: nothing to learn. */
	if (fabsf(e) <= DEMO_FREE_LEARN_RPM * RPM &&
	    fabsf(d->w) < 0.9f * DEMO_SPEED_MAX_RPM * RPM) {
		d->t_hat = clampf(d->t_hat + kp * e * dt / DEMO_FREE_LEARN_S, -DEMO_FREE_RES_MAX_NM,
				  DEMO_FREE_RES_MAX_NM);
	}
	return torque_cmd(friction(d, d->w_set) + d->t_hat + kp * e);
}

/*
 * Detent profile 0..1 (of DEMO_KNOB_NM) over the distance a (fraction of the
 * spacing, 0..0.5) from a detent: a quarter sine up to the peak, a raised
 * cosine down to the middle level, then flat, and a quarter sine to zero at
 * the midpoint (DEMO_KNOB_MID_RAMP_DEG).
 */
static float detent_shape(float a)
{
	const float p = DEMO_KNOB_PEAK;
	const float f = DEMO_KNOB_FALL;
	const float m = DEMO_KNOB_MID_NM / DEMO_KNOB_NM;
	const float z = DEMO_KNOB_MID_RAMP_DEG / DEMO_DETENT_DEG;
	/* a is measured from the edge of the dead band: the midpoint is at 0.5 - dead. */
	const float mid = 0.5f - DEMO_KNOB_DEAD_DEG / DEMO_DETENT_DEG;
	float g = sinf(0.5f * PI * clampf((mid - a) / z, 0.0f, 1.0f));

	if (a < p) {
		return sinf(0.5f * PI * a / p);
	}
	if (a < f) {
		return m + (1.0f - m) * 0.5f * (1.0f + cosf(PI * (a - p) / (f - p)));
	}
	return m * g;
}

/*
 * Knob (torque mode, a haptic detent). The rotor is attracted to the
 * present detent #detent, which changes only DEMO_KNOB_HYST_DEG past the
 * midpoint, so angle noise there cannot flip the torque. Around it a
 * periodic detent torque (0 within DEMO_KNOB_DEAD_DEG of the detent, so
 * the noisy HFI angle drives nothing at rest: cogging and friction hold the
 * rotor there), beyond the end detents a stiff wall up to the full current.
 * The detent spring (slope at a detent) and the wall are damped with
 * DEMO_KNOB_ZETA, in the dead band on the smooth 10 ms speed, from
 * DEMO_KNOB_DAMP_FADE_DEG past it on the 1 ms speed; while
 * turning, the friction curve is fed forward so the detents alone are felt.
 * Above DEMO_KNOB_RUN_RPM no torque pushes along the motion.
 */
float demo_knob_damp = 1.0f;

static struct demo_cmd knob_step(struct demo *d, const struct demo_in *in)
{
	const float s = DEMO_DETENT_DEG * DEG;
	const float h = DEMO_KNOB_HYST_DEG / DEMO_DETENT_DEG;
	const float dead = DEMO_KNOB_DEAD_DEG / DEMO_DETENT_DEG;
	const int last = DEMO_DETENTS - 1;
	float rel = d->cfg.cw * (in->pos - d->base);
	float x;
	float a;
	float t;
	float k;

	if (isfinite(in->speed_obs)) {
		/* The observer: quiet and without lag, no further filter. */
		d->w_knob = in->speed_obs;
	} else if (isfinite(in->speed_fast)) {
		d->w_knob += fminf(in->dt / DEMO_KNOB_TAU_S, 1.0f) * (in->speed_fast - d->w_knob);
	}
	if (isfinite(in->speed)) {
		d->w += fminf(in->dt / DEMO_FREE_MEAS_TAU_S, 1.0f) * (in->speed - d->w);
	}
	if (!isfinite(rel)) {
		return torque_cmd(0.0f);
	}

	float w = d->cfg.cw * d->w_knob;

	/* Next detent only past the midpoint plus the hysteresis. */
	x = rel / s - (float)d->detent;
	while (x > 0.5f + h && d->detent < last) {
		d->detent++;
		x -= 1.0f;
	}
	while (x < -0.5f - h && d->detent > 0) {
		d->detent--;
		x += 1.0f;
	}
	/* Distance from the edge of the dead band, fraction of the spacing. */
	a = fmaxf(fabsf(x) - dead, 0.0f);

	if ((d->detent == 0 && x < 0.0f) || (d->detent == last && x > 0.0f)) {
		/* Beyond an end detent: as a detent up to its peak, then a ramp to the wall. */
		if (a < DEMO_KNOB_PEAK) {
			k = DEMO_KNOB_NM * 0.5f * PI / (DEMO_KNOB_PEAK * s);
			t = DEMO_KNOB_NM * detent_shape(a);
		} else {
			k = (DEMO_KNOB_WALL_NM - DEMO_KNOB_NM) / (DEMO_KNOB_WALL_DEG * DEG);
			t = fminf(DEMO_KNOB_NM + k * (a - DEMO_KNOB_PEAK) * s, DEMO_KNOB_WALL_NM);
		}
		t = -copysignf(t, x);
	} else {
		k = DEMO_KNOB_NM * 0.5f * PI / (DEMO_KNOB_PEAK * s);
		/*
		 * Past the midpoint (up to the hysteresis) the next detent pulls:
		 * the profile mirrored there, continuous through zero.
		 */
		t = (fabsf(x) <= 0.5f)
			    ? -copysignf(DEMO_KNOB_NM * detent_shape(a), x)
			    : copysignf(DEMO_KNOB_NM * detent_shape(1.0f - fabsf(x) - dead), x);
		/* Not close to a detent: there it would feed an oscillation. */
		if (fabsf(d->w) >= DEMO_FREE_MIN_RPM * RPM &&
		    fabsf(x) > DEMO_KNOB_FF_OFF_DEG / DEMO_DETENT_DEG) {
			t += d->cfg.cw * friction(d, d->w);
		}
	}
	/*
	 * Damping ratio zeta for the spring k on the rotor inertia: on the
	 * smooth 10 ms speed in the dead band, blended to the 1 ms speed past it.
	 */
	float r = fminf(a * (DEMO_DETENT_DEG / DEMO_KNOB_DAMP_FADE_DEG), 1.0f);
	float wd = r * w + (1.0f - r) * d->cfg.cw * d->w;

	t -= demo_knob_damp * 2.0f * DEMO_KNOB_ZETA * sqrtf(k * d->cfg.inertia) * wd;
	/* Never drive a runaway: above DEMO_KNOB_RUN_RPM only braking torque. */
	if (fabsf(w) > DEMO_KNOB_RUN_RPM * RPM && t * w > 0.0f) {
		t = 0.0f;
	}
	return torque_cmd(d->cfg.cw * t);
}

void demo_init(struct demo *d, const struct demo_cfg *cfg)
{
	*d = (struct demo){.cfg = *cfg, .app = DEMO_SPEED};
	if (!(d->cfg.cw < 0.0f)) {
		d->cfg.cw = 1.0f;
	} else {
		d->cfg.cw = -1.0f;
	}
	if (!(d->cfg.pot_range > 0.0f && d->cfg.pot_range <= TWO_PI)) {
		d->cfg.pot_range = 270.0f * DEG;
	}
	if (!(d->cfg.inertia >= 0.0f && d->cfg.inertia < 1.0f)) {
		d->cfg.inertia = 0.0f;
	}
	if (d->cfg.fric_rpm == NULL || d->cfg.fric_nm == NULL) {
		d->cfg.fric_n = 0U;
	}
}

struct demo_cmd demo_enter(struct demo *d, enum demo_app app, float pot, float pos)
{
	struct demo_cmd c;

	d->app = (enum demo_app)((unsigned int)app % DEMO_COUNT);
	switch (d->app) {
	case DEMO_POSITION:
		/* The present rotor position belongs to the present pot angle. */
		d->base = pos - pot_angle(d, pot);
		c = pos_cmd(pos, 0.0f);
		break;
	case DEMO_MULTITURN:
		/* Entered in the upper half: here is the far position. */
		d->upper = pot > 0.5f;
		d->base = pos - (d->upper ? d->cfg.cw * DEMO_TURNS * TWO_PI : 0.0f);
		c = pos_cmd(pos, 0.0f);
		break;
	case DEMO_KNOB:
		/* Detent 0 here; the others follow clockwise. */
		d->base = pos;
		d->detent = 0;
		d->w_knob = 0.0f;
		d->w = 0.0f;
		c = torque_cmd(0.0f);
		break;
	case DEMO_FREE:
		d->w = 0.0f;
		d->w_hat = 0.0f;
		d->t_hat = 0.0f;
		d->t_un = 0.0f;
		d->w_set = 0.0f;
		d->calm_s = 0.0f;
		d->hold = false;
		c = torque_cmd(0.0f);
		break;
	case DEMO_SPEED:
	default:
		c = speed_cmd(speed_target(d, pot));
		break;
	}
	d->last = c.value;
	return c;
}

struct demo_cmd demo_step(struct demo *d, const struct demo_in *in)
{
	float pot = in->pot;

	struct demo_cmd c = {.kind = DEMO_CMD_NONE};

	switch (d->app) {
	case DEMO_SPEED: {
		float w = speed_target(d, pot);

		/* Exact 0 always gets through: it holds position. */
		if (fabsf(w - d->last) >= SPEED_STEP_MIN || (w == 0.0f && d->last != 0.0f)) {
			c = speed_cmd(w);
		}
		break;
	}
	case DEMO_POSITION: {
		float p = d->base + pot_angle(d, pot);

		if (fabsf(p - d->last) >= POS_STEP_MIN) {
			c = pos_cmd(p, 0.0f);
		}
		break;
	}
	case DEMO_MULTITURN: {
		bool up = d->upper ? (pot > POT_DOWN) : (pot > POT_UP);

		if (up != d->upper) {
			d->upper = up;
			c = pos_cmd(multiturn_target(d), 0.0f);
		}
		break;
	}
	case DEMO_KNOB:
		c = knob_step(d, in);
		break;
	case DEMO_FREE:
		c = free_step(d, in->speed, in->dt);
		break;
	default:
		break;
	}
	if (c.kind != DEMO_CMD_NONE) {
		d->last = c.value;
	}
	return c;
}

const char *demo_name(enum demo_app app)
{
	static const char *const names[DEMO_COUNT] = {
		[DEMO_SPEED] = "speed",         [DEMO_POSITION] = "position",
		[DEMO_MULTITURN] = "multiturn", [DEMO_KNOB] = "knob",
		[DEMO_FREE] = "zero friction",
	};

	return ((unsigned int)app < DEMO_COUNT) ? names[app] : "?";
}
