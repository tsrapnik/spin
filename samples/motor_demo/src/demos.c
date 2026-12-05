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
/* Knob: a detent changes this far past the midpoint, rad. */
#define KNOB_HYST      (2.0f * DEG)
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
 * Zero friction (torque mode, "transparency" control as in haptics and
 * exoskeletons): the motor supplies the friction torque, so the rotor keeps
 * its speed and the hand alone changes it.
 *
 * - Feedforward: the friction curve measured on the drive (steady-state
 *   i_q in speed mode over speed), so it includes everything the motor
 *   loses while turning, not only the bearings.
 * - Plus the residual friction the curve misses, learnt per speed
 *   (DEMO_FREE_BINS bins, linear in between) from the unexplained torque
 *   T_u = J dw/dt: while coasting, d res/dt = -T_u / DEMO_FREE_LEARN_S.
 * - Friction is a function of the speed, a hand is not. Learnt from the
 *   speed change alone, the residual would be a speed controller: a light
 *   brake would be learnt as friction and the rotor would speed up again
 *   once let go. So nothing is learnt while |T_u| is above
 *   DEMO_FREE_HAND_NM (a hand) or for DEMO_FREE_HOLD_S after it, and what is
 *   learnt stays at its speed: a hand that slowed the rotor leaves it at
 *   the lower speed.
 * - Below DEMO_FREE_MIN_RPM the torque is 0: a rotor stopped by hand stays
 *   stopped and starts freely when pushed.
 */
static struct demo_cmd free_step(struct demo *d, float speed, float dt)
{
	float j = d->cfg.inertia;
	float u = 0.5f * (float)(DEMO_FREE_BINS - 1);

	if (dt > 0.0f && isfinite(speed)) {
		d->w += fminf(dt / DEMO_FREE_MEAS_TAU_S, 1.0f) * (speed - d->w);
	}
	d->t_un = j * (d->w - d->w_hat) / DEMO_FREE_ACC_TAU_S;
	if (dt > 0.0f) {
		d->w_hat += fminf(dt / DEMO_FREE_ACC_TAU_S, 1.0f) * (d->w - d->w_hat);
	}
	if (fabsf(d->w) < DEMO_FREE_MIN_RPM * RPM || !(j > 0.0f)) {
		d->t_hat = 0.0f;
		return torque_cmd(0.0f);
	}

	/* Bins k and k + 1 around the speed, weight f of k + 1. */
	float x = clampf(u + d->w / (DEMO_FREE_BIN_RPM * RPM), 0.0f, 2.0f * u);
	unsigned int k = (unsigned int)fminf(x, 2.0f * u - 1.0f);
	float f = x - (float)k;

	if (!(fabsf(d->t_un) <= DEMO_FREE_HAND_NM)) {
		d->hand_s = DEMO_FREE_HOLD_S;
	} else if (d->hand_s > 0.0f) {
		d->hand_s -= dt;
	} else if (fabsf(d->w) < 0.9f * DEMO_SPEED_MAX_RPM * RPM) {
		/* Near the top speed the drive cuts the torque: nothing to learn. */
		float step = d->t_un * fminf(dt / DEMO_FREE_LEARN_S, 1.0f);

		d->res[k] = clampf(d->res[k] - (1.0f - f) * step, -DEMO_FREE_RES_MAX_NM,
				   DEMO_FREE_RES_MAX_NM);
		d->res[k + 1U] = clampf(d->res[k + 1U] - f * step, -DEMO_FREE_RES_MAX_NM,
					DEMO_FREE_RES_MAX_NM);
	}
	d->t_hat = (1.0f - f) * d->res[k] + f * d->res[k + 1U];
	return torque_cmd(friction(d, d->w) + d->t_hat);
}

/*
 * Detent profile 0..1 (of DEMO_KNOB_NM) over the distance a (fraction of the
 * spacing, 0..0.5) from a detent: a quarter sine up to the peak, a raised
 * cosine down to the middle level, then flat.
 */
static float detent_shape(float a)
{
	const float p = DEMO_KNOB_PEAK;
	const float f = DEMO_KNOB_FALL;
	const float m = DEMO_KNOB_MID_NM / DEMO_KNOB_NM;

	if (a < p) {
		return sinf(0.5f * PI * a / p);
	}
	if (a < f) {
		return m + (1.0f - m) * 0.5f * (1.0f + cosf(PI * (a - p) / (f - p)));
	}
	return m;
}

/*
 * Knob (torque mode, a haptic detent): between the end detents a periodic
 * detent torque, beyond them a stiff wall up to the full current. The
 * detent spring (slope at a detent) and the wall are damped with
 * DEMO_KNOB_ZETA on the 1 ms speed; while turning, the friction curve is fed
 * forward so the detents alone are felt.
 */
static struct demo_cmd knob_step(struct demo *d, const struct demo_in *in)
{
	float j = d->cfg.inertia;
	float s = DEMO_DETENT_DEG * DEG;
	float end = (float)(DEMO_DETENTS - 1) * s;
	float rel = d->cfg.cw * (in->pos - d->base);
	float t;
	float k;

	if (isfinite(in->speed_fast)) {
		d->w_knob += fminf(in->dt / DEMO_KNOB_TAU_S, 1.0f) * (in->speed_fast - d->w_knob);
	}

	float w = d->cfg.cw * d->w_knob;

	if (rel < 0.0f || rel > end) {
		float over = (rel < 0.0f) ? rel : rel - end;

		k = DEMO_KNOB_WALL_NM / (DEMO_KNOB_WALL_DEG * DEG);
		t = -clampf(k * over, -DEMO_KNOB_WALL_NM, DEMO_KNOB_WALL_NM);
		d->detent = (rel < 0.0f) ? 0 : DEMO_DETENTS - 1;
	} else {
		float n = roundf(rel / s);
		float x = rel / s - n;

		k = DEMO_KNOB_NM * 0.5f * PI / (DEMO_KNOB_PEAK * s);
		t = -copysignf(DEMO_KNOB_NM * detent_shape(fabsf(x)), x);
		d->detent = (int)n;
		if (fabsf(d->w) >= DEMO_FREE_MIN_RPM * RPM) {
			t += d->cfg.cw * friction(d, d->w);
		}
	}
	/* Damping ratio zeta for the spring k on the rotor inertia. */
	t -= 2.0f * DEMO_KNOB_ZETA * sqrtf(k * j) * w;
	if (isfinite(in->speed)) {
		d->w += fminf(in->dt / DEMO_FREE_MEAS_TAU_S, 1.0f) * (in->speed - d->w);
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
		d->hand_s = 0.0f;
		for (unsigned int k = 0; k < DEMO_FREE_BINS; k++) {
			d->res[k] = 0.0f;
		}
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
