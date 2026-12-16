/*
 * SPDX-License-Identifier: MIT
 *
 * Integers only (see demos.h): positions mrad, speeds urad/s inside (mrad/s
 * in and out), torques uNm (nNm for the residual friction), times us, knob
 * angles mdeg, ratios ppm. 64-bit intermediates where products grow.
 */

#include <stddef.h>
#include "demos.h"

/* 2 pi, 1e-6. */
#define TWO_PI_U6       6283185LL
/* urad/s per rpm (2 pi 1e6 / 60). */
#define URAD_S_PER_RPM  104720LL
/* Millidegrees per rad, 1e-3 (180e3 / pi = 57295.78). */
#define MDEG_PER_RAD_M3 57295780LL
#define PPM             1000000

/* Position steps below this are not sent (pot noise): 0.1 deg, mrad. */
#define POS_STEP_MIN   2
/* Speed steps below this are not sent (pot noise): 0.5 rpm, mrad/s. */
#define SPEED_STEP_MIN 52
/* Multiturn: pot thresholds with hysteresis, ppm. */
#define POT_UP         550000
#define POT_DOWN       450000

/* Knob profile, mdeg from the edge of the dead band (see detent_shape()). */
#define KNOB_P   ((int32_t)((int64_t)DEMO_KNOB_PEAK_PPM * DEMO_DETENT_MDEG / PPM))
#define KNOB_F   ((int32_t)((int64_t)DEMO_KNOB_FALL_PPM * DEMO_DETENT_MDEG / PPM))
#define KNOB_MID (DEMO_DETENT_MDEG / 2 - DEMO_KNOB_DEAD_MDEG)
/* DEMO_KNOB_MID_UNM / DEMO_KNOB_UNM, ppm. */
#define KNOB_M   ((int32_t)((int64_t)DEMO_KNOB_MID_UNM * PPM / DEMO_KNOB_UNM))

static int64_t abs64(int64_t x)
{
	return (x < 0) ? -x : x;
}

static int64_t clamp64(int64_t x, int64_t lo, int64_t hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static int32_t sat32(int64_t x)
{
	return (int32_t)clamp64(x, INT32_MIN, INT32_MAX);
}

/* a / b rounded to nearest (b > 0). */
static int64_t div_round(int64_t a, int64_t b)
{
	return (a >= 0) ? (a + b / 2) / b : -((-a + b / 2) / b);
}

static int64_t sign_of(int64_t mag, int64_t s)
{
	return (s < 0) ? -mag : mag;
}

/* x += dt / tau (at most 1) of (target - x): a first-order low-pass. */
static int32_t lowpass(int32_t x, int64_t target, uint32_t dt, uint32_t tau)
{
	uint32_t k = (dt < tau) ? dt : tau;

	return sat32(x + div_round((target - x) * k, tau));
}

/* Integer square root of \p v (floor). */
static uint64_t isqrt64(uint64_t v)
{
	uint64_t r = 0;
	uint64_t b = (uint64_t)1 << 62;

	while (b > v) {
		b >>= 2;
	}
	while (b != 0U) {
		if (v >= r + b) {
			v -= r + b;
			r = (r >> 1) + b;
		} else {
			r >>= 1;
		}
		b >>= 2;
	}
	return r;
}

/*
 * sin(pi/2 u) for u = 0..PPM, ppm: odd fifth-order fit with the end at 1
 * exactly, error below 1.1e-4.
 */
static int32_t sin_quarter(int64_t u)
{
	int64_t x = clamp64(u, 0, PPM) * (1LL << 30) / PPM; /* Q30 */
	int64_t x2 = (x * x) >> 30;
	int64_t r = 77062736;

	r = -689457190 + ((r * x2) >> 30);
	r = 1686136279 + ((r * x2) >> 30);
	r = (r * x) >> 30;
	return (int32_t)div_round(r * PPM, 1LL << 30);
}

static struct demo_cmd speed_cmd(int64_t w)
{
	return (struct demo_cmd){.kind = DEMO_CMD_SPEED, .value = sat32(w)};
}

static struct demo_cmd torque_cmd(int64_t t)
{
	return (struct demo_cmd){.kind = DEMO_CMD_TORQUE, .value = sat32(t)};
}

static struct demo_cmd pos_cmd(int64_t p, int32_t w)
{
	return (struct demo_cmd){.kind = DEMO_CMD_POSITION, .value = sat32(p), .speed = w};
}

/* Pot 0..PPM -> -PPM..PPM with a dead band at the centre, continuous at its edges. */
static int64_t pot_bipolar(int32_t pot)
{
	int64_t x = clamp64(2LL * pot - PPM, -PPM, PPM);
	int64_t a = abs64(x) - DEMO_SPEED_DEAD_PPM;

	return (a <= 0) ? 0 : sign_of(div_round(a * PPM, PPM - DEMO_SPEED_DEAD_PPM), x);
}

/* mrad/s. */
static int64_t speed_target(const struct demo *d, int32_t pot)
{
	return d->cfg.cw *
	       div_round(pot_bipolar(pot) * DEMO_SPEED_MAX_RPM * URAD_S_PER_RPM, 1000LL * PPM);
}

/* mrad. */
static int64_t pot_angle(const struct demo *d, int32_t pot)
{
	return d->cfg.cw * div_round((clamp64(pot, 0, PPM) - PPM / 2) * d->cfg.pot_range, PPM);
}

/* DEMO_TURNS turns, mrad. */
static int64_t turns_mrad(void)
{
	return div_round((int64_t)DEMO_TURNS * TWO_PI_U6, 1000);
}

static int64_t multiturn_target(const struct demo *d)
{
	return (int64_t)d->base + (d->upper ? d->cfg.cw * turns_mrad() : 0);
}

/* Friction torque at speed |w| (urad/s) from the table, uNm, sign of w. */
static int64_t friction(const struct demo *d, int64_t w)
{
	const int32_t *x = d->cfg.fric_rpm;
	const int32_t *y = d->cfg.fric_unm;
	unsigned int n = d->cfg.fric_n;
	int64_t a = abs64(w);
	unsigned int k = 1;

	if (n == 0U) {
		return 0;
	}
	if (n == 1U || a <= x[0] * URAD_S_PER_RPM) {
		return sign_of(y[0], w);
	}
	while (k < n - 1U && a > x[k] * URAD_S_PER_RPM) {
		k++;
	}

	int64_t x0 = x[k - 1] * URAD_S_PER_RPM;
	int64_t dx = (x[k] - x[k - 1]) * URAD_S_PER_RPM;

	if (dx <= 0) {
		return sign_of(y[k], w);
	}
	return sign_of(y[k - 1] + div_round((int64_t)(y[k] - y[k - 1]) * (a - x0), dx), w);
}

/* rpm to urad/s. */
#define RPM_U(r) ((int64_t)(r) * URAD_S_PER_RPM)

/*
 * Zero friction (torque mode): the rotor keeps the speed the hand gave it.
 * Friction compensation alone cannot do that: any error of the friction
 * model drives the speed to where model and friction agree, and a finger
 * looks like friction. So the speed is held, and a hand overrides the hold:
 *
 * - Free (a hand on it, or just let go): the measured friction curve as
 *   feedforward plus the residual estimate, nothing else: the hand moves the
 *   rotor freely. Once J dw/dt stays steady and small for
 *   DEMO_FREE_SETTLE_US, the hand is gone: the present speed is held.
 *   Nothing is learnt from that: a steady finger looks just like friction.
 * - Hold: feedforward + residual + a proportional push back towards the
 *   held speed, DEMO_FREE_HAND_UNM at DEMO_FREE_HAND_RPM off. Further off is
 *   a hand: free again. Close to the held speed the residual is learnt (an
 *   integral, DEMO_FREE_LEARN_US); not further off, so a light finger is not
 *   learnt as friction.
 * - Below DEMO_FREE_MIN_RPM the torque is 0: a rotor stopped by hand stays
 *   stopped and starts freely when pushed. Below DEMO_FREE_HOLD_MIN_RPM the
 *   speed is not held.
 */
/* Zero friction, free: time J dw/dt has been steady and small (no hand). */
static void calm_step(struct demo *d, uint32_t dt)
{
	int32_t t = d->t_un;

	if (d->calm == 0U) {
		d->t_min = t;
		d->t_max = t;
	}
	d->t_min = (t < d->t_min) ? t : d->t_min;
	d->t_max = (t > d->t_max) ? t : d->t_max;
	if (abs64(t) > DEMO_FREE_SETTLE_UNM ||
	    (int64_t)d->t_max - d->t_min > DEMO_FREE_STEADY_UNM) {
		d->calm = 0U;
		return;
	}
	d->calm = (d->calm < UINT32_MAX - dt) ? d->calm + dt : UINT32_MAX;
}

/* The hold's push back for the speed error \p e (urad/s), in uNm times \p unit. */
static int64_t hand_push(int64_t e, int64_t unit)
{
	return div_round(e * DEMO_FREE_HAND_UNM * unit, RPM_U(DEMO_FREE_HAND_RPM));
}

static struct demo_cmd free_step(struct demo *d, int32_t speed, uint32_t dt)
{
	int64_t j = d->cfg.inertia;

	d->w = lowpass(d->w, (int64_t)speed * 1000, dt, DEMO_FREE_MEAS_TAU_US);
	/* J (1e-9 kg m^2) dw (urad/s) / tau (us) = 1e-9 J dw / tau Nm. */
	d->t_un = sat32(div_round(j * ((int64_t)d->w - d->w_hat), 1000LL * DEMO_FREE_ACC_TAU_US));
	d->w_hat = lowpass(d->w_hat, d->w, dt, DEMO_FREE_ACC_TAU_US);
	if (abs64(d->w) < RPM_U(DEMO_FREE_MIN_RPM) || j <= 0) {
		d->hold = false;
		d->calm = 0U;
		return torque_cmd(0);
	}

	int64_t e = (int64_t)d->w_set - d->w;

	if (d->hold && abs64(e) > RPM_U(DEMO_FREE_HAND_RPM)) {
		d->hold = false;
		d->calm = 0U;
	}
	if (!d->hold) {
		calm_step(d, dt);
		if (d->calm >= DEMO_FREE_SETTLE_US &&
		    abs64(d->w) >= RPM_U(DEMO_FREE_HOLD_MIN_RPM)) {
			d->hold = true;
			d->w_set = d->w;
			e = 0;
		}
	}
	if (!d->hold) {
		return torque_cmd(friction(d, d->w) + div_round(d->t_hat, 1000));
	}
	/* Near the top speed the drive cuts the torque: nothing to learn. */
	if (abs64(e) <= RPM_U(DEMO_FREE_LEARN_RPM) &&
	    abs64(d->w) < RPM_U(DEMO_SPEED_MAX_RPM) * 9 / 10) {
		/* nNm: the push (uNm x 1000) times dt / DEMO_FREE_LEARN_US. */
		int64_t step = div_round(hand_push(e, 1000) * dt, DEMO_FREE_LEARN_US);

		d->t_hat = (int32_t)clamp64(d->t_hat + step, -1000LL * DEMO_FREE_RES_MAX_UNM,
					    1000LL * DEMO_FREE_RES_MAX_UNM);
	}
	return torque_cmd(friction(d, d->w_set) + div_round(d->t_hat, 1000) + hand_push(e, 1));
}

/*
 * Detent profile 0..PPM (of DEMO_KNOB_UNM) over the distance a (mdeg from
 * the edge of the dead band, up to the midpoint): a quarter sine up to the
 * peak, a raised cosine down to the middle level, then flat, and a quarter
 * sine to zero at the midpoint (DEMO_KNOB_MID_RAMP_MDEG). The raised cosine
 * 0.5 (1 + cos(pi v)) is cos^2(pi v / 2) = 1 - sin^2(pi v / 2).
 */
static int64_t detent_shape(int64_t a)
{
	if (a < KNOB_P) {
		return sin_quarter(div_round(a * PPM, KNOB_P));
	}
	if (a < KNOB_F) {
		int64_t s = sin_quarter(div_round((a - KNOB_P) * PPM, KNOB_F - KNOB_P));
		int64_t c2 = PPM - div_round(s * s, PPM);

		return KNOB_M + div_round((PPM - KNOB_M) * c2, PPM);
	}

	int64_t g = sin_quarter(div_round(clamp64(KNOB_MID - a, 0, DEMO_KNOB_MID_RAMP_MDEG) * PPM,
					  DEMO_KNOB_MID_RAMP_MDEG));

	return div_round(KNOB_M * g, PPM);
}

static int64_t knob_torque(int64_t shape)
{
	return div_round(DEMO_KNOB_UNM * shape, PPM);
}

/*
 * Knob (torque mode, a haptic detent). The rotor is attracted to the
 * present detent #detent, which changes only DEMO_KNOB_HYST_MDEG past the
 * midpoint, so angle noise there cannot flip the torque. Around it a
 * periodic detent torque (0 within DEMO_KNOB_DEAD_MDEG of the detent, so
 * the noisy HFI angle drives nothing at rest: cogging and friction hold the
 * rotor there), beyond the end detents a stiff wall up to the full current.
 * The detent spring (slope at a detent) and the wall are damped with
 * DEMO_KNOB_ZETA_PERMILLE, in the dead band on the smooth 10 ms speed, from
 * DEMO_KNOB_DAMP_FADE_MDEG past it on the 1 ms speed; while
 * turning, the friction curve is fed forward so the detents alone are felt.
 * Above DEMO_KNOB_RUN_RPM no torque pushes along the motion.
 */
int32_t demo_knob_damp_pct = 100;

static struct demo_cmd knob_step(struct demo *d, const struct demo_in *in)
{
	const int64_t s = DEMO_DETENT_MDEG;
	const int64_t h = DEMO_KNOB_HYST_MDEG;
	const int last = DEMO_DETENTS - 1;
	/* Position relative to detent 0, mdeg. */
	int64_t rel = div_round(d->cfg.cw * ((int64_t)in->pos - d->base) * MDEG_PER_RAD_M3, PPM);
	int64_t x;
	int64_t a;
	int64_t t;
	int64_t c;

	if (in->has_obs) {
		/* The observer: quiet and without lag, no further filter. */
		d->w_knob = sat32((int64_t)in->speed_obs * 1000);
	} else {
		d->w_knob = lowpass(d->w_knob, (int64_t)in->speed_fast * 1000, in->dt,
				    DEMO_KNOB_TAU_US);
	}
	d->w = lowpass(d->w, (int64_t)in->speed * 1000, in->dt, DEMO_FREE_MEAS_TAU_US);

	int64_t w = d->cfg.cw * (int64_t)d->w_knob;

	/* Next detent only past the midpoint plus the hysteresis. */
	x = rel - d->detent * s;
	while (x > s / 2 + h && d->detent < last) {
		d->detent++;
		x -= s;
	}
	while (x < -s / 2 - h && d->detent > 0) {
		d->detent--;
		x += s;
	}
	/* Distance from the edge of the dead band, mdeg. */
	a = abs64(x) - DEMO_KNOB_DEAD_MDEG;
	a = (a > 0) ? a : 0;

	if ((d->detent == 0 && x < 0) || (d->detent == last && x > 0)) {
		/* Beyond an end detent: as a detent up to its peak, then a ramp to the wall. */
		if (a < KNOB_P) {
			c = d->c_detent;
			t = knob_torque(detent_shape(a));
		} else {
			c = d->c_wall;
			t = DEMO_KNOB_UNM +
			    div_round((int64_t)(DEMO_KNOB_WALL_UNM - DEMO_KNOB_UNM) * (a - KNOB_P),
				      DEMO_KNOB_WALL_MDEG);
			t = (t < DEMO_KNOB_WALL_UNM) ? t : DEMO_KNOB_WALL_UNM;
		}
		t = -sign_of(t, x);
	} else {
		c = d->c_detent;
		/*
		 * Past the midpoint (up to the hysteresis) the next detent pulls:
		 * the profile mirrored there, continuous through zero.
		 */
		t = (abs64(x) <= s / 2)
			    ? -sign_of(knob_torque(detent_shape(a)), x)
			    : sign_of(knob_torque(detent_shape(s - abs64(x) - DEMO_KNOB_DEAD_MDEG)),
				      x);
		/* Not close to a detent: there it would feed an oscillation. */
		if (abs64(d->w) >= RPM_U(DEMO_FREE_MIN_RPM) && abs64(x) > DEMO_KNOB_FF_OFF_MDEG) {
			t += d->cfg.cw * friction(d, d->w);
		}
	}
	/*
	 * Damping ratio zeta for the spring k on the rotor inertia: on the
	 * smooth 10 ms speed in the dead band, blended to the 1 ms speed past it.
	 */
	int64_t r =
		(a < DEMO_KNOB_DAMP_FADE_MDEG) ? div_round(a * PPM, DEMO_KNOB_DAMP_FADE_MDEG) : PPM;
	int64_t wd = div_round(r * w + (PPM - r) * d->cfg.cw * d->w, PPM);

	/*
	 * c (1e-9 Nm s/rad) wd (urad/s) = 1e-15 Nm = 1e-9 uNm, times zeta
	 * (per mille) and the percentage: / 1e14 in all. Both are int32: c wd
	 * / 1e6 (1e-3 uNm) < 4.7e12, times 700 x 1000 % stays in int64.
	 */
	t -= div_round(div_round(c * wd, 1000000) * DEMO_KNOB_ZETA_PERMILLE *
			       clamp64(demo_knob_damp_pct, 0, 1000),
		       100000000LL);
	/* Never drive a runaway: above DEMO_KNOB_RUN_RPM only braking torque. */
	if (abs64(w) > RPM_U(DEMO_KNOB_RUN_RPM) && ((t > 0 && w > 0) || (t < 0 && w < 0))) {
		t = 0;
	}
	return torque_cmd(d->cfg.cw * t);
}

/* 2 sqrt(k J), 1e-9 Nm s/rad, for the stiffness \p k_unm_rad (uNm/rad). */
static int32_t damping(int64_t k_unm_rad, int64_t j)
{
	/* k J = k_u 1e-6 J 1e-9; sqrt in units of 1e-9: sqrt(k_u J 1e3). */
	if (k_unm_rad <= 0 || j <= 0) {
		return 0;
	}
	return sat32(2 * (int64_t)isqrt64((uint64_t)k_unm_rad * (uint64_t)j * 1000U));
}

void demo_init(struct demo *d, const struct demo_cfg *cfg)
{
	*d = (struct demo){.cfg = *cfg, .app = DEMO_SPEED};
	d->cfg.cw = (d->cfg.cw < 0) ? -1 : 1;
	if (!(d->cfg.pot_range > 0 && d->cfg.pot_range <= TWO_PI_U6 / 1000)) {
		d->cfg.pot_range = (int32_t)div_round(270LL * TWO_PI_U6, 360000);
	}
	if (d->cfg.inertia < 0) {
		d->cfg.inertia = 0;
	}
	if (d->cfg.fric_rpm == NULL || d->cfg.fric_unm == NULL) {
		d->cfg.fric_n = 0U;
	}
	/*
	 * Detent spring at a detent: DEMO_KNOB_UNM (pi/2) / peak; with the
	 * peak in degrees the pi cancels: DEMO_KNOB_UNM 90 / peak_deg.
	 */
	d->c_detent = damping(div_round((int64_t)DEMO_KNOB_UNM * 90000, KNOB_P), d->cfg.inertia);
	/* Wall: (DEMO_KNOB_WALL_UNM - DEMO_KNOB_UNM) over DEMO_KNOB_WALL_MDEG. */
	d->c_wall =
		damping(div_round((int64_t)(DEMO_KNOB_WALL_UNM - DEMO_KNOB_UNM) * MDEG_PER_RAD_M3,
				  1000LL * DEMO_KNOB_WALL_MDEG),
			d->cfg.inertia);
}

struct demo_cmd demo_enter(struct demo *d, enum demo_app app, int32_t pot, int32_t pos)
{
	struct demo_cmd c;

	d->app = (enum demo_app)((unsigned int)app % DEMO_COUNT);
	switch (d->app) {
	case DEMO_POSITION:
		/* The present rotor position belongs to the present pot angle. */
		d->base = sat32(pos - pot_angle(d, pot));
		c = pos_cmd(pos, 0);
		break;
	case DEMO_MULTITURN:
		/* Entered in the upper half: here is the far position. */
		d->upper = pot > PPM / 2;
		d->base = sat32(pos - (d->upper ? d->cfg.cw * turns_mrad() : 0));
		c = pos_cmd(pos, 0);
		break;
	case DEMO_KNOB:
		/* Detent 0 here; the others follow clockwise. */
		d->base = pos;
		d->detent = 0;
		d->w_knob = 0;
		d->w = 0;
		c = torque_cmd(0);
		break;
	case DEMO_FREE:
		d->w = 0;
		d->w_hat = 0;
		d->t_hat = 0;
		d->t_un = 0;
		d->w_set = 0;
		d->calm = 0U;
		d->hold = false;
		c = torque_cmd(0);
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
	int32_t pot = in->pot;
	struct demo_cmd c = {.kind = DEMO_CMD_NONE};

	switch (d->app) {
	case DEMO_SPEED: {
		int64_t w = speed_target(d, pot);

		/* Exact 0 always gets through: it holds position. */
		if (abs64(w - d->last) >= SPEED_STEP_MIN || (w == 0 && d->last != 0)) {
			c = speed_cmd(w);
		}
		break;
	}
	case DEMO_POSITION: {
		int64_t p = d->base + pot_angle(d, pot);

		if (abs64(p - d->last) >= POS_STEP_MIN) {
			c = pos_cmd(p, 0);
		}
		break;
	}
	case DEMO_MULTITURN: {
		bool up = d->upper ? (pot > POT_DOWN) : (pot > POT_UP);

		if (up != d->upper) {
			d->upper = up;
			c = pos_cmd(multiturn_target(d), 0);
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
