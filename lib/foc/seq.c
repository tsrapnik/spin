/*
 * SPDX-License-Identifier: MIT
 *
 * Startup and speed sequencer (thread side), see struct foc_seq_cfg in
 * pmsm/foc.h.
 */

#include <stdbool.h>
#include <stddef.h>

#include <pmsm/foc.h>

/* Non-negative and finite, else 0. */
static float nonneg(float x)
{
	return (x >= 0.0f && x <= FLT_MAX) ? x : 0.0f;
}

void foc_seq_init(struct foc_seq *s, const struct foc_seq_cfg *cfg)
{
	float kt = foc_torque_constant(cfg->psi, cfg->pole_pairs);

	*s = (struct foc_seq){0};
	s->ts = nonneg(cfg->ts);
	foc_pi_init(&s->speed, foc_gains_speed(cfg->j, kt, cfg->bw_speed_hz), s->ts);
	s->pp = (float)cfg->pole_pairs;
	s->i_max = nonneg(cfg->i_max);
	s->i_start = nonneg(cfg->i_start);
	s->t_align = nonneg(cfg->t_align);
	s->accel_start = nonneg(cfg->accel_start);
	s->w_max = nonneg(cfg->w_max);
	/* At most the top speed, so the clamps below stay ordered. */
	s->w_handover = fminf(nonneg(cfg->w_handover), s->w_max);
	s->accel = nonneg(cfg->accel);
	s->hfi = (cfg->hfi != 0U) ? 1U : 0U;
	s->t_lock = nonneg(cfg->t_lock);
	s->i_pol = nonneg(cfg->i_pol);
	s->t_pol_ramp = nonneg(cfg->t_pol_ramp);
	s->t_pol_meas = nonneg(cfg->t_pol_meas);
	s->dir = 1.0f;
	s->state = FOC_STATE_STOP;
	s->cmd.state = FOC_STATE_STOP;
	s->k_pos = (s->hfi != 0U) ? nonneg(FOC_2PI_F * nonneg(cfg->bw_pos_hz)) : 0.0f;
	s->lag = nonneg(cfg->lag);
	/* kt = 0 gives +Inf or NaN here: no feedforward. */
	s->k_ff = nonneg(nonneg(cfg->j) / kt);
	s->mode = FOC_SEQ_SPEED;
	s->w_move = s->w_max;
	foc_seq_set_detent(s, cfg->detent);
	foc_seq_set_speed_filter(s, cfg->bw_wfb_hz);
}

void foc_seq_set_speed_filter(struct foc_seq *s, float hz)
{
	/* Exact discretisation of the first-order pole; 0 or Inf: no filter. */
	float a = 1.0f - expf(-FOC_2PI_F * nonneg(hz) * s->ts);

	s->a_wfb = (a > 0.0f && a <= 1.0f) ? a : 1.0f;
}

void foc_seq_set_gains(struct foc_seq *s, float bw_speed_hz, float bw_pos_hz)
{
	float integ = s->speed.integ;

	/* k_ff = J / K_t: the same gains as foc_gains_speed(J, K_t, bw). */
	foc_pi_init(&s->speed, foc_gains_speed(s->k_ff, 1.0f, nonneg(bw_speed_hz)), s->ts);
	s->speed.integ = integ;
	if (s->hfi != 0U) {
		s->k_pos = nonneg(FOC_2PI_F * nonneg(bw_pos_hz));
	}
}

void foc_seq_set_detent(struct foc_seq *s, const struct foc_harm *h)
{
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		bool ok = h[k].n > 0U && h[k].n <= FOC_HARM_ORDER_MAX && isfinite(h[k].a) &&
			  isfinite(h[k].b);

		s->detent[k] = ok ? (struct foc_harm){.n = h[k].n,
						      .a = foc_clampf(h[k].a, -s->i_max, s->i_max),
						      .b = foc_clampf(h[k].b, -s->i_max, s->i_max)}
				  : (struct foc_harm){0};
	}
}

void foc_seq_fit_start(struct foc_seq *s, const unsigned int *n)
{
	unsigned int o[FOC_HARM_MAX];

	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		o[k] = (n[k] <= FOC_HARM_ORDER_MAX) ? n[k] : 0U;
	}
	foc_harm_fit_init(&s->fit, o);
	s->fit_on = 1U;
}

void foc_seq_fit_stop(struct foc_seq *s, struct foc_harm *h, unsigned int *count)
{
	s->fit_on = 0U;
	foc_harm_fit_get(&s->fit, h);
	if (count != NULL) {
		*count = s->fit.count;
	}
}

/*
 * Detent feedforward at the electrical angle \p theta, rad, with the
 * electrical speed \p w_e, rad/s: each order fades from full weight at
 * FOC_SEQ_DETENT_FULL_RAD of phase per step to none at
 * FOC_SEQ_DETENT_ZERO_RAD, so the 1 kHz step never aliases it.
 */
static float detent_eval(const struct foc_seq *s, float theta, float w_e)
{
	float adv = fabsf(w_e) * s->ts;
	float x = 0.0f;

	if (!isfinite(theta) || !(adv <= FLT_MAX)) {
		return 0.0f;
	}
	for (unsigned int k = 0; k < FOC_HARM_MAX; k++) {
		const struct foc_harm *h = &s->detent[k];

		if (h->n == 0U) {
			continue;
		}

		float g = (FOC_SEQ_DETENT_ZERO_RAD - (float)h->n * adv) /
			  (FOC_SEQ_DETENT_ZERO_RAD - FOC_SEQ_DETENT_FULL_RAD);

		g = foc_clampf(g, 0.0f, 1.0f);
		if (g > 0.0f) {
			struct foc_sincos sc = foc_sincos(foc_wrap_pi((float)h->n * theta));

			x += g * (h->a * sc.cos + h->b * sc.sin);
		}
	}
	return foc_sanitizef(x, s->i_max);
}

/*
 * v1: target in the start direction, between w_handover and w_max.
 * HFI: anywhere in [-w_max, w_max].
 */
static float clamp_target(const struct foc_seq *s, float w)
{
	if (s->hfi != 0U) {
		return foc_sanitizef(w, s->w_max);
	}
	return s->dir * foc_clampf(s->dir * foc_sanitizef(w, FLT_MAX), s->w_handover, s->w_max);
}

void foc_seq_start(struct foc_seq *s, float w)
{
	if (s->state != FOC_STATE_STOP) {
		return;
	}
	s->dir = (w < 0.0f) ? -1.0f : 1.0f;
	s->target = clamp_target(s, w);
	s->run = 1U;
	s->mode = FOC_SEQ_SPEED;
	s->origin_set = 0U;
}

void foc_seq_set_speed(struct foc_seq *s, float w)
{
	s->target = clamp_target(s, w);
	s->mode = FOC_SEQ_SPEED;
}

bool foc_seq_set_position(struct foc_seq *s, float pos, float w)
{
	if (!foc_seq_has_position(s) || isnan(pos)) {
		return false;
	}
	s->pos_target = foc_clampf(pos, -FOC_SEQ_POS_MAX, FOC_SEQ_POS_MAX);
	/* +Inf fails the second test too: w_max. */
	s->w_move = (w > 0.0f && w <= FLT_MAX) ? fminf(w, s->w_max) : s->w_max;
	s->mode = FOC_SEQ_POSITION;
	return true;
}

bool foc_seq_set_current(struct foc_seq *s, float iq)
{
	if (!foc_seq_has_position(s)) {
		return false;
	}
	s->iq_target = foc_sanitizef(iq, s->i_max);
	s->mode = FOC_SEQ_CURRENT;
	return true;
}

/*
 * Next profile speed towards a stop at distance d (rad), from speed v.
 * Braking curve for discrete steps: moving at v and then slowing by a ts per
 * step covers v^2 / (2 a) + v ts / 2, so the fastest speed that can still
 * stop within |d| is the positive root of v^2 + a ts v - 2 a |d| = 0. Speed
 * limit v_max, acceleration limit a; the step that would pass the target
 * lands on it (and may slow by a little more than a ts). Within eps of the
 * target and slow enough to stop: stop (no creep on float residuals).
 */
static float profile(float v, float d, float v_max, float a, float ts, float eps)
{
	float h = 0.5f * a * ts;
	float vb = sqrtf(h * h + 2.0f * a * fabsf(d)) - h;
	float dv = a * ts;

	if (fabsf(d) <= eps && fabsf(v) <= dv) {
		return 0.0f;
	}

	float vn = foc_clampf(copysignf(fminf(v_max, vb), d), v - dv, v + dv);

	if (vn * d > 0.0f && fabsf(vn) * ts >= fabsf(d)) {
		vn = d / ts;
	}
	return vn;
}

/*
 * Mean speed over the last step from the angle difference: exact average
 * (no aliasing of the per-cycle PLL noise) with half a step of delay, where
 * omega_f's 60 degree average is up to 6.4 ms late at low speed (LOG.md,
 * P2.2).
 */
static void measure(struct foc_seq *s, struct foc_pos fb)
{
	float pp = fmaxf(s->pp, 1.0f);

	s->w_meas = (s->ts > 0.0f)
			    ? foc_sanitizef(foc_pos_sub(fb, s->fb_prev) / (pp * s->ts), FLT_MAX)
			    : 0.0f;
	s->fb_prev = fb;
	s->w_fb = foc_sanitizef(s->w_fb + s->a_wfb * (s->w_meas - s->w_fb), FLT_MAX);
	s->pos = foc_sanitizef(foc_pos_sub(fb, s->origin) / pp, FLT_MAX);
}

/*
 * Current mode: i_q as set (none in the direction of motion beyond w_max)
 * plus the detent feedforward; the loops track the rotor (reference on the
 * measured position and speed, integrator on i_q) for a bumpless return.
 */
static void run_current(struct foc_seq *s, struct foc_pos fb, float *iq)
{
	measure(s, fb);
	s->ref = fb;
	s->w_ref = foc_sanitizef(s->w_fb, s->w_max);
	s->w_cmd = s->w_ref;
	s->i_ff = 0.0f;
	s->pos_ref = s->pos;
	/* No drive beyond the top speed (the voltage limit is near). */
	float i = (s->iq_target * s->w_meas > 0.0f && fabsf(s->w_meas) > s->w_max) ? 0.0f
										   : s->iq_target;
	float pp = fmaxf(s->pp, 1.0f);

	/* Detent feedforward as in the position loop: the torque is the one asked for. */
	s->i_det = detent_eval(s, fb.theta + pp * s->w_meas * 0.5f * s->ts, pp * s->w_meas);
	s->speed.integ = i;
	*iq = foc_clampf(i + s->i_det, -s->i_max, s->i_max);
}

/*
 * RUN with the position loop (docs/PLAN.md v3): profile -> reference
 * position -> square-root position controller + profile speed -> speed PI
 * + acceleration feedforward -> i_q.
 */
static void run_position(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;
	float pp = fmaxf(s->pp, 1.0f);
	struct foc_pos fb = {.turns = st->turns, .theta = foc_wrap_pi(st->theta)};

	c->i_ref.d = 0.0f;
	if (s->origin_set == 0U) {
		/* Wait for the controller in RUN: a flip sent at RUN entry is then applied. */
		if (st->state != FOC_STATE_RUN) {
			c->i_ref.q = 0.0f;
			return;
		}
		s->origin = fb;
		s->ref = fb;
		s->fb_prev = fb;
		s->w_fb = 0.0f;
		s->origin_set = 1U;
	}

	float ts = s->ts;
	float w_old = s->w_ref;

	if (s->mode == FOC_SEQ_CURRENT) {
		run_current(s, fb, &c->i_ref.q);
		return;
	}
	if (s->mode == FOC_SEQ_POSITION) {
		float d = s->pos_target - foc_pos_sub(s->ref, s->origin) / pp;

		/* Resolution of the target and of the reference (a few float ulps). */
		float eps = 1e-6f * (1.0f + fabsf(s->pos_target));

		s->w_ref =
			profile(s->w_ref, foc_sanitizef(d, FLT_MAX), s->w_move, s->accel, ts, eps);
	} else {
		float step = s->accel * ts;

		s->w_ref += foc_clampf(s->target - s->w_ref, -step, step);
	}
	s->w_ref = foc_sanitizef(s->w_ref, s->w_max);
	s->ref = foc_pos_add(s->ref, pp * s->w_ref * ts);

	float e = foc_sanitizef(foc_pos_sub(s->ref, fb) / pp, FOC_SEQ_POS_MAX);
	bool hold = s->mode == FOC_SEQ_POSITION || (s->target == 0.0f && s->w_ref == 0.0f);

	if (!hold && fabsf(e) > s->lag) {
		/* Drag the reference: a stalled rotor gets no catch-up move later. */
		e = copysignf(s->lag, e);
		s->ref = foc_pos_add(fb, pp * e);
	}

	float v_lim = (s->mode == FOC_SEQ_POSITION) ? s->w_move : s->w_max;
	float ae = fabsf(e);
	float corr = fminf(fminf(s->k_pos * ae, sqrtf(2.0f * s->accel * ae)), v_lim);
	float v = foc_clampf(s->w_ref + copysignf(corr, e), -s->w_max, s->w_max);
	float i_ff = (ts > 0.0f) ? s->k_ff * (s->w_ref - w_old) / ts : 0.0f;

	s->w_cmd = v;
	s->i_ff = foc_sanitizef(i_ff, s->i_max);
	/* Speed feedback: the mean speed over the last step. */
	measure(s, fb);
	/*
	 * Detent feedforward at the angle half a step ahead (the command acts
	 * over the coming step), added to the current reference only: the
	 * current loop stays closed (docs/PLAN.md, IP).
	 */
	float th_ff = fb.theta + pp * s->w_fb * 0.5f * ts;

	s->i_det = detent_eval(s, th_ff, pp * s->w_fb);

	float i_add = foc_clampf(s->i_ff + s->i_det, -s->i_max, s->i_max);

	c->i_ref.q = foc_clampf(
		foc_pi_step(&s->speed, v - s->w_fb, -s->i_max - i_add, s->i_max - i_add) + i_add,
		-s->i_max, s->i_max);
	if (s->fit_on != 0U) {
		/* What the rotor needs at this angle: all of i_q but the acceleration part. */
		foc_harm_fit_add(&s->fit, foc_wrap_pi(th_ff), c->i_ref.q - s->i_ff);
	}
	s->pos_ref = foc_sanitizef(foc_pos_sub(s->ref, s->origin) / pp, FLT_MAX);
}

static void enter(struct foc_seq *s, enum foc_state st)
{
	s->state = st;
	s->t = 0.0f;
}

/* Result of HF window \p id from the status: positive and finite, else 0. */
static float window(const struct foc_status *st, unsigned char id)
{
	bool ok = st->hf_meas == id && st->hf_n > 0U && st->hf_par > 0.0f && st->hf_par <= FLT_MAX;

	return ok ? st->hf_par : 0.0f;
}

static void fail(struct foc_seq *s, unsigned int bits)
{
	s->faults = bits;
	enter(s, FOC_STATE_FAULT);
	s->cmd = (struct foc_cmd){.state = FOC_STATE_FAULT};
}

/*
 * Polarity test, one-sided (docs/DESIGN.md, v2 Polarity): window 1 at i_d = 0,
 * ramp up, window 2 at +i_pol, ramp down, decide, flip if the bias raised
 * the incremental inductance (the PLL sits on -d), then RUN from 0.
 *
 * Timeline from entering POLARITY: [0, m) window 1; [m, m + r) ramp up;
 * [m + r, 2m + r) window 2; [2m + r, 2m + 2r) ramp down. A window's result
 * is read at the step that ends it: the status still holds that window.
 */
static void polarity_step(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;
	float m = s->t_pol_meas;
	float r = s->t_pol_ramp;
	float t = s->t;
	float rr = fmaxf(r, FLT_MIN);

	if (t < m) {
		c->hf_meas = 1U;
		c->i_ref.d = 0.0f;
	} else if (t < m + r) {
		if (c->hf_meas == 1U) {
			s->par_ref = window(st, 1U);
		}
		c->hf_meas = 0U;
		c->i_ref.d = s->i_pol * foc_clampf((t - m) / rr, 0.0f, 1.0f);
	} else if (t < 2.0f * m + r) {
		if (c->hf_meas == 1U) {
			/* No ramp (r below one step): window 1 ends here. */
			s->par_ref = window(st, 1U);
		}
		c->hf_meas = 2U;
		c->i_ref.d = s->i_pol;
	} else if (t < 2.0f * m + 2.0f * r) {
		if (c->hf_meas == 2U) {
			float par = window(st, 2U);

			s->pol_ratio = (s->par_ref > 0.0f && par > 0.0f)
					       ? foc_sanitizef(par / s->par_ref, FLT_MAX)
					       : 0.0f;
		}
		c->hf_meas = 0U;
		c->i_ref.d = s->i_pol * foc_clampf(1.0f - (t - 2.0f * m - r) / rr, 0.0f, 1.0f);
	} else {
		if (c->hf_meas == 2U) {
			/* No ramp: window 2 ends here. */
			float par = window(st, 2U);

			s->pol_ratio = (s->par_ref > 0.0f && par > 0.0f)
					       ? foc_sanitizef(par / s->par_ref, FLT_MAX)
					       : 0.0f;
		}
		if (!(fabsf(s->pol_ratio - 1.0f) >= FOC_POL_MIN_CONTRAST && s->pol_ratio > 0.0f)) {
			fail(s, FOC_FAULT_HFI);
			return;
		}
		/* Bias with the magnet flux saturates d further: larger response. */
		s->pol_flipped = (s->pol_ratio < 1.0f) ? 1U : 0U;
		if (s->pol_flipped != 0U) {
			s->flip++;
		}
		foc_pi_reset(&s->speed, 0.0f);
		s->w_ref = 0.0f;
		s->origin_set = 0U;
		enter(s, FOC_STATE_RUN);
		*c = (struct foc_cmd){.state = FOC_STATE_RUN, .flip = s->flip};
	}
}

const struct foc_cmd *foc_seq_step(struct foc_seq *s, const struct foc_status *st)
{
	struct foc_cmd *c = &s->cmd;

	if (st->state == FOC_STATE_FAULT && s->state != FOC_STATE_STOP) {
		/* Also catches a fault the controller raised before it saw our command. */
		if (s->state != FOC_STATE_FAULT) {
			s->faults = st->faults;
		}
		enter(s, FOC_STATE_FAULT);
	}
	if (s->run == 0U && s->state != FOC_STATE_STOP) {
		enter(s, FOC_STATE_STOP);
	}

	s->t += s->ts;
	switch (s->state) {
	case FOC_STATE_STOP:
		*c = (struct foc_cmd){.state = FOC_STATE_STOP};
		/* Wait for the controller to be off too (it leaves FAULT on STOP). */
		if (s->run != 0U && st->state == FOC_STATE_STOP) {
			s->faults = 0U;
			s->w_forced = 0.0f;
			if (s->hfi != 0U) {
				s->pol_flipped = 0U;
				s->pol_ratio = 0.0f;
				enter(s, FOC_STATE_HF_LOCK);
				*c = (struct foc_cmd){.state = FOC_STATE_HF_LOCK, .flip = s->flip};
			} else {
				enter(s, FOC_STATE_ALIGN);
				*c = (struct foc_cmd){.state = FOC_STATE_ALIGN, .pll_hold = 1U};
			}
		}
		break;
	case FOC_STATE_HF_LOCK:
		if (s->t >= s->t_lock) {
			enter(s, FOC_STATE_POLARITY);
			*c = (struct foc_cmd){
				.state = FOC_STATE_POLARITY, .hf_meas = 1U, .flip = s->flip};
		}
		break;
	case FOC_STATE_POLARITY:
		polarity_step(s, st);
		break;
	case FOC_STATE_ALIGN: {
		float x = s->t / fmaxf(s->t_align, FLT_MIN);

		/* Ramp over the first half: no current step to kick the rotor. */
		c->i_ref.d = s->i_start * foc_clampf(2.0f * x, 0.0f, 1.0f);
		/*
		 * Third quarter: turn the vector by 90 degrees in the start
		 * direction. A rotor at the dead point of the first half (180
		 * degrees off) now sees full torque.
		 */
		c->w_forced = (x > 0.5f && x <= 0.75f) ? s->dir * (0.5f * FOC_PI_F) /
								 fmaxf(0.25f * s->t_align, FLT_MIN)
						       : 0.0f;
		if (s->t >= s->t_align) {
			enter(s, FOC_STATE_IF);
			c->state = FOC_STATE_IF;
			c->i_ref.d = s->i_start;
			c->w_forced = 0.0f;
		}
		break;
	}
	case FOC_STATE_IF:
		s->w_forced = s->dir *
			      fminf(s->dir * s->w_forced + s->accel_start * s->ts, s->w_handover);
		c->w_forced = s->pp * s->w_forced;
		c->pll_hold = (s->dir * s->w_forced < 0.5f * s->w_handover) ? 1U : 0U;
		if (s->dir * s->w_forced >= s->w_handover) {
			/* Torque-producing part of the I/f current, in the PLL frame. */
			foc_pi_reset(&s->speed, s->i_start * foc_sincos(st->delta).sin);
			s->w_ref = s->w_forced;
			enter(s, FOC_STATE_RUN);
			*c = (struct foc_cmd){
				.state = FOC_STATE_RUN,
				.i_ref.q = foc_clampf(s->speed.integ, -s->i_max, s->i_max)};
		}
		break;
	case FOC_STATE_RUN: {
		if (foc_seq_has_position(s)) {
			run_position(s, st);
			break;
		}

		float step = s->accel * s->ts;

		s->w_ref += foc_clampf(s->target - s->w_ref, -step, step);
		c->i_ref.d = 0.0f;
		c->i_ref.q = foc_pi_step(&s->speed, s->w_ref - st->omega_f / fmaxf(s->pp, 1.0f),
					 -s->i_max, s->i_max);
		break;
	}
	default:
		*c = (struct foc_cmd){.state = FOC_STATE_FAULT};
		break;
	}
	return c;
}
