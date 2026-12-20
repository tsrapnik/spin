/*
 * SPDX-License-Identifier: MIT
 *
 * Per-PWM-cycle controller (ISR side), see struct foc_cycle in pmsm/foc.h.
 */

#include <stdbool.h>

#include <pmsm/foc.h>

/* Positive and finite, else 0. */
static float pos_or_zero(float x)
{
	return (x > 0.0f && x <= FLT_MAX) ? x : 0.0f;
}

/* Injection settings; leaves hfi_on 0 if the amplitude or the saliency is unusable. */
static void hfi_init(struct foc_cycle *c, const struct foc_cycle_cfg *cfg)
{
	float vh = pos_or_zero(cfg->hfi_vh);
	/* Along-axis response per volt at 90 deg error is ts / L_q; accept from a quarter of it. */
	float ls = pos_or_zero(cfg->ls);
	float di_min = (ls > 0.0f) ? 0.25f * c->ts / (ls * (1.0f + fabsf(cfg->hfi_ks))) : 0.0f;

	foc_hfi_init(&c->hfi, cfg->hfi_ks, cfg->delay, foc_sanitizef(di_min, FLT_MAX));
	c->hfi_on = (vh > 0.0f && c->hfi.k_eps != 0.0f) ? 1U : 0U;
	c->hfi_vh = vh;
	c->hfi_w_lo = pos_or_zero(cfg->hfi_w_lo);
	c->hfi_w_hi = fmaxf(pos_or_zero(cfg->hfi_w_hi), c->hfi_w_lo);
	c->hfi_w_off = fmaxf(pos_or_zero(cfg->hfi_w_off), c->hfi_w_hi);

	float t = pos_or_zero(cfg->hfi_t_fade);

	c->hfi_k_fade = (t > c->ts) ? c->ts / t : 1.0f;

	float psi = pos_or_zero(cfg->hfi_psi);

	c->hfi_inv_psi = (psi > 0.0f) ? pos_or_zero(1.0f / psi) : 0.0f;

	/* Angle correction: non-finite terms and orders out of range count as 0. */
	c->hfi_k_cross = isfinite(cfg->hfi_k_cross) ? cfg->hfi_k_cross : 0.0f;
	c->hfi_offset = foc_sanitizef(cfg->hfi_offset, FOC_HFI_CORR_MAX);
	c->hfi_corr_on = (c->hfi_k_cross != 0.0f || c->hfi_offset != 0.0f) ? 1U : 0U;
	for (unsigned int k = 0; k < FOC_HFI_MAP_MAX; k++) {
		const struct foc_harm *m = &cfg->hfi_map[k];
		bool ok =
			m->n > 0U && m->n <= FOC_HARM_ORDER_MAX && isfinite(m->a) && isfinite(m->b);

		c->hfi_map[k] = ok ? (struct foc_harm){.n = m->n,
						       .a = foc_clampf(m->a, -FOC_HFI_CORR_MAX,
								       FOC_HFI_CORR_MAX),
						       .b = foc_clampf(m->b, -FOC_HFI_CORR_MAX,
								       FOC_HFI_CORR_MAX)}
				   : (struct foc_harm){0};
		if (c->hfi_map[k].n != 0U) {
			c->hfi_corr_on = 1U;
		}
	}
	/* Tabulated: the ISR interpolates instead of a sin/cos per order. */
	for (unsigned int k = 0; k <= FOC_HFI_TAB_N; k++) {
		float th = -FOC_PI_F + FOC_2PI_F * (float)k / (float)FOC_HFI_TAB_N;

		c->hfi_tab[k] = foc_harm_eval_n(c->hfi_map, FOC_HFI_MAP_MAX, th);
	}
}

/*
 * Offset of the HF axis from the rotor angle (foc_cycle_cfg.hfi_k_cross ...),
 * rad electrical, at the q current \p iq and the injection axis \p axis;
 * limited to +-FOC_HFI_CORR_MAX.
 */
static float hfi_corr(const struct foc_cycle *c, float iq, float axis)
{
	/* The map from its table (LOG.md, P4.4 timing): x in [0, N]. */
	float x = (foc_wrap_pi(axis) + FOC_PI_F) * ((float)FOC_HFI_TAB_N / FOC_2PI_F);
	unsigned int i = (unsigned int)foc_clampf(x, 0.0f, (float)FOC_HFI_TAB_N - 1.0f);
	float f = foc_clampf(x - (float)i, 0.0f, 1.0f);
	float m = c->hfi_tab[i] + f * (c->hfi_tab[i + 1U] - c->hfi_tab[i]);

	return foc_sanitizef(c->hfi_k_cross * iq + c->hfi_offset + m, FOC_HFI_CORR_MAX);
}

void foc_cycle_init(struct foc_cycle *c, const struct foc_cycle_cfg *cfg)
{
	float ts = pos_or_zero(cfg->ts);

	*c = (struct foc_cycle){0};
	c->ts = ts;
	c->w_max = pos_or_zero(cfg->w_max);
	/* Bad limits trip on every active cycle: OC via cfg_faults, OV at 0, UV at FLT_MAX. */
	c->i_trip = pos_or_zero(cfg->i_trip);
	c->cfg_faults = (c->i_trip > 0.0f) ? 0U : FOC_FAULT_OC;
	c->vbus_max = pos_or_zero(cfg->vbus_max);
	c->vbus_min = (cfg->vbus_min >= 0.0f && cfg->vbus_min <= FLT_MAX) ? cfg->vbus_min : FLT_MAX;

	foc_current_init(&c->cur, foc_gains_current(cfg->rs, cfg->ls, cfg->bw_current_hz), ts,
			 cfg->max_duty, cfg->t_adv);
	/* State clamps: twice the trip level, twice the highest bus voltage. */
	foc_obs_init(&c->obs, cfg->rs, cfg->ls, ts, cfg->bw_obs_hz,
		     foc_clampf(2.0f * c->i_trip, 0.0f, FLT_MAX),
		     foc_clampf(2.0f * c->vbus_max, 0.0f, FLT_MAX));
	foc_pll_init(&c->pll, foc_gains_pll(cfg->bw_pll_hz), ts, c->w_max, cfg->e_min);
	/* First-order low-pass, exact for a step held over one period; 0 Hz -> pass-through. */
	float bw = pos_or_zero(cfg->bw_omega_hz);

	c->k_omega = (bw > 0.0f) ? foc_clampf(1.0f - expf(-FOC_2PI_F * bw * ts), 0.0f, 1.0f) : 1.0f;
	c->avg_angle = fminf(pos_or_zero(cfg->omega_avg_angle), FOC_OMEGA_AVG_ANGLE_MAX);
	/* ts is finite and >= 0 (pos_or_zero); ts == 0 gives +Inf, clamped. */
	c->avg_n_max =
		foc_clampf(floorf(FOC_OMEGA_AVG_T_MAX / ts + 0.5f), 1.0f, (float)FOC_OMEGA_AVG_MAX);
	foc_duty_hist_init(&c->hist, cfg->delay);
	hfi_init(c, cfg);
	c->state = FOC_STATE_STOP;
}

/* NaN-aware: a NaN reading fails every comparison and so trips. */
static unsigned int check(const struct foc_cycle *c, struct foc_abc i, float vbus)
{
	unsigned int f = c->cfg_faults;

	if (!(fabsf(i.a) <= c->i_trip && fabsf(i.b) <= c->i_trip && fabsf(i.c) <= c->i_trip)) {
		f |= FOC_FAULT_OC;
	}
	if (!(vbus <= c->vbus_max)) {
		f |= FOC_FAULT_OV;
	}
	if (!(vbus >= c->vbus_min)) {
		f |= FOC_FAULT_UV;
	}
	return f;
}

static void reset(struct foc_cycle *c)
{
	foc_current_reset(&c->cur);
	foc_obs_reset(&c->obs);
	foc_pll_reset(&c->pll, 0.0f, 0.0f);
	foc_duty_hist_init(&c->hist, c->hist.delay);
	c->theta_f = 0.0f;
	c->omega_f = 0.0f;
	/* History not cleared (ISR time): entries beyond th_n read as 0. */
	c->th_k = 0U;
	c->th_n = 0U;
	c->th_rot = 0.0f;
	foc_hfi_reset(&c->hfi);
	c->hfi_req = 0U;
	c->hfi_run = 0U;
	c->hfi_level = 0.0f;
	c->hfi_s = 0.0f;
	c->hfi_w = 0.0f;
	c->hfi_eps = 0.0f;
	c->meas_id = 0U;
	c->meas_n = 0U;
	c->meas_sum = 0.0f;
	c->e_mag = 0.0f;
	c->turns = 0U;
	c->th_prev = c->pll.theta;
}

/*
 * Count the wraps of the PLL angle: a step of more than pi is a wrap, which
 * holds while |omega| ts < pi (w_max is far below). Both angles are wrapped,
 * so the step is within +-2 pi.
 */
static void count_turns(struct foc_cycle *c)
{
	float d = c->pll.theta - c->th_prev;

	if (d < -FOC_PI_F) {
		c->turns++;
	} else if (d > FOC_PI_F) {
		c->turns--;
	}
	c->th_prev = c->pll.theta;
}

#define TH_N (FOC_OMEGA_AVG_MAX + 2U)

/* History entry \p age cycles old (0: newest); 0 before the reset. */
static float th_at(const struct foc_cycle *c, unsigned int age)
{
	return (age < c->th_n) ? c->th_hist[(c->th_k + TH_N - age) % TH_N] : 0.0f;
}

/*
 * Mean PLL speed over the last avg_angle of rotation: the PLL angle advances
 * by omega * ts per cycle, so the mean over x cycles is the angle difference
 * over x * ts. x is fractional (interpolated) and from the filtered speed;
 * periodic angle wobble with period x * ts cancels exactly.
 */
static float omega_avg(struct foc_cycle *c)
{
	/* In the flip-free frame: theta - th_rot, within (-2 pi, pi]; differences are wrapped. */
	float th = c->pll.theta - c->th_rot;

	c->th_k = (c->th_k + 1U) % TH_N;
	c->th_hist[c->th_k] = th;
	if (c->th_n < TH_N) {
		c->th_n++;
	}
	if (c->avg_angle <= 0.0f) {
		return c->pll.omega;
	}

	/* Cycles per window; |omega_f| * ts == 0 gives +Inf, clamped. */
	float x = foc_clampf(c->avg_angle / (fabsf(c->omega_f) * c->ts), 1.0f, c->avg_n_max);
	unsigned int n = (unsigned int)x;
	float frac = x - (float)n;
	float a = th_at(c, n);
	float b = th_at(c, n + 1U);
	float th_old = a + frac * foc_wrap_pi(b - a);

	return foc_sanitizef(foc_wrap_pi(th - th_old) / (x * c->ts), c->w_max);
}

/* sin/cos of theta: the PLL's when its latest EMF step used this angle (RUN), else computed. */
static struct foc_sincos sincos_of(const struct foc_cycle *c, float theta)
{
	return (theta == c->pll.sc_theta) ? c->pll.sc : foc_sincos(theta);
}

/* Rotate a PI integrator pair by the angle with sine/cosine sc. */
static void rotate_integ(struct foc_current *cur, struct foc_sincos sc)
{
	float d = cur->d.integ;
	float q = cur->q.integ;

	foc_pi_reset(&cur->d, d * sc.cos - q * sc.sin);
	foc_pi_reset(&cur->q, d * sc.sin + q * sc.cos);
}

/* Follow the command; returns true if the PWM is to be on. */
static bool transition(struct foc_cycle *c, enum foc_state req)
{
	if (c->state == FOC_STATE_FAULT) {
		if (req != FOC_STATE_STOP) {
			return false;
		}
		c->faults = 0U;
		c->state = FOC_STATE_STOP;
		return false;
	}
	if (req == FOC_STATE_STOP || req == FOC_STATE_FAULT) {
		c->state = FOC_STATE_STOP;
		return false;
	}
	if (c->state == FOC_STATE_STOP) {
		reset(c);
	} else if (req == FOC_STATE_RUN && c->state != FOC_STATE_RUN) {
		/* Handover: keep the voltage vector, now in the PLL frame. */
		rotate_integ(&c->cur, foc_sincos(foc_wrap_pi(c->theta_f - c->pll.theta)));
	}
	c->state = req;
	return true;
}

static void fill_status(const struct foc_cycle *c, struct foc_status *st, float vbus)
{
	st->state = c->state;
	st->faults = c->faults;
	st->theta = c->pll.theta;
	st->turns = c->turns;
	st->omega = c->pll.omega;
	st->omega_f = c->omega_f;
	st->delta = foc_wrap_pi(c->theta_f - c->pll.theta);
	st->e_mag = c->e_mag;
	st->i = c->cur.i;
	st->v = c->cur.v;
	st->vbus = vbus;
	st->seq = c->seq;
	st->hf_meas = c->meas_id;
	st->hf_n = c->meas_n;
	st->hf_par =
		(c->meas_n > 0U) ? foc_sanitizef(c->meas_sum / (float)c->meas_n, FLT_MAX) : 0.0f;
	st->hf_w = c->hfi_w;
	st->hf_level = c->hfi_level;
	st->hf_eps = c->hfi_eps;
}

static bool is_hf_state(enum foc_state s)
{
	return s == FOC_STATE_HF_LOCK || s == FOC_STATE_POLARITY;
}

/* Turn the PLL angle (and everything kept in its frame) by pi. */
static void flip(struct foc_cycle *c)
{
	foc_pll_reset(&c->pll, c->pll.theta + FOC_PI_F, c->pll.omega);
	/* The speed-average history stays as it is: the frame turns with it. */
	c->th_rot = (c->th_rot == 0.0f) ? FOC_PI_F : 0.0f;
	/* Current-PI integrators by pi: the voltage vector stays put. */
	rotate_integ(&c->cur, (struct foc_sincos){.sin = 0.0f, .cos = -1.0f});
	c->theta_f = c->pll.theta;
	/* The jump by pi is a correction, not a turn. */
	c->th_prev = c->pll.theta;
}

/* Restart the HF measurement window on a new id; add this cycle's response. */
static void measure(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_hfi_split *r)
{
	if (cmd->hf_meas != c->meas_id) {
		c->meas_id = cmd->hf_meas;
		c->meas_n = 0U;
		c->meas_sum = 0.0f;
	}
	if (c->meas_id == 0U || r->hf_valid == 0U) {
		return;
	}

	/* Along the axis injected in that period, per volt of its amplitude. */
	float u = fabsf(c->hfi.h[0].u);
	float x = foc_park(r->hf, c->hfi.h[0].sc).d / u;

	if (u > 0.0f && isfinite(x)) {
		c->meas_sum += x;
		c->meas_n++;
	}
}

/* Speed part of the HF weight at the schedule speed w: 1 below w_lo, 0 above w_hi. */
static float hfi_speed_weight(const struct foc_cycle *c, float w)
{
	float span = c->hfi_w_hi - c->hfi_w_lo;
	float k = (span > 0.0f) ? (c->hfi_w_hi - w) / span : ((w < c->hfi_w_hi) ? 1.0f : 0.0f);

	return foc_clampf(k, 0.0f, 1.0f);
}

/* Towards target: up at once, down by at most step (towards the EMF only slowly). */
static float up_now_down_slow(float x, float target, float step)
{
	return (target >= x) ? target : foc_clampf(target, x - step, x);
}

/*
 * Schedule speed: |omega_f|, or less when the EMF estimate says so. When
 * the rotor stops from speed (a hand, a stall) |e| falls within the
 * observer's time constant, while omega_f still reports the old speed for
 * tens of milliseconds: without this the injection stays off while the
 * EMF is gone and the angle drifts (LOG.md, P2.3).
 */
static float hfi_sched_speed(const struct foc_cycle *c)
{
	float w = fabsf(c->omega_f);

	return (c->hfi_inv_psi > 0.0f) ? fminf(w, c->e_mag * c->hfi_inv_psi) : w;
}

/*
 * Injection level and the speed part of the HF weight for the next cycle;
 * \p entered: first cycle of RUN (start without fading). HF_LOCK and
 * POLARITY (\p hf): full injection, HF error only. Towards the injection
 * the schedule acts at once, towards the EMF it fades over hfi_t_fade.
 */
static void hfi_schedule(struct foc_cycle *c, bool run, bool hf, bool entered)
{
	if (hf) {
		c->hfi_req = 1U;
		c->hfi_level = 1.0f;
		c->hfi_s = 1.0f;
		return;
	}
	if (!run) {
		c->hfi_req = 0U;
		c->hfi_level = 0.0f;
		c->hfi_s = 0.0f;
		return;
	}

	float w = hfi_sched_speed(c);

	if (w < c->hfi_w_hi) {
		c->hfi_req = 1U;
	} else if (w > c->hfi_w_off) {
		c->hfi_req = 0U;
	}

	float lvl = (c->hfi_req != 0U) ? 1.0f : 0.0f;
	float s = hfi_speed_weight(c, w);

	if (entered) {
		c->hfi_level = lvl;
		c->hfi_s = s;
	} else {
		c->hfi_level = up_now_down_slow(c->hfi_level, lvl, c->hfi_k_fade);
		c->hfi_s = up_now_down_slow(c->hfi_s, s, c->hfi_k_fade);
	}
}

/*
 * The active-state part of foc_cycle_step() with HF injection configured.
 * In ALIGN and IF the level is 0: no injection, the split passes the
 * samples through and the PLL runs on the EMF only, as in the v1 path.
 * HF_LOCK and POLARITY run closed loop on the PLL angle like RUN, with
 * full injection and the HF error only.
 */
static struct foc_abc step_hfi(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc,
			       float vbus)
{
	bool run = (c->state == FOC_STATE_RUN);
	bool hf = is_hf_state(c->state);
	bool closed = run || hf;
	bool entered = closed && c->hfi_run == 0U;
	float w_f = foc_sanitizef(cmd->w_forced, c->w_max);

	if (cmd->flip != c->flip_seen) {
		c->flip_seen = cmd->flip;
		flip(c);
	}

	struct foc_hfi_split r = foc_hfi_split(&c->hfi, foc_clarke(i_abc));

	measure(c, cmd, &r);

	struct foc_ab v = foc_duty_to_ab(foc_duty_hist_applied(&c->hist), vbus);
	struct foc_ab u = foc_hfi_applied(&c->hfi);

	/* Observer on the fundamental: applied voltage minus the injection. */
	v.alpha -= u.alpha;
	v.beta -= u.beta;

	struct foc_ab e = foc_obs_step(&c->obs, r.fund, v, c->pll.omega);

	c->e_mag = foc_clampf(sqrtf(e.alpha * e.alpha + e.beta * e.beta), 0.0f, FLT_MAX);

	c->theta_f = foc_wrap_pi(c->theta_f + w_f * c->ts);
	c->hfi_w = 0.0f;
	if (closed || cmd->pll_hold == 0U) {
		float eps = 0.0f;

		if (r.hf_valid != 0U && closed) {
			eps = foc_hfi_error(&c->hfi, r.hf);
			/*
			 * Lock to the HF axis minus its known offset. eps == 0 is
			 * how foc_hfi_error() rejects a sample: leave it at 0.
			 */
			if (c->hfi_corr_on != 0U && eps != 0.0f) {
				float iq = foc_sanitizef(cmd->i_ref.q, c->i_trip);

				eps = foc_clampf(eps - hfi_corr(c, iq, foc_hfi_axis(&c->hfi)),
						 -1.0f, 1.0f);
			}
			c->hfi_eps = eps;
			c->hfi_w = fminf(c->hfi_s, c->hfi_level);
		}
		foc_pll_step_mix(&c->pll, e, eps, foc_hfi_axis(&c->hfi), c->hfi_w);
	} else {
		foc_pll_reset(&c->pll, c->theta_f, w_f);
	}
	count_turns(c);
	c->omega_f += c->k_omega * (omega_avg(c) - c->omega_f);
	hfi_schedule(c, run, hf, entered);
	c->hfi_run = closed ? 1U : 0U;

	if (closed) {
		c->theta_f = c->pll.theta;
	}
	float theta = closed ? c->pll.theta : c->theta_f;
	float omega = closed ? c->pll.omega : w_f;
	struct foc_dq ref = {
		.d = foc_sanitizef(cmd->i_ref.d, c->i_trip),
		.q = foc_sanitizef(cmd->i_ref.q, c->i_trip),
	};
	float vh = c->hfi_level * c->hfi_vh;
	float vmax = foc_svpwm_vmax(vbus, c->cur.max_duty) - vh;
	struct foc_ab vc =
		foc_current_step_sc(&c->cur, r.fund, vmax, theta, sincos_of(c, theta), omega, ref);
	/* Along the advanced d axis of the voltage written now. */
	struct foc_ab vi = foc_hfi_inject(&c->hfi, c->cur.theta_v, c->cur.sc_v, vh);
	struct foc_abc duty =
		foc_svpwm((struct foc_ab){.alpha = vc.alpha + vi.alpha, .beta = vc.beta + vi.beta},
			  vbus, c->cur.max_duty);

	foc_duty_hist_push(&c->hist, duty);
	return duty;
}

struct foc_abc foc_cycle_step(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc,
			      float vbus, struct foc_status *st)
{
	const struct foc_abc zero = {.a = 0.5f, .b = 0.5f, .c = 0.5f};
	enum foc_state req = ((unsigned int)cmd->state <= (unsigned int)FOC_STATE_FAULT)
				     ? cmd->state
				     : FOC_STATE_STOP;
	struct foc_abc duty = zero;
	bool was_stop = (c->state == FOC_STATE_STOP);

	c->seq++;
	if (transition(c, req)) {
		unsigned int f = check(c, i_abc, vbus) | c->ext;

		if (was_stop) {
			/* A flip count from an earlier run is no request. */
			c->flip_seen = cmd->flip;
		}
		if (is_hf_state(c->state) && c->hfi_on == 0U) {
			f |= FOC_FAULT_CFG;
		}

		c->ext = 0U;
		if (f != 0U) {
			c->faults |= f;
			c->state = FOC_STATE_FAULT;
		}
	} else {
		/* Trips while off are dropped: there is nothing to protect. */
		c->ext = 0U;
	}

	if (c->state == FOC_STATE_STOP || c->state == FOC_STATE_FAULT) {
		c->cur.i = (struct foc_dq){0};
		c->cur.v = (struct foc_dq){0};
		fill_status(c, st, vbus);
		return zero;
	}

	if (c->hfi_on != 0U) {
		duty = step_hfi(c, cmd, i_abc, vbus);
		fill_status(c, st, vbus);
		return duty;
	}

	float w_f = foc_sanitizef(cmd->w_forced, c->w_max);
	struct foc_ab i_ab = foc_clarke(i_abc);
	struct foc_ab v = foc_duty_to_ab(foc_duty_hist_applied(&c->hist), vbus);
	struct foc_ab e = foc_obs_step(&c->obs, i_ab, v, c->pll.omega);

	c->e_mag = foc_clampf(sqrtf(e.alpha * e.alpha + e.beta * e.beta), 0.0f, FLT_MAX);

	c->theta_f = foc_wrap_pi(c->theta_f + w_f * c->ts);
	if (c->state == FOC_STATE_RUN || cmd->pll_hold == 0U) {
		foc_pll_step(&c->pll, e);
	} else {
		foc_pll_reset(&c->pll, c->theta_f, w_f);
	}
	count_turns(c);
	/* omega_avg() is finite and clamped, so omega_f stays within +-w_max. */
	c->omega_f += c->k_omega * (omega_avg(c) - c->omega_f);

	bool run = (c->state == FOC_STATE_RUN);

	if (run) {
		/* Keeps delta at 0 and a later forced angle continuous. */
		c->theta_f = c->pll.theta;
	}
	float theta = run ? c->pll.theta : c->theta_f;
	float omega = run ? c->pll.omega : w_f;
	struct foc_dq ref = {
		.d = foc_sanitizef(cmd->i_ref.d, c->i_trip),
		.q = foc_sanitizef(cmd->i_ref.q, c->i_trip),
	};

	struct foc_ab vc = foc_current_step_sc(&c->cur, i_ab, foc_svpwm_vmax(vbus, c->cur.max_duty),
					       theta, sincos_of(c, theta), omega, ref);

	duty = foc_svpwm(vc, vbus, c->cur.max_duty);
	foc_duty_hist_push(&c->hist, duty);
	fill_status(c, st, vbus);
	return duty;
}
