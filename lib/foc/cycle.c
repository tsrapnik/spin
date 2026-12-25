/*
 * SPDX-License-Identifier: MIT
 *
 * Per-PWM-cycle controller (ISR side), see struct foc_cycle in pmsm/foc.h.
 */

#include <stdbool.h>
#include <stddef.h>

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
	/* One PWM period of injection per response (the split cycle's ts spans div of them). */
	float t_pwm = c->ts / (float)c->div;
	float di_min = (ls > 0.0f) ? 0.25f * t_pwm / (ls * (1.0f + fabsf(cfg->hfi_ks))) : 0.0f;

	foc_hfi_init(&c->hfi, cfg->hfi_ks, cfg->delay, foc_sanitizef(di_min, FLT_MAX));
	c->hfi_on = (vh > 0.0f && c->hfi.k_eps != 0.0f) ? 1U : 0U;
	c->hfi_vh = vh;
	c->hfi_w_lo = pos_or_zero(cfg->hfi_w_lo);
	c->hfi_w_hi = fmaxf(pos_or_zero(cfg->hfi_w_hi), c->hfi_w_lo);
	c->hfi_w_off = fmaxf(pos_or_zero(cfg->hfi_w_off), c->hfi_w_hi);

	float span = c->hfi_w_hi - c->hfi_w_lo;

	c->hfi_inv_span = (span > 0.0f) ? pos_or_zero(1.0f / span) : 0.0f;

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
	c->div = (cfg->div < 1U) ? 1U : ((cfg->div > FOC_DIV_MAX) ? FOC_DIV_MAX : cfg->div);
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
	/* The ring is not cleared (ISR time): foc_speed_step() ignores entries before th_base. */
	__atomic_store_n(&c->th_base, c->th_cnt, __ATOMIC_RELEASE);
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

/*
 * Push the PLL angle (flip-free frame, within (-2 pi, pi]) for
 * foc_speed_step(), which averages it in the thread: entry, then the count
 * (store-release), so a reader that sees the count sees the entry.
 */
static void push_angle(struct foc_cycle *c)
{
	uint32_t n = c->th_cnt;

	c->th_hist[n & (FOC_SPEED_RING - 1U)] = c->pll.theta - c->th_rot;
	__atomic_store_n(&c->th_cnt, n + 1U, __ATOMIC_RELEASE);
}

/* |e| from the PLL's latest EMF step (same expression), NaN -> 0. */
static float emf_mag(const struct foc_pll *p)
{
	return foc_clampf(p->e_mag, 0.0f, FLT_MAX);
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
	/* 0 in the closed loop, where theta_f follows the PLL. */
	st->delta = (c->theta_f == c->pll.theta) ? 0.0f : foc_wrap_pi(c->theta_f - c->pll.theta);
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

/*
 * HF response of one step in the frame of its injection axis: d along, q
 * across; u the amplitude (sign ignored), axis the injection axis.
 */
struct hf_in {
	unsigned char valid;
	struct foc_dq d;
	float u;
	float axis;
};

/* Restart the HF measurement window on a new id; add this step's response. */
static void measure(struct foc_cycle *c, const struct foc_cmd *cmd, const struct hf_in *hf)
{
	if (cmd->hf_meas != c->meas_id) {
		c->meas_id = cmd->hf_meas;
		c->meas_n = 0U;
		c->meas_sum = 0.0f;
	}
	if (c->meas_id == 0U || hf->valid == 0U) {
		return;
	}

	/* Along the axis injected in that period, per volt of its amplitude. */
	float u = fabsf(hf->u);
	float x = hf->d.d / u;

	if (u > 0.0f && isfinite(x)) {
		c->meas_sum += x;
		c->meas_n++;
	}
}

/* Speed part of the HF weight at the schedule speed w: 1 below w_lo, 0 above w_hi. */
static float hfi_speed_weight(const struct foc_cycle *c, float w)
{
	float k = (c->hfi_inv_span > 0.0f) ? (c->hfi_w_hi - w) * c->hfi_inv_span
					   : ((w < c->hfi_w_hi) ? 1.0f : 0.0f);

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
 * Observer, PLL, turns, speed-average ring and injection schedule of an
 * active step with HF injection configured, on the fundamental current
 * \p fund, the fundamental voltage \p v of the period(s) that ended at it,
 * and the HF response \p hf. In ALIGN and IF the level is 0: no injection,
 * and the PLL runs on the EMF only, as in the v1 path. HF_LOCK and POLARITY
 * run closed loop on the PLL angle like RUN, with full injection and the
 * HF error only.
 */
static void track_hfi(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_ab fund,
		      struct foc_ab v, const struct hf_in *hf, float w_f)
{
	bool run = (c->state == FOC_STATE_RUN);
	bool hf_st = is_hf_state(c->state);
	bool closed = run || hf_st;
	bool entered = closed && c->hfi_run == 0U;
	struct foc_ab e = foc_obs_step(&c->obs, fund, v, c->pll.omega);

	c->theta_f = foc_wrap_pi(c->theta_f + w_f * c->ts);
	c->hfi_w = 0.0f;
	if (closed || cmd->pll_hold == 0U) {
		float eps = 0.0f;

		if (hf->valid != 0U && closed) {
			eps = foc_hfi_eps(&c->hfi, hf->d, hf->u);
			/*
			 * Lock to the HF axis minus its known offset. eps == 0 is
			 * how foc_hfi_eps() rejects a sample: leave it at 0.
			 */
			if (c->hfi_corr_on != 0U && eps != 0.0f) {
				float iq = foc_sanitizef(cmd->i_ref.q, c->i_trip);

				eps = foc_clampf(eps - hfi_corr(c, iq, hf->axis), -1.0f, 1.0f);
			}
			c->hfi_eps = eps;
			c->hfi_w = fminf(c->hfi_s, c->hfi_level);
		}
		foc_pll_step_mix(&c->pll, e, eps, hf->axis, c->hfi_w);
		c->e_mag = emf_mag(&c->pll);
	} else {
		foc_pll_reset(&c->pll, c->theta_f, w_f);
		c->e_mag = foc_clampf(sqrtf(e.alpha * e.alpha + e.beta * e.beta), 0.0f, FLT_MAX);
	}
	count_turns(c);
	push_angle(c);
	hfi_schedule(c, run, hf_st, entered);
	c->hfi_run = closed ? 1U : 0U;

	if (closed) {
		c->theta_f = c->pll.theta;
	}
}

/*
 * Observer, PLL, turns and speed-average ring of an active step without HF
 * injection, on the current \p i and the voltage \p v of the period(s) that
 * ended at it.
 */
static void track_emf(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_ab i,
		      struct foc_ab v, float w_f)
{
	struct foc_ab e = foc_obs_step(&c->obs, i, v, c->pll.omega);

	c->theta_f = foc_wrap_pi(c->theta_f + w_f * c->ts);
	if (c->state == FOC_STATE_RUN || cmd->pll_hold == 0U) {
		foc_pll_step(&c->pll, e);
		c->e_mag = emf_mag(&c->pll);
	} else {
		foc_pll_reset(&c->pll, c->theta_f, w_f);
		c->e_mag = foc_clampf(sqrtf(e.alpha * e.alpha + e.beta * e.beta), 0.0f, FLT_MAX);
	}
	count_turns(c);
	push_angle(c);

	if (c->state == FOC_STATE_RUN) {
		/* Keeps delta at 0 and a later forced angle continuous. */
		c->theta_f = c->pll.theta;
	}
}

/* Closed loop on the PLL angle: RUN, and with injection HF_LOCK and POLARITY. */
static bool closed_loop(const struct foc_cycle *c)
{
	return c->state == FOC_STATE_RUN || (c->hfi_on != 0U && is_hf_state(c->state));
}

static struct foc_dq clamp_ref(const struct foc_cycle *c, const struct foc_cmd *cmd)
{
	return (struct foc_dq){
		.d = foc_sanitizef(cmd->i_ref.d, c->i_trip),
		.q = foc_sanitizef(cmd->i_ref.q, c->i_trip),
	};
}

static void check_flip(struct foc_cycle *c, const struct foc_cmd *cmd)
{
	if (cmd->flip != c->flip_seen) {
		c->flip_seen = cmd->flip;
		flip(c);
	}
}

/*
 * Record for the thread (struct foc_rec), per cycle: sample \p i with
 * the duty of the period that ended at it and the angle and use of the
 * period it starts. A request is taken only at a sample (k = 0).
 */
static void rec_cycle(struct foc_cycle *c, struct foc_abc i, struct foc_abc applied, float theta,
		      unsigned char use, float vbus)
{
	struct foc_rec *r = &c->rec;
	unsigned int k = r->k;
	uint32_t req = __atomic_load_n(&r->req, __ATOMIC_ACQUIRE);

	if (k == 0U && req == r->done) {
		return;
	}
	if (k > FOC_REC_N) {
		k = 0U;
	}
	r->i[k] = foc_clarke(i);
	if (k > 0U) {
		r->duty[k - 1U] = applied;
	}
	if (k < FOC_REC_N) {
		r->theta[k] = theta;
		r->use[k] = use;
		r->k = k + 1U;
		return;
	}
	r->vbus = vbus;
	r->k = 0U;
	__atomic_store_n(&r->done, req, __ATOMIC_RELEASE);
}

/* Equations of the voltage balance that hold in this step (struct foc_rec). */
static unsigned char rec_use(const struct foc_cycle *c)
{
	unsigned char u = (c->state == FOC_STATE_RUN) ? FOC_RESIST_Q : 0U;

	if (c->hfi_on != 0U && c->hfi_w >= 1.0f) {
		u |= FOC_RESIST_D;
	}
	return u;
}

/* The active-state part of foc_cycle_step() with HF injection configured. */
static struct foc_abc step_hfi(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc,
			       float vbus)
{
	float w_f = foc_sanitizef(cmd->w_forced, c->w_max);

	check_flip(c, cmd);

	struct foc_hfi_split r = foc_hfi_split(&c->hfi, foc_clarke(i_abc));
	const struct foc_hfi_entry *he = foc_hfi_cur(&c->hfi);
	struct hf_in hf = {
		.valid = r.hf_valid,
		.d = foc_park(r.hf, he->sc),
		.u = he->u,
		.axis = he->theta,
	};

	measure(c, cmd, &hf);

	struct foc_abc applied = foc_duty_hist_applied(&c->hist);
	struct foc_ab v = foc_duty_to_ab(applied, vbus);
	struct foc_ab u = foc_hfi_applied(&c->hfi);

	/* Observer on the fundamental: applied voltage minus the injection. */
	v.alpha -= u.alpha;
	v.beta -= u.beta;
	track_hfi(c, cmd, r.fund, v, &hf, w_f);

	bool closed = closed_loop(c);
	float theta = closed ? c->pll.theta : c->theta_f;
	float omega = closed ? c->pll.omega : w_f;
	float vh = c->hfi_level * c->hfi_vh;
	float vmax = foc_svpwm_vmax(vbus, c->cur.max_duty) - vh;
	struct foc_ab vc = foc_current_step_sc(&c->cur, r.fund, vmax, theta, sincos_of(c, theta),
					       omega, clamp_ref(c, cmd));

	rec_cycle(c, i_abc, applied, theta, rec_use(c), vbus);
	/* Along the advanced d axis of the voltage written now. */
	struct foc_ab vi = foc_hfi_inject(&c->hfi, c->cur.theta_v, c->cur.sc_v, vh);
	struct foc_abc duty =
		foc_svpwm((struct foc_ab){.alpha = vc.alpha + vi.alpha, .beta = vc.beta + vi.beta},
			  vbus, c->cur.max_duty);

	foc_duty_hist_push(&c->hist, duty);
	return duty;
}

/*
 * Fault checks, state transition and the fault bits; returns true if the
 * controller is active after it. \p ext_win: fault bits of the split
 * cycle's fast path (0 in foc_cycle_step()), which count only while the
 * controller was active.
 */
static bool enter(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc, float vbus,
		  unsigned int ext_win)
{
	enum foc_state req = ((unsigned int)cmd->state <= (unsigned int)FOC_STATE_FAULT)
				     ? cmd->state
				     : FOC_STATE_STOP;
	bool was_stop = (c->state == FOC_STATE_STOP);

	c->seq++;
	c->omega_f = foc_sanitizef(cmd->omega_f, c->w_max);
	if (transition(c, req)) {
		unsigned int f = check(c, i_abc, vbus) | c->ext | (was_stop ? 0U : ext_win);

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
		return false;
	}
	return true;
}

struct foc_abc foc_cycle_step(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc,
			      float vbus, struct foc_status *st)
{
	const struct foc_abc zero = {.a = 0.5f, .b = 0.5f, .c = 0.5f};
	struct foc_abc duty;

	if (!enter(c, cmd, i_abc, vbus, 0U)) {
		/* A record needs consecutive active samples. */
		c->rec.k = 0U;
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
	struct foc_abc applied = foc_duty_hist_applied(&c->hist);

	track_emf(c, cmd, i_ab, foc_duty_to_ab(applied, vbus), w_f);

	bool run = (c->state == FOC_STATE_RUN);
	float theta = run ? c->pll.theta : c->theta_f;
	float omega = run ? c->pll.omega : w_f;
	struct foc_ab vc =
		foc_current_step_sc(&c->cur, i_ab, foc_svpwm_vmax(vbus, c->cur.max_duty), theta,
				    sincos_of(c, theta), omega, clamp_ref(c, cmd));

	rec_cycle(c, i_abc, applied, theta, run ? FOC_RESIST_Q : 0U, vbus);

	duty = foc_svpwm(vc, vbus, c->cur.max_duty);
	foc_duty_hist_push(&c->hist, duty);
	fill_status(c, st, vbus);
	return duty;
}

/* ---- Split cycle ---- */

/* Left out with FOC_NO_SPLIT (CONFIG_PMSM_FOC_SPLIT=n): no SRAM for unused code. */
#if !defined(FOC_NO_SPLIT)

/* The deferred split's fast and slow paths: not with FOC_NO_DEFERRED. */
#if !defined(FOC_NO_DEFERRED)

/* NaN-aware, as check(). */
static unsigned int fast_check(const struct foc_fast *f, struct foc_abc i, float vbus)
{
	unsigned int b = f->cfg_faults;

	if (!(fabsf(i.a) <= f->i_trip && fabsf(i.b) <= f->i_trip && fabsf(i.c) <= f->i_trip)) {
		b |= FOC_FAULT_OC;
	}
	if (!(vbus <= f->vbus_max)) {
		b |= FOC_FAULT_OV;
	}
	if (!(vbus >= f->vbus_min)) {
		b |= FOC_FAULT_UV;
	}
	return b;
}

void foc_fast_init(struct foc_fast *f, const struct foc_cycle *c)
{
	const struct foc_duty_q16 half = {32768U, 32768U, 32768U};

	*f = (struct foc_fast){0};
	f->i_trip = c->i_trip;
	f->vbus_min = c->vbus_min;
	f->vbus_max = c->vbus_max;
	f->cfg_faults = c->cfg_faults;
	f->n = c->div;
	f->delay = c->hist.delay;
	/* The first call starts a window. */
	f->k = f->n;
	f->pair.d[0] = half;
	f->pair.d[1] = half;
}

/* Window end: take \p p if newer, count a late window, acknowledge the faults. */
static void fast_end(struct foc_fast *f, const struct foc_pair *p, unsigned int n, float vbus)
{
	f->win.seq++;
	f->win.n = n;
	f->win.vbus = vbus;

	bool fresh = p != NULL && p->seq != f->pair.seq;
	bool in_time = fresh && p->win + 1U == f->win.seq;

	if (fresh) {
		f->pair = *p;
	}
	if (in_time) {
		f->late_run = 0U;
	} else if (f->pair.seq != 0U) {
		/* Counted from the first pair on: before it there is no slow step yet. */
		f->late++;
		f->late_run++;
	}
	if (f->late_run >= FOC_LATE_MAX && f->pair.on != 0U) {
		if (f->faults == 0U) {
			f->trip_win = f->win.seq;
		}
		f->faults |= FOC_FAULT_LATE;
	}
	/* Acknowledged: the pair answers a window that reported the faults. */
	if (f->faults != 0U && (int32_t)(f->pair.win - f->trip_win) >= 0) {
		f->faults = 0U;
	}
	f->win.faults = f->faults;
}

/* The write of this period: the duty of the next set, and its tag. */
static void fast_write(struct foc_fast *f, unsigned int last, struct foc_fast_out *o)
{
	unsigned char set = f->set & 1U;

	o->on = (f->pair.on != 0U && f->faults == 0U) ? 1U : 0U;
	if (o->on != 0U) {
		o->duty = f->pair.d[set];
	}
	for (unsigned int k = 0U; k < FOC_DUTY_DELAY_MAX; k++) {
		f->wr[k] = f->wr[k + 1U];
	}
	f->wr[last] = (struct foc_tag){.pair = f->pair.seq, .set = set, .on = o->on};
	f->set = set ^ 1U;
}

struct foc_fast_out foc_cycle_fast(struct foc_fast *f, const struct foc_pair *p, struct foc_abc i,
				   float vbus)
{
	struct foc_fast_out o = {.duty = {32768U, 32768U, 32768U}};
	/* Clamped again so the indices are provably in range. */
	unsigned int n = (f->n >= 1U && f->n <= FOC_DIV_MAX) ? f->n : 1U;
	unsigned int last = (f->delay < FOC_DUTY_DELAY_MAX) ? f->delay : FOC_DUTY_DELAY_MAX;

	if (f->k >= n) {
		/* New window: the last sample of the previous one goes first. */
		f->win.i[0] = f->win.i[n];
		f->win.tag[0] = f->win.tag[n];
		f->k = 0U;
	}
	f->k++;
	f->win.i[f->k] = i;
	f->win.tag[f->k] = f->wr[0];

	if (f->pair.on != 0U) {
		unsigned int b = fast_check(f, i, vbus) | f->ext;

		if (b != 0U && f->faults == 0U) {
			f->trip_win = f->win.seq + 1U;
		}
		f->faults |= b;
	}
	f->ext = 0U;

	if (f->k >= n) {
		fast_end(f, p, n, vbus);
		o.done = 1U;
	}
	fast_write(f, last, &o);
	return o;
}

#endif /* !FOC_NO_DEFERRED */

/* The pair that drove a period, or NULL (outputs off, or no longer known). */
static const struct foc_pair_meta *meta_of(const struct foc_cycle *c, struct foc_tag t)
{
	const struct foc_pair_meta *m = &c->pm[t.pair % FOC_PAIR_HIST];

	return (t.on != 0U && t.pair != 0U && m->seq == t.pair) ? m : NULL;
}

/* Signed injection amplitude of the period with tag \p t (0 if unknown). */
static float tag_u(const struct foc_pair_meta *m, struct foc_tag t)
{
	if (m == NULL) {
		return 0.0f;
	}
	return ((t.set & 1U) != 0U) ? -m->u : m->u;
}

/* What the slow step takes from a window. */
struct win_in {
	struct foc_ab fund; /* Fundamental current at the window's end. */
	struct foc_ab v;    /* Mean fundamental voltage over its periods. */
	struct hf_in hf;    /* HF response summed over its periods (and amplitude summed). */
};

static struct win_in window(const struct foc_cycle *c, const struct foc_win *w, unsigned int n)
{
	struct foc_abc dsum = {0.0f, 0.0f, 0.0f};
	struct foc_ab usum = {0.0f, 0.0f};
	struct foc_dq hsum = {0.0f, 0.0f};
	float asum = 0.0f;
	unsigned int nh = 0U;
	float axis = 0.0f;
	struct foc_ab ip = foc_clarke(w->i[0]);
	struct foc_ab i2 = ip;
	float u_last = tag_u(meta_of(c, w->tag[0]), w->tag[0]);
	float u_prev = 0.0f;

	for (unsigned int k = 1U; k <= n; k++) {
		struct foc_ab ik = foc_clarke(w->i[k]);
		struct foc_tag t = w->tag[k];
		const struct foc_pair_meta *m = meta_of(c, t);
		float u = tag_u(m, t);

		if (m != NULL) {
			struct foc_abc d = m->d[t.set & 1U];

			dsum.a += d.a;
			dsum.b += d.b;
			dsum.c += d.c;
			usum.alpha += u * m->sc.cos;
			usum.beta += u * m->sc.sin;
			if (u != 0.0f) {
				/* The response to this period, demodulated in its own axis. */
				float sg = (u > 0.0f) ? 1.0f : -1.0f;
				struct foc_ab di = {sg * (ik.alpha - ip.alpha),
						    sg * (ik.beta - ip.beta)};
				struct foc_dq x = foc_park(di, m->sc);

				hsum.d += x.d;
				hsum.q += x.q;
				asum += fabsf(u);
				nh++;
				axis = m->axis;
			}
		} else {
			/* Outputs off: no voltage (as the duty history holds after a reset). */
			dsum.a += 0.5f;
			dsum.b += 0.5f;
			dsum.c += 0.5f;
		}
		u_prev = u_last;
		u_last = u;
		i2 = ip;
		ip = ik;
	}

	float inv_n = 1.0f / (float)n;
	struct win_in r = {.fund = ip};
	struct foc_ab vd = foc_duty_to_ab(
		(struct foc_abc){.a = dsum.a * inv_n, .b = dsum.b * inv_n, .c = dsum.c * inv_n},
		w->vbus);

	/* While injecting, the mean of the last two samples cancels the square wave. */
	if (u_last != 0.0f || u_prev != 0.0f) {
		r.fund.alpha = 0.5f * (ip.alpha + i2.alpha);
		r.fund.beta = 0.5f * (ip.beta + i2.beta);
	}
	r.v.alpha = vd.alpha - usum.alpha * inv_n;
	r.v.beta = vd.beta - usum.beta * inv_n;
	/* Sums, not means: the error and the measurement only use ratios. */
	if (nh > 0U) {
		r.hf = (struct hf_in){.valid = 1U, .d = hsum, .u = asum, .axis = axis};
	}
	return r;
}

static void slow_body(struct foc_cycle *c, const struct foc_cmd *cmd, const struct win_in *in,
		      float vbus, struct foc_status *st, struct foc_pair *p);

/*
 * Record for the thread (struct foc_rec), split cycle: the last FOC_REC_N
 * periods of window \p w, after the step (the PLL at the window's end).
 */
static void rec_win(struct foc_cycle *c, const struct foc_win *w, unsigned int n)
{
	struct foc_rec *r = &c->rec;
	uint32_t req = __atomic_load_n(&r->req, __ATOMIC_ACQUIRE);

	if (req == r->done || n < FOC_REC_N) {
		return;
	}

	unsigned int s0 = n - FOC_REC_N;
	float dth = c->pll.omega * (c->ts / (float)c->div);
	unsigned char use = rec_use(c);

	for (unsigned int k = 0U; k <= FOC_REC_N; k++) {
		r->i[k] = foc_clarke(w->i[s0 + k]);
	}
	for (unsigned int k = 0U; k < FOC_REC_N; k++) {
		struct foc_tag t = w->tag[s0 + k + 1U];
		const struct foc_pair_meta *m = meta_of(c, t);

		r->theta[k] = foc_wrap_pi(c->pll.theta - dth * (float)(n - s0 - k));
		if (m != NULL) {
			r->duty[k] = m->d[t.set & 1U];
			r->use[k] = use;
		} else {
			r->duty[k] = (struct foc_abc){.a = 0.5f, .b = 0.5f, .c = 0.5f};
			r->use[k] = 0U;
		}
	}
	r->vbus = w->vbus;
	__atomic_store_n(&r->done, req, __ATOMIC_RELEASE);
}

/* The deferred split's fast and slow paths: not with FOC_NO_DEFERRED. */
#if !defined(FOC_NO_DEFERRED)

void foc_cycle_slow(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_win *w,
		    struct foc_status *st, struct foc_pair *p)
{
	const struct foc_duty_q16 half = {32768U, 32768U, 32768U};
	unsigned int n = (w->n >= 1U && w->n <= FOC_DIV_MAX) ? w->n : 1U;
	float vbus = w->vbus;

	/* Field by field: a compound literal becomes a memset call. */
	p->d[0] = half;
	p->d[1] = half;
	p->win = w->seq;
	p->on = 0U;
	if (!enter(c, cmd, w->i[n], vbus, w->faults)) {
		p->seq = c->seq;
		fill_status(c, st, vbus);
		return;
	}
	p->seq = c->seq;

	struct win_in in = window(c, w, n);

	slow_body(c, cmd, &in, vbus, st, p);
	rec_win(c, w, n);
}

#endif /* !FOC_NO_DEFERRED */

/* After enter(): estimation, current loop, both sets of the pair, status. */
static void slow_body(struct foc_cycle *c, const struct foc_cmd *cmd, const struct win_in *in,
		      float vbus, struct foc_status *st, struct foc_pair *p)
{
	float w_f = foc_sanitizef(cmd->w_forced, c->w_max);
	struct foc_pair_meta *m = &c->pm[c->seq % FOC_PAIR_HIST];
	float vmax = foc_svpwm_vmax(vbus, c->cur.max_duty);
	float vh = 0.0f;
	bool closed;

	if (c->hfi_on != 0U) {
		check_flip(c, cmd);
		measure(c, cmd, &in->hf);
		track_hfi(c, cmd, in->fund, in->v, &in->hf, w_f);
		closed = closed_loop(c);
		vh = c->hfi_level * c->hfi_vh;
	} else {
		track_emf(c, cmd, in->fund, in->v, w_f);
		closed = (c->state == FOC_STATE_RUN);
	}

	float theta = closed ? c->pll.theta : c->theta_f;
	float omega = closed ? c->pll.omega : w_f;
	struct foc_ab vc = foc_current_step_sc(&c->cur, in->fund, vmax - vh, theta,
					       sincos_of(c, theta), omega, clamp_ref(c, cmd));
	/* Along the advanced d axis of the voltage written from the next window on. */
	struct foc_ab vi = {vh * c->cur.sc_v.cos, vh * c->cur.sc_v.sin};

	m->seq = c->seq;
	m->d[0] = foc_svpwm((struct foc_ab){vc.alpha + vi.alpha, vc.beta + vi.beta}, vbus,
			    c->cur.max_duty);
	m->d[1] = foc_svpwm((struct foc_ab){vc.alpha - vi.alpha, vc.beta - vi.beta}, vbus,
			    c->cur.max_duty);
	m->u = vh;
	m->axis = foc_wrap_pi(c->cur.theta_v);
	m->sc = c->cur.sc_v;
	p->d[0] = foc_duty_q16(m->d[0]);
	p->d[1] = foc_duty_q16(m->d[1]);
	p->on = 1U;
	fill_status(c, st, vbus);
}

/*
 * Window callback: the tag of sample k of this window (k = -1: the previous
 * window's last), after enter() (c->seq is this step's pair, Q_w). The
 * driver writes Q_(w-2) in periods 0..n-2 of window w and Q_(w-1) in its
 * last one (it takes a pair at the window's end, before the write); sample k
 * shows the write of period k - lag, and the sets alternate every period.
 */
static struct foc_tag tag_win(const struct foc_cycle *c, int k, unsigned int n, unsigned int lag,
			      unsigned int set0)
{
	int g = k - (int)lag;
	/* Before the wrap: with n odd, the set parity runs across windows. */
	unsigned int set = (set0 ^ (unsigned int)g) & 1U;
	uint32_t s = c->seq;

	while (g < 0) {
		g += (int)n;
		s--;
	}
	s -= ((unsigned int)g == n - 1U) ? 1U : 2U;

	const struct foc_pair_meta *m = &c->pm[s % FOC_PAIR_HIST];
	bool on = s != 0U && m->seq == s;

	return (struct foc_tag){.pair = s, .set = (unsigned char)set, .on = on ? 1U : 0U};
}

void foc_cycle_win(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_abc *i,
		   unsigned int n, unsigned int set0, float vbus, struct foc_status *st,
		   struct foc_pair *p)
{
	const struct foc_duty_q16 half = {32768U, 32768U, 32768U};

	p->d[0] = half;
	p->d[1] = half;
	p->on = 0U;
	if (n == 0U || n != c->div) {
		/* Not the divider the driver was set up with: the pipeline is unknown. */
		foc_cycle_trip(c, FOC_FAULT_CFG);
		n = 0U;
	}

	/* As at f_PWM / n: the currents of every period (NaN-aware), the bus voltage once. */
	unsigned int f = 0U;
	float lim = c->i_trip;

	for (unsigned int k = 0U; k < n; k++) {
		if (!(fabsf(i[k].a) <= lim && fabsf(i[k].b) <= lim && fabsf(i[k].c) <= lim)) {
			f |= FOC_FAULT_OC;
		}
	}

	struct foc_abc last = (n > 0U) ? i[n - 1U] : c->w_prev;
	bool on = enter(c, cmd, last, vbus, f);

	p->seq = c->seq;
	p->win = c->seq;
	if (on) {
		struct foc_win w;
		unsigned int lag = c->hist.delay + 1U;

		w.i[0] = c->w_prev;
		w.tag[0] = tag_win(c, -1, n, lag, set0);
		for (unsigned int k = 0U; k < n; k++) {
			w.i[k + 1U] = i[k];
			w.tag[k + 1U] = tag_win(c, (int)k, n, lag, set0);
		}
		w.n = n;
		w.vbus = vbus;

		struct win_in in = window(c, &w, n);

		slow_body(c, cmd, &in, vbus, st, p);
		rec_win(c, &w, n);
	} else {
		fill_status(c, st, vbus);
	}
	c->w_prev = last;
}

#endif /* !FOC_NO_SPLIT */
