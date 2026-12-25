/*
 * SPDX-License-Identifier: MIT
 *
 * Per-PWM-cycle controller (ISR side), see struct foc_cycle in
 * pmsm/foc_fixed.h. Same structure and rules as lib/foc/cycle.c; the
 * comments there explain the control, the ones here the number formats.
 */

#include <stdbool.h>
#include <stddef.h>

#include <pmsm/foc_fixed.h>

#define HALF 0x80000000U

static foc_q pos_or_zero(foc_q x)
{
	return (x > 0) ? x : 0;
}

static foc_q map_eval(const struct foc_harm *h, foc_ang th)
{
	foc_q sum = 0;

	for (unsigned int k = 0; k < FOC_HFI_MAP_MAX; k++) {
		if (h[k].n == 0U) {
			continue;
		}

		struct foc_q_sincos sc = foc_q_sincos(th * h[k].n);

		sum = foc_q_add(sum,
				foc_q_add(foc_q_mul(h[k].a, sc.cos), foc_q_mul(h[k].b, sc.sin)));
	}
	return sum;
}

static void hfi_init(struct foc_cycle *c, const struct foc_cycle_cfg *cfg)
{
	foc_q vh = pos_or_zero(cfg->hfi_vh);
	foc_q ls = pos_or_zero(cfg->ls);
	/* Along-axis response per volt at 90 deg error is ts / L_q; accept from a quarter of it. */
	int64_t den =
		((int64_t)ls * foc_q_add(FOC_Q_ONE, foc_q_abs(cfg->hfi_ks))) >> (FOC_Q_FRAC - 2);
	/* One PWM period of injection per response (the split cycle's ts spans div of them). */
	struct foc_q_gain di_min =
		(den > 0) ? foc_q_gain_ratio(c->ts, den * (int64_t)c->div) : FOC_Q_GAIN_ZERO;

	foc_hfi_init(&c->hfi, cfg->hfi_ks, cfg->delay, di_min);
	c->hfi_on = (vh > 0 && c->hfi.k_eps.m != 0) ? 1U : 0U;
	c->hfi_vh = vh;
	c->hfi_w_lo = pos_or_zero(cfg->hfi_w_lo);
	c->hfi_w_hi = foc_q_max(pos_or_zero(cfg->hfi_w_hi), c->hfi_w_lo);
	c->hfi_w_off = foc_q_max(pos_or_zero(cfg->hfi_w_off), c->hfi_w_hi);

	foc_q span = c->hfi_w_hi - c->hfi_w_lo;

	c->hfi_k_span = (span > 0) ? foc_q_gain_ratio(FOC_Q_ONE, span) : FOC_Q_GAIN_ZERO;
	c->hfi_k_fade = (cfg->hfi_fade_cycles > 1U)
				? (foc_q)(((uint32_t)FOC_Q_ONE + cfg->hfi_fade_cycles / 2U) /
					  cfg->hfi_fade_cycles)
				: FOC_Q_ONE;
	c->hfi_inv_psi =
		(cfg->hfi_psi > 0) ? foc_q_gain_ratio(FOC_Q_ONE, cfg->hfi_psi) : FOC_Q_GAIN_ZERO;

	c->hfi_k_cross = cfg->hfi_k_cross;
	c->hfi_offset = foc_q_clamp(foc_ang_to_rad(cfg->hfi_offset), -FOC_HFI_CORR_MAX_Q,
				    FOC_HFI_CORR_MAX_Q);
	c->hfi_corr_on = (c->hfi_k_cross != 0 || c->hfi_offset != 0) ? 1U : 0U;

	struct foc_harm map[FOC_HFI_MAP_MAX];

	for (unsigned int k = 0; k < FOC_HFI_MAP_MAX; k++) {
		const struct foc_harm *m = &cfg->hfi_map[k];
		bool ok = m->n > 0U && m->n <= FOC_HARM_ORDER_MAX;

		map[k] = ok ? (struct foc_harm){.n = m->n,
						.a = foc_q_clamp(m->a, -FOC_HFI_CORR_MAX_Q,
								 FOC_HFI_CORR_MAX_Q),
						.b = foc_q_clamp(m->b, -FOC_HFI_CORR_MAX_Q,
								 FOC_HFI_CORR_MAX_Q)}
			    : (struct foc_harm){0};
		if (map[k].n != 0U) {
			c->hfi_corr_on = 1U;
		}
	}
	/* Tabulated over one turn from angle 0: the ISR interpolates. */
	for (unsigned int k = 0; k <= FOC_HFI_TAB_N; k++) {
		c->hfi_tab[k] = map_eval(map, (foc_ang)(k * (0x100000000ULL / FOC_HFI_TAB_N)));
	}
}

/* HF axis offset at q current iq and injection axis, rad (Q3.28), within +-CORR_MAX. */
static foc_q hfi_corr(const struct foc_cycle *c, foc_q iq, foc_ang axis)
{
	unsigned int i = axis >> 25; /* 128 points per turn */
	int32_t f = (int32_t)((axis >> 9) & 0xFFFFU);
	foc_q a = c->hfi_tab[i];
	foc_q m = a + (foc_q)(((int64_t)f * (c->hfi_tab[i + 1U] - a)) >> 16);
	foc_q x = foc_q_add(foc_q_add(foc_q_mul(c->hfi_k_cross, iq), c->hfi_offset), m);

	return foc_q_clamp(x, -FOC_HFI_CORR_MAX_Q, FOC_HFI_CORR_MAX_Q);
}

void foc_cycle_init(struct foc_cycle *c, const struct foc_cycle_cfg *cfg)
{
	foc_q ts = pos_or_zero(cfg->ts);

	*c = (struct foc_cycle){0};
	c->ts = ts;
	c->div = (cfg->div < 1U) ? 1U : ((cfg->div > FOC_DIV_MAX) ? FOC_DIV_MAX : cfg->div);
	c->k_div = foc_q_gain_ratio(1, (int64_t)c->div);
	c->k_w = foc_q_gain_ang(ts);
	c->w_max = pos_or_zero(cfg->w_max);
	/* Bad limits trip on every active cycle: OC via cfg_faults, OV at 0, UV at the maximum. */
	c->i_trip = pos_or_zero(cfg->i_trip);
	c->cfg_faults = (c->i_trip > 0) ? 0U : FOC_FAULT_OC;
	c->vbus_max = pos_or_zero(cfg->vbus_max);
	c->vbus_min = (cfg->vbus_min >= 0) ? cfg->vbus_min : FOC_Q_MAX;

	foc_current_init(&c->cur, foc_gains_current(cfg->rs, cfg->ls, cfg->bw_current, ts),
			 cfg->max_duty, cfg->t_adv);
	foc_obs_init(&c->obs, cfg->rs, cfg->ls, ts, cfg->bw_obs, foc_q_add(c->i_trip, c->i_trip),
		     foc_q_add(c->vbus_max, c->vbus_max));
	foc_pll_init(&c->pll, foc_gains_pll(cfg->bw_pll, ts), ts, c->w_max, cfg->e_min);

	foc_duty_hist_init(&c->hist, cfg->delay);
	hfi_init(c, cfg);
	c->state = FOC_STATE_STOP;
}

static unsigned int check(const struct foc_cycle *c, struct foc_abc i, foc_q vbus)
{
	unsigned int f = c->cfg_faults;

	if (foc_q_abs(i.a) > c->i_trip || foc_q_abs(i.b) > c->i_trip ||
	    foc_q_abs(i.c) > c->i_trip) {
		f |= FOC_FAULT_OC;
	}
	if (vbus > c->vbus_max) {
		f |= FOC_FAULT_OV;
	}
	if (vbus < c->vbus_min) {
		f |= FOC_FAULT_UV;
	}
	return f;
}

static void reset(struct foc_cycle *c)
{
	foc_current_reset(&c->cur);
	foc_obs_reset(&c->obs);
	foc_pll_reset(&c->pll, 0U, 0);
	foc_duty_hist_init(&c->hist, c->hist.delay);
	c->theta_f = 0U;
	c->omega_f = 0;
	/* The ring is not cleared (ISR time): foc_speed_step() ignores entries before th_base. */
	__atomic_store_n(&c->th_base, c->th_cnt, __ATOMIC_RELEASE);
	c->th_rot = 0U;
	foc_hfi_reset(&c->hfi);
	c->hfi_req = 0U;
	c->hfi_run = 0U;
	c->hfi_level = 0;
	c->hfi_s = 0;
	c->hfi_w = 0;
	c->hfi_eps = 0;
	c->meas_id = 0U;
	c->meas_n = 0U;
	c->meas_sum = 0;
	c->e_mag = 0;
	c->turns = 0U;
	c->th_prev = c->pll.theta;
}

/* Wraps of the PLL angle through 0 (|step| < half a turn). */
static void count_turns(struct foc_cycle *c)
{
	int32_t d = foc_ang_diff(c->pll.theta, c->th_prev);

	if (d > 0 && c->pll.theta < c->th_prev) {
		c->turns++;
	} else if (d < 0 && c->pll.theta > c->th_prev) {
		c->turns--;
	}
	c->th_prev = c->pll.theta;
}

/*
 * Push the PLL angle (flip-free frame) for foc_speed_step(), which averages
 * it in the thread: entry, then the count (store-release), so a reader that
 * sees the count sees the entry.
 */
static void push_angle(struct foc_cycle *c)
{
	uint32_t n = c->th_cnt;

	c->th_hist[n & (FOC_SPEED_RING - 1U)] = c->pll.theta - c->th_rot;
	__atomic_store_n(&c->th_cnt, n + 1U, __ATOMIC_RELEASE);
}

static void rotate_integ(struct foc_current *cur, struct foc_q_sincos sc)
{
	struct foc_ab r = foc_inv_park((struct foc_dq){.d = cur->d.integ, .q = cur->q.integ}, sc);

	foc_pi_reset(&cur->d, r.alpha);
	foc_pi_reset(&cur->q, r.beta);
}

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
		rotate_integ(&c->cur, foc_q_sincos(c->theta_f - c->pll.theta));
	}
	c->state = req;
	return true;
}

static void fill_status(const struct foc_cycle *c, struct foc_status *st, foc_q vbus)
{
	st->state = c->state;
	st->faults = c->faults;
	st->theta = c->pll.theta;
	st->turns = c->turns;
	st->omega = c->pll.omega;
	st->omega_f = c->omega_f;
	st->delta = foc_ang_diff(c->theta_f, c->pll.theta);
	st->e_mag = c->e_mag;
	st->i = c->cur.i;
	st->v = c->cur.v;
	st->vbus = vbus;
	st->seq = c->seq;
	st->hf_meas = c->meas_id;
	st->hf_n = c->meas_n;
	/* 64-bit division only while a measurement window is open (POLARITY). */
	st->hf_par = (c->meas_n > 0U) ? foc_q_sat(c->meas_sum / (int64_t)c->meas_n) : 0;
	st->hf_w = c->hfi_w;
	st->hf_level = c->hfi_level;
	st->hf_eps = c->hfi_eps;
}

static bool is_hf_state(enum foc_state s)
{
	return s == FOC_STATE_HF_LOCK || s == FOC_STATE_POLARITY;
}

static void flip(struct foc_cycle *c)
{
	foc_pll_reset(&c->pll, c->pll.theta + HALF, c->pll.omega);
	c->th_rot ^= HALF;
	rotate_integ(&c->cur, (struct foc_q_sincos){.sin = 0, .cos = -FOC_Q_ONE});
	c->theta_f = c->pll.theta;
	c->th_prev = c->pll.theta;
}

/* HF response of one step in its injection frame (see lib/foc/cycle.c). */
struct hf_in {
	unsigned char valid;
	struct foc_dq d;
	foc_q u;
	foc_ang axis;
};

static void measure(struct foc_cycle *c, const struct foc_cmd *cmd, const struct hf_in *hf)
{
	if (cmd->hf_meas != c->meas_id) {
		c->meas_id = cmd->hf_meas;
		c->meas_n = 0U;
		c->meas_sum = 0;
	}
	if (c->meas_id == 0U || hf->valid == 0U) {
		return;
	}

	foc_q u = foc_q_abs(hf->u);

	if (u > 0) {
		c->meas_sum += foc_q_gmul(foc_q_recip(u), hf->d.d);
		c->meas_n++;
	}
}

static foc_q hfi_speed_weight(const struct foc_cycle *c, foc_q w)
{
	foc_q k;

	if (c->hfi_k_span.m != 0) {
		k = foc_q_gmul_big(c->hfi_k_span, foc_q_sub(c->hfi_w_hi, w));
	} else {
		k = (w < c->hfi_w_hi) ? FOC_Q_ONE : 0;
	}
	return foc_q_clamp(k, 0, FOC_Q_ONE);
}

static foc_q up_now_down_slow(foc_q x, foc_q target, foc_q step)
{
	return (target >= x) ? target : foc_q_clamp(target, x - step, x);
}

static foc_q hfi_sched_speed(const struct foc_cycle *c)
{
	foc_q w = foc_q_abs(c->omega_f);

	return (c->hfi_inv_psi.m != 0) ? foc_q_min(w, foc_q_gmul_big(c->hfi_inv_psi, c->e_mag)) : w;
}

static void hfi_schedule(struct foc_cycle *c, bool run, bool hf, bool entered)
{
	if (hf) {
		c->hfi_req = 1U;
		c->hfi_level = FOC_Q_ONE;
		c->hfi_s = FOC_Q_ONE;
		return;
	}
	if (!run) {
		c->hfi_req = 0U;
		c->hfi_level = 0;
		c->hfi_s = 0;
		return;
	}

	foc_q w = hfi_sched_speed(c);

	if (w < c->hfi_w_hi) {
		c->hfi_req = 1U;
	} else if (w > c->hfi_w_off) {
		c->hfi_req = 0U;
	}

	foc_q lvl = (c->hfi_req != 0U) ? FOC_Q_ONE : 0;
	foc_q s = hfi_speed_weight(c, w);

	if (entered) {
		c->hfi_level = lvl;
		c->hfi_s = s;
	} else {
		c->hfi_level = up_now_down_slow(c->hfi_level, lvl, c->hfi_k_fade);
		c->hfi_s = up_now_down_slow(c->hfi_s, s, c->hfi_k_fade);
	}
}

/* sin/cos of theta: the PLL's when its latest EMF step used this angle (RUN), else the table's. */
static struct foc_q_sincos sincos_of(const struct foc_cycle *c, foc_ang theta)
{
	return (theta == c->pll.sc_theta) ? c->pll.sc : foc_q_sincos(theta);
}

static struct foc_dq clamp_ref(const struct foc_cycle *c, struct foc_dq r)
{
	return (struct foc_dq){.d = foc_q_clamp(r.d, -c->i_trip, c->i_trip),
			       .q = foc_q_clamp(r.q, -c->i_trip, c->i_trip)};
}

/* Observer, PLL, turns, angle ring and schedule with injection (see lib/foc/cycle.c). */
static void track_hfi(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_ab fund,
		      struct foc_ab v, const struct hf_in *hf, foc_q w_f)
{
	bool run = (c->state == FOC_STATE_RUN);
	bool hf_st = is_hf_state(c->state);
	bool closed = run || hf_st;
	bool entered = closed && c->hfi_run == 0U;
	struct foc_ab e = foc_obs_step(&c->obs, fund, v, c->pll.omega);

	c->theta_f += (uint32_t)foc_q_gmul(c->k_w, w_f);
	c->hfi_w = 0;
	if (closed || cmd->pll_hold == 0U) {
		foc_q eps = 0;

		if (hf->valid != 0U && closed) {
			eps = foc_hfi_eps(&c->hfi, hf->d, hf->u);
			if (c->hfi_corr_on != 0U && eps != 0) {
				foc_q iq = foc_q_clamp(cmd->i_ref.q, -c->i_trip, c->i_trip);

				eps = foc_q_clamp(foc_q_sub(eps, hfi_corr(c, iq, hf->axis)),
						  -FOC_Q_ONE, FOC_Q_ONE);
			}
			c->hfi_eps = eps;
			c->hfi_w = foc_q_min(c->hfi_s, c->hfi_level);
		}
		foc_pll_step_mix(&c->pll, e, eps, hf->axis, c->hfi_w);
		c->e_mag = c->pll.e_mag;
	} else {
		c->e_mag = foc_q_mag(e.alpha, e.beta);
		foc_pll_reset(&c->pll, c->theta_f, w_f);
	}
	count_turns(c);
	push_angle(c);
	hfi_schedule(c, run, hf_st, entered);
	c->hfi_run = closed ? 1U : 0U;

	if (closed) {
		c->theta_f = c->pll.theta;
	}
}

/* Observer, PLL, turns and angle ring without injection. */
static void track_emf(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_ab i,
		      struct foc_ab v, foc_q w_f)
{
	struct foc_ab e = foc_obs_step(&c->obs, i, v, c->pll.omega);

	c->theta_f += (uint32_t)foc_q_gmul(c->k_w, w_f);
	if (c->state == FOC_STATE_RUN || cmd->pll_hold == 0U) {
		foc_pll_step(&c->pll, e);
		c->e_mag = c->pll.e_mag;
	} else {
		c->e_mag = foc_q_mag(e.alpha, e.beta);
		foc_pll_reset(&c->pll, c->theta_f, w_f);
	}
	count_turns(c);
	push_angle(c);

	if (c->state == FOC_STATE_RUN) {
		c->theta_f = c->pll.theta;
	}
}

static bool closed_loop(const struct foc_cycle *c)
{
	return c->state == FOC_STATE_RUN || (c->hfi_on != 0U && is_hf_state(c->state));
}

static void check_flip(struct foc_cycle *c, const struct foc_cmd *cmd)
{
	if (cmd->flip != c->flip_seen) {
		c->flip_seen = cmd->flip;
		flip(c);
	}
}

/*
 * Record for the thread (struct foc_rec), per cycle: sample \p i with the
 * duty of the period that ended at it and the angle and use of the period
 * it starts. A request is taken only at a sample (k = 0).
 */
static void rec_cycle(struct foc_cycle *c, struct foc_abc i, struct foc_duty_q16 applied,
		      foc_ang theta, unsigned char use, foc_q vbus)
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

	if (c->hfi_on != 0U && c->hfi_w >= FOC_Q_ONE) {
		u |= FOC_RESIST_D;
	}
	return u;
}

static struct foc_duty_q16 step_hfi(struct foc_cycle *c, const struct foc_cmd *cmd,
				    struct foc_abc i_abc, foc_q vbus)
{
	foc_q w_f = foc_q_clamp(cmd->w_forced, -c->w_max, c->w_max);

	check_flip(c, cmd);

	struct foc_hfi_split r = foc_hfi_split(&c->hfi, foc_clarke(i_abc));
	struct hf_in hf = {
		.valid = r.hf_valid,
		.d = foc_park(r.hf, c->hfi.h[0].sc),
		.u = c->hfi.h[0].u,
		.axis = foc_hfi_axis(&c->hfi),
	};

	measure(c, cmd, &hf);

	struct foc_duty_q16 applied = foc_duty_hist_applied(&c->hist);
	struct foc_ab v = foc_duty_to_ab(applied, vbus);
	struct foc_ab u = foc_hfi_applied(&c->hfi);

	v.alpha = foc_q_sub(v.alpha, u.alpha);
	v.beta = foc_q_sub(v.beta, u.beta);
	track_hfi(c, cmd, r.fund, v, &hf, w_f);

	bool closed = closed_loop(c);
	foc_ang theta = closed ? c->pll.theta : c->theta_f;
	foc_q omega = closed ? c->pll.omega : w_f;
	foc_q vh = foc_q_mul(c->hfi_level, c->hfi_vh);
	foc_q vmax = foc_q_sub(foc_svpwm_vmax(vbus, c->cur.max_duty), vh);
	struct foc_ab vc = foc_current_step_sc(&c->cur, r.fund, vmax, theta, sincos_of(c, theta),
					       omega, clamp_ref(c, cmd->i_ref));

	rec_cycle(c, i_abc, applied, theta, rec_use(c), vbus);

	struct foc_ab vi = foc_hfi_inject(&c->hfi, c->cur.theta_v, c->cur.sc_v, vh);
	struct foc_duty_q16 duty = foc_svpwm((struct foc_ab){.alpha = foc_q_add(vc.alpha, vi.alpha),
							     .beta = foc_q_add(vc.beta, vi.beta)},
					     vbus, c->cur.max_duty);

	foc_duty_hist_push(&c->hist, duty);
	return duty;
}

/* Checks, transition and fault bits (see lib/foc/cycle.c); true if active after it. */
static bool enter(struct foc_cycle *c, const struct foc_cmd *cmd, struct foc_abc i_abc, foc_q vbus,
		  unsigned int ext_win)
{
	enum foc_state req = ((unsigned int)cmd->state <= (unsigned int)FOC_STATE_FAULT)
				     ? cmd->state
				     : FOC_STATE_STOP;
	bool was_stop = (c->state == FOC_STATE_STOP);

	c->seq++;
	c->omega_f = foc_q_clamp(cmd->omega_f, -c->w_max, c->w_max);
	if (transition(c, req)) {
		unsigned int f = check(c, i_abc, vbus) | c->ext | (was_stop ? 0U : ext_win);

		if (was_stop) {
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
		c->ext = 0U;
	}

	if (c->state == FOC_STATE_STOP || c->state == FOC_STATE_FAULT) {
		c->cur.i = (struct foc_dq){0};
		c->cur.v = (struct foc_dq){0};
		return false;
	}
	return true;
}

struct foc_duty_q16 foc_cycle_step(struct foc_cycle *c, const struct foc_cmd *cmd,
				   struct foc_abc i_abc, foc_q vbus, struct foc_status *st)
{
	const struct foc_duty_q16 zero = {32768U, 32768U, 32768U};
	struct foc_duty_q16 duty;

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

	foc_q w_f = foc_q_clamp(cmd->w_forced, -c->w_max, c->w_max);
	struct foc_ab i_ab = foc_clarke(i_abc);
	struct foc_duty_q16 applied = foc_duty_hist_applied(&c->hist);

	track_emf(c, cmd, i_ab, foc_duty_to_ab(applied, vbus), w_f);

	bool run = (c->state == FOC_STATE_RUN);
	foc_ang theta = run ? c->pll.theta : c->theta_f;
	foc_q omega = run ? c->pll.omega : w_f;

	struct foc_ab vc =
		foc_current_step_sc(&c->cur, i_ab, foc_svpwm_vmax(vbus, c->cur.max_duty), theta,
				    sincos_of(c, theta), omega, clamp_ref(c, cmd->i_ref));

	rec_cycle(c, i_abc, applied, theta, run ? FOC_RESIST_Q : 0U, vbus);
	duty = foc_svpwm(vc, vbus, c->cur.max_duty);
	foc_duty_hist_push(&c->hist, duty);
	fill_status(c, st, vbus);
	return duty;
}

/* ---- Split cycle (see lib/foc/cycle.c) ---- */

/* Left out with FOC_NO_SPLIT (CONFIG_PMSM_FOC_SPLIT=n): no SRAM for unused code. */
#if !defined(FOC_NO_SPLIT)

/* The deferred split's fast and slow paths: not with FOC_NO_DEFERRED. */
#if !defined(FOC_NO_DEFERRED)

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
	f->k = f->n;
	f->pair.d[0] = half;
	f->pair.d[1] = half;
}

static unsigned int fast_check(const struct foc_fast *f, struct foc_abc i, foc_q vbus)
{
	unsigned int b = f->cfg_faults;

	if (foc_q_abs(i.a) > f->i_trip || foc_q_abs(i.b) > f->i_trip ||
	    foc_q_abs(i.c) > f->i_trip) {
		b |= FOC_FAULT_OC;
	}
	if (vbus > f->vbus_max) {
		b |= FOC_FAULT_OV;
	}
	if (vbus < f->vbus_min) {
		b |= FOC_FAULT_UV;
	}
	return b;
}

/* Window end: take \p p if newer, late count, acknowledge (see lib/foc/cycle.c). */
static void fast_end(struct foc_fast *f, const struct foc_pair *p, unsigned int n, foc_q vbus)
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
		f->late++;
		f->late_run++;
	}
	if (f->late_run >= FOC_LATE_MAX && f->pair.on != 0U) {
		if (f->faults == 0U) {
			f->trip_win = f->win.seq;
		}
		f->faults |= FOC_FAULT_LATE;
	}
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
				   foc_q vbus)
{
	struct foc_fast_out o = {.duty = {32768U, 32768U, 32768U}};
	unsigned int n = (f->n >= 1U && f->n <= FOC_DIV_MAX) ? f->n : 1U;
	unsigned int last = (f->delay < FOC_DUTY_DELAY_MAX) ? f->delay : FOC_DUTY_DELAY_MAX;

	if (f->k >= n) {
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

static const struct foc_pair_meta *meta_of(const struct foc_cycle *c, struct foc_tag t)
{
	const struct foc_pair_meta *m = &c->pm[t.pair % FOC_PAIR_HIST];

	return (t.on != 0U && t.pair != 0U && m->seq == t.pair) ? m : NULL;
}

#endif /* !FOC_NO_DEFERRED */

/* PLL angle at \p back PWM periods before the step's (struct foc_rec). */
static foc_ang rec_theta(const struct foc_cycle *c, unsigned int back)
{
	int32_t step = foc_q_gmul(c->pll.k_w, c->pll.omega) / (int32_t)c->div;

	return c->pll.theta - (uint32_t)step * back;
}

/* Fill period k of the record (struct foc_rec); \p m NULL: outputs off. */
static void rec_period(struct foc_rec *r, unsigned int k, const struct foc_pair_meta *m,
		       unsigned int set, unsigned char use)
{
	if (m != NULL) {
		r->duty[k] = m->d[set & 1U];
		r->use[k] = use;
	} else {
		r->duty[k] = (struct foc_duty_q16){32768U, 32768U, 32768U};
		r->use[k] = 0U;
	}
}

#if !defined(FOC_NO_DEFERRED)
/* Split cycle: the last FOC_REC_N periods of window \p w, after the step. */
static void rec_win(struct foc_cycle *c, const struct foc_win *w, unsigned int n)
{
	struct foc_rec *r = &c->rec;
	uint32_t req = __atomic_load_n(&r->req, __ATOMIC_ACQUIRE);

	if (req == r->done || n < FOC_REC_N) {
		return;
	}

	unsigned int s0 = n - FOC_REC_N;
	unsigned char use = rec_use(c);

	for (unsigned int k = 0U; k <= FOC_REC_N; k++) {
		r->i[k] = foc_clarke(w->i[s0 + k]);
	}
	for (unsigned int k = 0U; k < FOC_REC_N; k++) {
		struct foc_tag t = w->tag[s0 + k + 1U];

		r->theta[k] = rec_theta(c, n - s0 - k);
		rec_period(r, k, meta_of(c, t), t.set, use);
	}
	r->vbus = w->vbus;
	__atomic_store_n(&r->done, req, __ATOMIC_RELEASE);
}
#endif

struct win_in {
	struct foc_ab fund;
	struct foc_ab v;
	struct hf_in hf;
};

/* The deferred split's fast and slow paths: not with FOC_NO_DEFERRED. */
#if !defined(FOC_NO_DEFERRED)

/*
 * The window's inputs. Approximations against a per-sample demodulation:
 * the HF steps are summed in abc and turned once with the newest pair's axis
 * (the axis moves by omega T_c between pairs), and the applied voltage is the
 * one each pair was published with (no per-sample bus voltage).
 */
static struct win_in window(const struct foc_cycle *c, const struct foc_win *w, unsigned int n)
{
	/* Saturating int32 sums: few live registers (int64 ones spill on the M33). */
	struct foc_dq hs = {0, 0};
	foc_q va = 0;
	foc_q vb = 0;
	foc_q asum = 0;
	const struct foc_pair_meta *mh = NULL;
	const struct foc_pair_meta *m0 = meta_of(c, w->tag[0]);
	bool hf_last = m0 != NULL && m0->u != 0;
	bool hf_prev = hf_last;

	for (unsigned int k = 1U; k <= n; k++) {
		struct foc_tag t = w->tag[k];
		const struct foc_pair_meta *m = meta_of(c, t);

		hf_prev = hf_last;
		hf_last = false;
		if (m == NULL) {
			continue; /* outputs off: no voltage, no injection */
		}
		va = foc_q_add(va, m->vf.alpha);
		vb = foc_q_add(vb, m->vf.beta);
		if (m->u == 0) {
			continue;
		}

		const struct foc_abc *x = &w->i[k];
		const struct foc_abc *y = &w->i[k - 1U];
		foc_q da = foc_q_sub(x->a, y->a);
		foc_q db = foc_q_sub(x->b, y->b);
		foc_q dc = foc_q_sub(x->c, y->c);

		struct foc_dq hk = foc_park(foc_clarke((struct foc_abc){da, db, dc}), m->sc);

		/* + for +u along the axis: set A of a pair with u > 0. */
		if (((t.set & 1U) == 0U) == (m->u > 0)) {
			hs.d = foc_q_add(hs.d, hk.d);
			hs.q = foc_q_add(hs.q, hk.q);
		} else {
			hs.d = foc_q_sub(hs.d, hk.d);
			hs.q = foc_q_sub(hs.q, hk.q);
		}
		asum = foc_q_add(asum, foc_q_abs(m->u));
		mh = m;
		hf_last = true;
	}

	struct win_in r;
	const struct foc_abc *x = &w->i[n];

	/* Injection in the last two periods: the mean of the two samples cancels it. */
	if (hf_last || hf_prev) {
		const struct foc_abc *y = &w->i[n - 1U];
		struct foc_abc mid = {(foc_q)(((int64_t)x->a + y->a) >> 1),
				      (foc_q)(((int64_t)x->b + y->b) >> 1),
				      (foc_q)(((int64_t)x->c + y->c) >> 1)};

		r.fund = foc_clarke(mid);
	} else {
		r.fund = foc_clarke(*x);
	}
	if (n == 2U) {
		r.v.alpha = va / 2;
		r.v.beta = vb / 2;
	} else {
		r.v.alpha = foc_q_gmul_big(c->k_div, va);
		r.v.beta = foc_q_gmul_big(c->k_div, vb);
	}
	r.hf.valid = 0U;
	if (mh != NULL) {
		r.hf.valid = 1U;
		r.hf.d = hs;
		r.hf.u = asum;
		r.hf.axis = mh->axis;
	}
	return r;
}

static void slow_body(struct foc_cycle *c, const struct foc_cmd *cmd, const struct win_in *in,
		      foc_q vbus, struct foc_status *st, struct foc_pair *p);

static void rec_win(struct foc_cycle *c, const struct foc_win *w, unsigned int n);

void foc_cycle_slow(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_win *w,
		    struct foc_status *st, struct foc_pair *p)
{
	const struct foc_duty_q16 half = {32768U, 32768U, 32768U};
	unsigned int n = (w->n >= 1U && w->n <= FOC_DIV_MAX) ? w->n : 1U;
	foc_q vbus = w->vbus;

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

/*
 * After enter(): estimation, current loop, both sets of the pair, status.
 * Not inlined: with foc_cycle_win() its only caller (FOC_NO_DEFERRED), GCC's
 * -Wstringop-overflow under ASan misreads p->d as a 2-byte region.
 */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void slow_body(struct foc_cycle *c, const struct foc_cmd *cmd, const struct win_in *in,
		      foc_q vbus, struct foc_status *st, struct foc_pair *p)
{
	foc_q w_f = foc_q_clamp(cmd->w_forced, -c->w_max, c->w_max);
	struct foc_pair_meta *m = &c->pm[c->seq % FOC_PAIR_HIST];
	foc_q vh = 0;
	bool closed;

	if (c->hfi_on != 0U) {
		check_flip(c, cmd);
		measure(c, cmd, &in->hf);
		track_hfi(c, cmd, in->fund, in->v, &in->hf, w_f);
		closed = closed_loop(c);
		vh = foc_q_mul(c->hfi_level, c->hfi_vh);
	} else {
		track_emf(c, cmd, in->fund, in->v, w_f);
		closed = (c->state == FOC_STATE_RUN);
	}

	foc_ang theta = closed ? c->pll.theta : c->theta_f;
	foc_q omega = closed ? c->pll.omega : w_f;
	foc_q vmax = foc_q_sub(foc_svpwm_vmax(vbus, c->cur.max_duty), vh);
	struct foc_ab vc = foc_current_step_sc(&c->cur, in->fund, vmax, theta, sincos_of(c, theta),
					       omega, clamp_ref(c, cmd->i_ref));
	m->seq = c->seq;
	/*
	 * vc is limited to foc_svpwm_vmax() - vh, so set A does not clamp (B only
	 * near that limit, slightly): the applied voltage without the injection
	 * is vc, no duty-to-voltage step.
	 */
	foc_svpwm_hf(vc, vh, c->cur.sc_v, vbus, c->cur.max_duty, p->d);
	m->d[0] = p->d[0];
	m->d[1] = p->d[1];
	m->vf = vc;
	m->u = vh;
	m->axis = c->cur.theta_v;
	m->sc = c->cur.sc_v;
	p->on = 1U;
	fill_status(c, st, vbus);
}

/*
 * Window callback: the pair Q_x that drove sample k, after enter() (c->seq
 * is this step's pair, Q_w). The driver writes Q_(w-2) in periods 0..n-2 of
 * window w and Q_(w-1) in its last one (it takes a pair at the window's end,
 * before the write); sample k shows the write of period k - lag. Returns
 * x for sample -1 (the previous window's last); from there x grows by one
 * at every write of a window's last period.
 */
static uint32_t pair_before(const struct foc_cycle *c, unsigned int n, unsigned int lag,
			    unsigned int *r)
{
	int g = -1 - (int)lag;
	uint32_t s = c->seq;

	while (g < 0) {
		g += (int)n;
		s--;
	}
	*r = (unsigned int)g;
	return s - (((unsigned int)g == n - 1U) ? 1U : 2U);
}

/* The published pair \p s, or NULL (outputs off, or no longer known). */
static const struct foc_pair_meta *meta_seq(const struct foc_cycle *c, uint32_t s)
{
	const struct foc_pair_meta *m = &c->pm[s % FOC_PAIR_HIST];

	return (s != 0U && m->seq == s) ? m : NULL;
}

/*
 * The window's inputs from its samples, as if the controller ran at
 * f_PWM / n. The HF steps (consecutive-sample differences, signed by the
 * set's injection) are summed in abc and demodulated once, in the mean axis
 * of the pairs that drove them: they differ by omega T_c, which the
 * unnormalised mean of their sin/cos follows to second order.
 */
static struct win_in window_n(const struct foc_cycle *c, const struct foc_abc *i, unsigned int n,
			      unsigned int set0)
{
	struct foc_abc hs = {0, 0, 0};
	foc_q va = 0;
	foc_q vb = 0;
	foc_q asum = 0;
	foc_q sc_s = 0;
	foc_q sc_c = 0;
	unsigned int nh = 0U;
	const struct foc_pair_meta *mh = NULL;
	unsigned int lag = c->hist.delay + 1U;
	unsigned int wr;
	uint32_t s = pair_before(c, n, lag, &wr);
	const struct foc_pair_meta *m = meta_seq(c, s);
	bool hf_last = m != NULL && m->u != 0;
	bool hf_prev = hf_last;
	const struct foc_abc *y = &c->w_prev;

	for (unsigned int k = 0U; k < n; k++) {
		const struct foc_abc *x = &i[k];
		/* The set of the write of period k - lag (sets alternate every period). */
		unsigned int set = (set0 ^ (k - lag)) & 1U;

		if (++wr == n) {
			wr = 0U;
		}
		if (wr == n - 1U) {
			m = meta_seq(c, ++s);
		}

		hf_prev = hf_last;
		hf_last = false;
		if (m != NULL) {
			va = foc_q_add(va, m->vf.alpha);
			vb = foc_q_add(vb, m->vf.beta);
			if (m->u != 0) {
				/* + for +u along the axis: set A of a pair with u > 0. */
				if ((set == 0U) == (m->u > 0)) {
					hs.a = foc_q_add(hs.a, foc_q_sub(x->a, y->a));
					hs.b = foc_q_add(hs.b, foc_q_sub(x->b, y->b));
					hs.c = foc_q_add(hs.c, foc_q_sub(x->c, y->c));
				} else {
					hs.a = foc_q_sub(hs.a, foc_q_sub(x->a, y->a));
					hs.b = foc_q_sub(hs.b, foc_q_sub(x->b, y->b));
					hs.c = foc_q_sub(hs.c, foc_q_sub(x->c, y->c));
				}
				if (mh != m) {
					sc_s += m->sc.sin >> 1;
					sc_c += m->sc.cos >> 1;
					nh++;
				}
				asum = foc_q_add(asum, foc_q_abs(m->u));
				mh = m;
				hf_last = true;
			}
		}
		y = x;
	}

	struct win_in r;
	const struct foc_abc *x = &i[n - 1U];

	/* Injection in the last two periods: the mean of the two samples cancels it. */
	if (hf_last || hf_prev) {
		const struct foc_abc *z = (n >= 2U) ? &i[n - 2U] : &c->w_prev;
		struct foc_abc mid = {(foc_q)(((int64_t)x->a + z->a) >> 1),
				      (foc_q)(((int64_t)x->b + z->b) >> 1),
				      (foc_q)(((int64_t)x->c + z->c) >> 1)};

		r.fund = foc_clarke(mid);
	} else {
		r.fund = foc_clarke(*x);
	}
	if (n == 2U) {
		r.v.alpha = va / 2;
		r.v.beta = vb / 2;
	} else {
		r.v.alpha = foc_q_gmul_big(c->k_div, va);
		r.v.beta = foc_q_gmul_big(c->k_div, vb);
	}
	r.hf.valid = 0U;
	if (mh != NULL) {
		/* Two pairs: their mean axis; one (or more, rare): the newest. */
		struct foc_q_sincos sc = mh->sc;

		if (nh == 2U) {
			sc.sin = sc_s;
			sc.cos = sc_c;
		}
		r.hf.valid = 1U;
		r.hf.d = foc_park(foc_clarke(hs), sc);
		r.hf.u = asum;
		r.hf.axis = mh->axis;
	}
	return r;
}

/*
 * Window callback: the last FOC_REC_N periods of the window (struct
 * foc_rec), after the step, before w_prev moves on. The pairs as in
 * window_n().
 */
static void rec_win_n(struct foc_cycle *c, const struct foc_abc *i, unsigned int n,
		      unsigned int set0, foc_q vbus)
{
	struct foc_rec *r = &c->rec;
	uint32_t req = __atomic_load_n(&r->req, __ATOMIC_ACQUIRE);

	if (req == r->done || n < FOC_REC_N) {
		return;
	}

	unsigned int lag = c->hist.delay + 1U;
	unsigned int wr;
	uint32_t s = pair_before(c, n, lag, &wr);
	const struct foc_pair_meta *m = meta_seq(c, s);
	unsigned char use = rec_use(c);
	unsigned int k0 = n - FOC_REC_N;

	for (unsigned int k = 0U; k < n; k++) {
		if (++wr == n) {
			wr = 0U;
		}
		if (wr == n - 1U) {
			m = meta_seq(c, ++s);
		}
		if (k >= k0) {
			rec_period(r, k - k0, m, (set0 ^ (k - lag)) & 1U, use);
			r->theta[k - k0] = rec_theta(c, n - k);
		}
	}
	r->i[0] = foc_clarke((k0 > 0U) ? i[k0 - 1U] : c->w_prev);
	for (unsigned int k = 0U; k < FOC_REC_N; k++) {
		r->i[k + 1U] = foc_clarke(i[k0 + k]);
	}
	r->vbus = vbus;
	__atomic_store_n(&r->done, req, __ATOMIC_RELEASE);
}

void foc_cycle_win(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_abc *i,
		   unsigned int n, unsigned int set0, foc_q vbus, struct foc_status *st,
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

	/*
	 * As at f_PWM / n: the checks (enter()) on the window's last sample only;
	 * between those the hardware break is the instant over-current trip.
	 */
	const struct foc_abc *last = (n > 0U) ? &i[n - 1U] : &c->w_prev;
	bool on = enter(c, cmd, *last, vbus, 0U);

	p->seq = c->seq;
	p->win = c->seq;
	if (on) {
		struct win_in in = window_n(c, i, n, set0);

		slow_body(c, cmd, &in, vbus, st, p);
		rec_win_n(c, i, n, set0, vbus);
	} else {
		fill_status(c, st, vbus);
	}
	c->w_prev = *last;
}

#endif /* !FOC_NO_SPLIT */
