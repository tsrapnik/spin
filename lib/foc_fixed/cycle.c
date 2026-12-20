/*
 * SPDX-License-Identifier: MIT
 *
 * Per-PWM-cycle controller (ISR side), see struct foc_cycle in
 * pmsm/foc_fixed.h. Same structure and rules as lib/foc/cycle.c; the
 * comments there explain the control, the ones here the number formats.
 */

#include <stdbool.h>

#include <pmsm/foc_fixed.h>

/* 2 pi 2^44, rounded (as gains.c). */
#define TWO_PI_2_44 110534964875444LL

#define HALF 0x80000000U
#define TH_N (FOC_OMEGA_AVG_MAX + 2U)

/* Default speed-average window when the cfg gives none, cycles. */
#define AVG_N_DEFAULT 128U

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
	struct foc_q_gain di_min = (den > 0) ? foc_q_gain_ratio(c->ts, den) : FOC_Q_GAIN_ZERO;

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

	foc_q bw = pos_or_zero(cfg->bw_omega);

	c->k_omega = (bw > 0) ? FOC_Q_ONE - foc_q_exp_neg(foc_q_mul(bw, ts)) : FOC_Q_ONE;

	foc_q avg =
		(cfg->omega_avg_angle < HALF) ? foc_ang_to_rad(cfg->omega_avg_angle) : FOC_Q(3.0);

	c->avg_rad = foc_q_min(avg, FOC_Q(3.0));

	unsigned int n = (cfg->omega_avg_n_max > 0U) ? cfg->omega_avg_n_max : AVG_N_DEFAULT;

	n = (n < FOC_OMEGA_AVG_MAX) ? n : FOC_OMEGA_AVG_MAX;
	c->avg_n_max = (int32_t)(n << 16);
	c->k_ang2w = (ts > 0) ? foc_q_gain_ratio(TWO_PI_2_44, (int64_t)ts << FOC_Q_FRAC)
			      : FOC_Q_GAIN_ZERO;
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
	c->th_k = 0U;
	c->th_n = 0U;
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

static foc_ang th_at(const struct foc_cycle *c, unsigned int age)
{
	return (age < c->th_n) ? c->th_hist[(c->th_k + TH_N - age) % TH_N] : 0U;
}

/*
 * Mean PLL speed over the last avg_rad of rotation (see lib/foc/cycle.c).
 * x (cycles, Q16) from the filtered speed; the angle difference over x
 * cycles to speed: Q20 rad per time unit (k_ang2w), then / x.
 */
static foc_q omega_avg(struct foc_cycle *c)
{
	foc_ang th = c->pll.theta - c->th_rot;

	c->th_k = (c->th_k + 1U) % TH_N;
	c->th_hist[c->th_k] = th;
	if (c->th_n < TH_N) {
		c->th_n++;
	}
	if (c->avg_rad <= 0) {
		return c->pll.omega;
	}

	foc_q den = foc_q_mul(foc_q_abs(c->omega_f), c->ts); /* rad per cycle */
	int32_t x = (den > 0) ? foc_q_gmul_sh_big(foc_q_recip(den), c->avg_rad, 12U) : c->avg_n_max;

	x = (x < (1 << 16)) ? (1 << 16) : ((x > c->avg_n_max) ? c->avg_n_max : x);

	unsigned int n = (unsigned int)x >> 16;
	int32_t frac = x & 0xFFFF;
	foc_ang a = th_at(c, n);
	foc_ang b = th_at(c, n + 1U);
	foc_ang th_old = a + (uint32_t)(int32_t)(((int64_t)frac * foc_ang_diff(b, a)) >> 16);
	int32_t t20 = foc_q_gmul(c->k_ang2w, foc_ang_diff(th, th_old));
	foc_q w = foc_q_gmul_sh_big(foc_q_recip(x), t20, 4U);

	return foc_q_clamp(w, -c->w_max, c->w_max);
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

static void measure(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_hfi_split *r)
{
	if (cmd->hf_meas != c->meas_id) {
		c->meas_id = cmd->hf_meas;
		c->meas_n = 0U;
		c->meas_sum = 0;
	}
	if (c->meas_id == 0U || r->hf_valid == 0U) {
		return;
	}

	foc_q u = foc_q_abs(c->hfi.h[0].u);

	if (u > 0) {
		foc_q d = foc_park(r->hf, c->hfi.h[0].sc).d;

		c->meas_sum += foc_q_gmul(foc_q_recip(u), d);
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

static struct foc_duty_q16 step_hfi(struct foc_cycle *c, const struct foc_cmd *cmd,
				    struct foc_abc i_abc, foc_q vbus)
{
	bool run = (c->state == FOC_STATE_RUN);
	bool hf = is_hf_state(c->state);
	bool closed = run || hf;
	bool entered = closed && c->hfi_run == 0U;
	foc_q w_f = foc_q_clamp(cmd->w_forced, -c->w_max, c->w_max);

	if (cmd->flip != c->flip_seen) {
		c->flip_seen = cmd->flip;
		flip(c);
	}

	struct foc_hfi_split r = foc_hfi_split(&c->hfi, foc_clarke(i_abc));

	measure(c, cmd, &r);

	struct foc_ab v = foc_duty_to_ab(foc_duty_hist_applied(&c->hist), vbus);
	struct foc_ab u = foc_hfi_applied(&c->hfi);

	v.alpha = foc_q_sub(v.alpha, u.alpha);
	v.beta = foc_q_sub(v.beta, u.beta);

	struct foc_ab e = foc_obs_step(&c->obs, r.fund, v, c->pll.omega);

	c->theta_f += (uint32_t)foc_q_gmul(c->k_w, w_f);
	c->hfi_w = 0;
	if (closed || cmd->pll_hold == 0U) {
		foc_q eps = 0;

		if (r.hf_valid != 0U && closed) {
			eps = foc_hfi_error(&c->hfi, r.hf);
			if (c->hfi_corr_on != 0U && eps != 0) {
				foc_q iq = foc_q_clamp(cmd->i_ref.q, -c->i_trip, c->i_trip);

				eps = foc_q_clamp(
					foc_q_sub(eps, hfi_corr(c, iq, foc_hfi_axis(&c->hfi))),
					-FOC_Q_ONE, FOC_Q_ONE);
			}
			c->hfi_eps = eps;
			c->hfi_w = foc_q_min(c->hfi_s, c->hfi_level);
		}
		foc_pll_step_mix(&c->pll, e, eps, foc_hfi_axis(&c->hfi), c->hfi_w);
		c->e_mag = c->pll.e_mag;
	} else {
		c->e_mag = foc_q_mag(e.alpha, e.beta);
		foc_pll_reset(&c->pll, c->theta_f, w_f);
	}
	count_turns(c);
	c->omega_f =
		foc_q_add(c->omega_f, foc_q_mul(c->k_omega, foc_q_sub(omega_avg(c), c->omega_f)));
	hfi_schedule(c, run, hf, entered);
	c->hfi_run = closed ? 1U : 0U;

	if (closed) {
		c->theta_f = c->pll.theta;
	}
	foc_ang theta = closed ? c->pll.theta : c->theta_f;
	foc_q omega = closed ? c->pll.omega : w_f;
	foc_q vh = foc_q_mul(c->hfi_level, c->hfi_vh);
	foc_q vmax = foc_q_sub(foc_svpwm_vmax(vbus, c->cur.max_duty), vh);
	struct foc_ab vc = foc_current_step_sc(&c->cur, r.fund, vmax, theta, sincos_of(c, theta),
					       omega, clamp_ref(c, cmd->i_ref));
	struct foc_ab vi = foc_hfi_inject(&c->hfi, c->cur.theta_v, c->cur.sc_v, vh);
	struct foc_duty_q16 duty = foc_svpwm((struct foc_ab){.alpha = foc_q_add(vc.alpha, vi.alpha),
							     .beta = foc_q_add(vc.beta, vi.beta)},
					     vbus, c->cur.max_duty);

	foc_duty_hist_push(&c->hist, duty);
	return duty;
}

struct foc_duty_q16 foc_cycle_step(struct foc_cycle *c, const struct foc_cmd *cmd,
				   struct foc_abc i_abc, foc_q vbus, struct foc_status *st)
{
	const struct foc_duty_q16 zero = {32768U, 32768U, 32768U};
	enum foc_state req = ((unsigned int)cmd->state <= (unsigned int)FOC_STATE_FAULT)
				     ? cmd->state
				     : FOC_STATE_STOP;
	bool was_stop = (c->state == FOC_STATE_STOP);

	c->seq++;
	if (transition(c, req)) {
		unsigned int f = check(c, i_abc, vbus) | c->ext;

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
		fill_status(c, st, vbus);
		return zero;
	}

	struct foc_duty_q16 duty;

	if (c->hfi_on != 0U) {
		duty = step_hfi(c, cmd, i_abc, vbus);
		fill_status(c, st, vbus);
		return duty;
	}

	foc_q w_f = foc_q_clamp(cmd->w_forced, -c->w_max, c->w_max);
	struct foc_ab i_ab = foc_clarke(i_abc);
	struct foc_ab v = foc_duty_to_ab(foc_duty_hist_applied(&c->hist), vbus);
	struct foc_ab e = foc_obs_step(&c->obs, i_ab, v, c->pll.omega);

	c->theta_f += (uint32_t)foc_q_gmul(c->k_w, w_f);
	if (c->state == FOC_STATE_RUN || cmd->pll_hold == 0U) {
		foc_pll_step(&c->pll, e);
		c->e_mag = c->pll.e_mag;
	} else {
		c->e_mag = foc_q_mag(e.alpha, e.beta);
		foc_pll_reset(&c->pll, c->theta_f, w_f);
	}
	count_turns(c);
	c->omega_f =
		foc_q_add(c->omega_f, foc_q_mul(c->k_omega, foc_q_sub(omega_avg(c), c->omega_f)));

	bool run = (c->state == FOC_STATE_RUN);

	if (run) {
		c->theta_f = c->pll.theta;
	}
	foc_ang theta = run ? c->pll.theta : c->theta_f;
	foc_q omega = run ? c->pll.omega : w_f;

	struct foc_ab vc =
		foc_current_step_sc(&c->cur, i_ab, foc_svpwm_vmax(vbus, c->cur.max_duty), theta,
				    sincos_of(c, theta), omega, clamp_ref(c, cmd->i_ref));

	duty = foc_svpwm(vc, vbus, c->cur.max_duty);
	foc_duty_hist_push(&c->hist, duty);
	fill_status(c, st, vbus);
	return duty;
}
