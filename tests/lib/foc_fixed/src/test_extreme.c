/*
 * SPDX-License-Identifier: MIT
 *
 * Extreme inputs, the fixed counterpart of tests/lib/foc/src/test_nonfinite.c.
 * Policy: everything saturates. Every API function of the core goes through
 * the bad[] set (INT32_MIN/MAX, +-full scale, +-1 LSB, 0) and the angle set
 * (wrap points), each argument alone and all at once; outputs that are
 * duties, limits or states stay in range. Undefined behaviour (overflow,
 * shifts) is caught by the sanitize scenario (UBSan).
 */

#include <zephyr/ztest.h>

#include "foc_test_core.h"

static const foc_q bad[] = {
	INT32_MIN, INT32_MIN + 1, -FOC_Q_ONE * 4, -FOC_Q_ONE,    -1,        0,
	1,         FOC_Q_ONE,     FOC_Q_ONE * 4,  INT32_MAX - 1, INT32_MAX,
};
#define N_BAD ARRAY_SIZE(bad)

static const foc_ang angs[] = {0U,
			       1U,
			       FOC_ANG_QUARTER - 1U,
			       FOC_ANG_QUARTER,
			       FOC_ANG_HALF - 1U,
			       FOC_ANG_HALF,
			       FOC_ANG_HALF + 1U,
			       UINT32_MAX};
#define N_ANG ARRAY_SIZE(angs)

static const struct foc_q_gain gains[] = {
	{0, 1},         {INT32_MAX, 1}, {INT32_MAX, 62}, {1, 1},   {-INT32_MAX, 1},
	{INT32_MIN, 1}, {5, 0},         {5, 63},         {5, 255},
};
#define N_GAIN ARRAY_SIZE(gains)

static const uint16_t duties[] = {0U, 1U, 32767U, 32768U, 50000U, 65535U};
#define N_DUTY ARRAY_SIZE(duties)

/* Effective max duty: clamped to [32768, 65535]. */
static uint16_t eff_max(uint16_t m)
{
	return (m < 32768U) ? 32768U : m;
}

static void duty_in_range(struct foc_duty_q16 d, uint16_t max_duty)
{
	uint16_t hi = eff_max(max_duty), lo = (uint16_t)(65536U - hi);

	zassert_true(d.a >= lo && d.a <= hi, "%u (max %u)", d.a, max_duty);
	zassert_true(d.b >= lo && d.b <= hi, "%u (max %u)", d.b, max_duty);
	zassert_true(d.c >= lo && d.c <= hi, "%u (max %u)", d.c, max_duty);
}

static foc_q pick(uint32_t *s)
{
	*s = *s * 1664525U + 1013904223U;
	return ((*s >> 28) & 1U) ? bad[(*s >> 8) % N_BAD] : (foc_q)(*s ^ (*s << 7));
}

ZTEST(foc_fixed_extreme, test_arith)
{
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			foc_q a = bad[i], b = bad[j];

			(void)foc_q_add(a, b);
			(void)foc_q_sub(a, b);
			(void)foc_q_mul(a, b);
			(void)foc_q_mul_int(a, b);
			(void)foc_q_div(a, b);
			(void)foc_q_mag(a, b);
			(void)foc_q_atan2(a, b);
			(void)foc_q_clamp(a, foc_q_min(a, b), foc_q_max(a, b));
			zassert_true(foc_q_neg(a) != INT32_MIN && foc_q_abs(a) >= 0);
			zassert_true(foc_q_sqrt(a) >= 0);
			zassert_true(foc_q_sqrt_approx(a) >= 0);

			foc_q m;
			struct foc_q_gain im = foc_q_inv_mag(a, b, &m);

			zassert_true(m >= 0 && im.m > 0 && im.sh >= 1U && im.sh <= 62U);
			zassert_true(foc_q_exp_neg(a) > 0 && foc_q_exp_neg(a) <= FOC_Q_ONE);
			zassert_true(foc_q_gain_ratio(a, b).sh >= 1U &&
				     foc_q_gain_ratio(a, b).sh <= 62U);
			zassert_true(foc_q_gain_mul(a, b).sh >= 1U &&
				     foc_q_gain_mul(a, b).sh <= 62U);
			for (size_t k = 0; k < N_BAD; k++) {
				struct foc_q_gain g = foc_q_gain_mul3(a, b, bad[k]);

				zassert_true(g.sh >= 1U && g.sh <= 62U);
			}

			struct foc_pi_gains g = foc_gains_current(a, b, a, b);

			zassert_true(g.kp.m >= 0 && g.ki_ts.m >= 0);
			g = foc_gains_pll(a, b);
			zassert_true(g.kp.m >= 0 && g.ki_ts.m >= 0);
		}
		struct foc_q_gain r = foc_q_recip(bad[i]);

		zassert_true(r.m > 0 && r.sh >= 1U && r.sh <= 62U);
		zassert_true(foc_q_gain_ang(bad[i]).m >= 0);
		(void)foc_q_gmul_sh(r, bad[i], 12U);
		(void)foc_ang_from_rad(bad[i]);
		(void)foc_q_from_int(bad[i]);
	}
	for (size_t i = 0; i < N_ANG; i++) {
		struct foc_q_sincos sc = foc_q_sincos(angs[i]);

		zassert_true(foc_q_abs(sc.sin) <= FOC_Q_ONE && foc_q_abs(sc.cos) <= FOC_Q_ONE);
		zassert_true(foc_q_abs(foc_ang_to_rad(angs[i])) <= FOC_Q_PI + 1);
		for (size_t j = 0; j < N_ANG; j++) {
			(void)foc_ang_diff(angs[i], angs[j]);
		}
	}
}

ZTEST(foc_fixed_extreme, test_transforms)
{
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			foc_q a = bad[i], b = bad[j];

			(void)foc_clarke((struct foc_abc){a, b, a});
			(void)foc_clarke((struct foc_abc){a, b, foc_q_neg(a)});
			(void)foc_inv_clarke((struct foc_ab){a, b});
			for (size_t k = 0; k < N_ANG; k++) {
				struct foc_q_sincos sc = foc_q_sincos(angs[k]);

				(void)foc_park((struct foc_ab){a, b}, sc);
				(void)foc_inv_park((struct foc_dq){a, b}, sc);
			}
			/* Unnormalised sin/cos too. */
			(void)foc_park((struct foc_ab){a, b}, (struct foc_q_sincos){a, b});
			(void)foc_inv_park((struct foc_dq){a, b}, (struct foc_q_sincos){b, a});

			/* foc_current_step_sc() with real sin/cos: bounded output. */
			struct foc_current cur;

			foc_current_init(&cur,
					 (struct foc_pi_gains){FOC_Q_GAIN_MAX, FOC_Q_GAIN_MAX},
					 65535U, a);
			for (int n = 0; n < 3; n++) {
				struct foc_ab v = foc_current_step_sc(
					&cur, (struct foc_ab){a, b}, foc_q_max(b, 0), (foc_ang)a,
					foc_q_sincos((foc_ang)b), b, (struct foc_dq){b, a});

				zassert_true(v.alpha != INT32_MIN && v.beta != INT32_MIN);
			}

			foc_q ql = foc_q_limit(a, b);

			zassert_true(ql >= 0 && ql <= foc_q_max(b, 0), "%d %d: %d", a, b, ql);

			for (size_t k = 0; k < N_BAD; k++) {
				foc_q vmax = bad[k];
				struct foc_dq v = foc_limit_circle((struct foc_dq){a, b}, vmax);
				double m = hypot(ft_d_of(v.d), ft_d_of(v.q));

				zassert_true(m <= ft_d_of(foc_q_max(vmax, 0)) + 1e-8, "%d %d %d", a,
					     b, vmax);
			}
		}
	}
	/* Saturation, not wrap: + full scale stays positive. */
	struct foc_ab x = foc_clarke((struct foc_abc){INT32_MAX, INT32_MIN, INT32_MIN});

	/* CONFIG_PMSM_FOC_FIXED_FAST: 24 fractional bits, the largest is 15 LSB below. */
	zassert_true(x.alpha >=
		     (IS_ENABLED(CONFIG_PMSM_FOC_FIXED_FAST) ? INT32_MAX - 15 : INT32_MAX));
}

ZTEST(foc_fixed_extreme, test_svpwm)
{
	for (size_t i = 0; i < N_BAD; i++) {
		for (size_t j = 0; j < N_BAD; j++) {
			for (size_t k = 0; k < N_BAD; k++) {
				for (size_t m = 0; m < N_DUTY; m++) {
					struct foc_duty_q16 d = foc_svpwm(
						(struct foc_ab){bad[i], bad[j]}, bad[k], duties[m]);

					duty_in_range(d, duties[m]);
					(void)foc_duty_to_ab(d, bad[k]);
					zassert_true(foc_svpwm_vmax(bad[k], duties[m]) >= 0);
				}
			}
		}
	}
	for (size_t m = 0; m < N_DUTY; m++) {
		for (size_t k = 0; k < N_BAD; k++) {
			(void)foc_duty_to_ab((struct foc_duty_q16){duties[m], 0U, 65535U}, bad[k]);
		}
	}
}

ZTEST(foc_fixed_extreme, test_pi)
{
	for (size_t gi = 0; gi < N_GAIN; gi++) {
		for (size_t gj = 0; gj < N_GAIN; gj++) {
			struct foc_pi pi;

			foc_pi_init(&pi, gains[gi], gains[gj]);
			zassert_true(pi.kp.m >= 0 && pi.kp.sh >= 1U && pi.kp.sh <= 62U);
			zassert_true(pi.ki_ts.m >= 0 && pi.ki_ts.sh >= 1U && pi.ki_ts.sh <= 62U);
			for (size_t i = 0; i < N_BAD; i++) {
				for (size_t j = 0; j < N_BAD; j++) {
					foc_q lo = foc_q_min(bad[i], bad[j]);
					foc_q hi = foc_q_max(bad[i], bad[j]);

					for (size_t k = 0; k < N_BAD; k++) {
						foc_q u = foc_pi_step(&pi, bad[k], lo, hi);

						zassert_true(u >= lo && u <= hi);
						zassert_true(pi.integ >= lo && pi.integ <= hi);
					}
				}
			}
			foc_pi_reset(&pi, INT32_MIN);
			zassert_equal(foc_pi_step(&pi, 0, -5, 5), -5);
		}
	}
}

ZTEST(foc_fixed_extreme, test_current)
{
	uint32_t s = 1U;

	for (size_t m = 0; m < N_DUTY; m++) {
		for (size_t k = 0; k < N_BAD; k++) {
			struct foc_current c;
			struct foc_pi_gains g =
				foc_gains_current(pick(&s), pick(&s), pick(&s), pick(&s));

			foc_current_init(&c, g, duties[m], bad[k]);
			zassert_true(c.k_adv.m >= 0);
			for (int n = 0; n < 50; n++) {
				foc_q vbus = pick(&s);
				struct foc_duty_q16 d = foc_current_step(
					&c, (struct foc_abc){pick(&s), pick(&s), pick(&s)}, vbus,
					(foc_ang)pick(&s), pick(&s),
					(struct foc_dq){pick(&s), pick(&s)});
				foc_q vmax = foc_svpwm_vmax(vbus, duties[m]);

				duty_in_range(d, duties[m]);
				zassert_true(hypot(ft_d_of(c.v.d), ft_d_of(c.v.q)) <=
					     ft_d_of(vmax) + 1e-8);
				(void)foc_current_step_ab(&c, (struct foc_ab){pick(&s), pick(&s)},
							  pick(&s), (foc_ang)pick(&s), pick(&s),
							  (struct foc_dq){pick(&s), pick(&s)});
			}
			foc_current_reset(&c);
		}
	}
}

ZTEST(foc_fixed_extreme, test_duty_hist)
{
	const unsigned int delays[] = {0U, 1U, 2U, 3U, UINT32_MAX};

	for (size_t k = 0; k < ARRAY_SIZE(delays); k++) {
		struct foc_duty_hist h;

		foc_duty_hist_init(&h, delays[k]);
		zassert_true(h.delay <= FOC_DUTY_DELAY_MAX);
		for (int n = 0; n < 5; n++) {
			foc_duty_hist_push(&h, (struct foc_duty_q16){65535U, 0U, 1U});
		}
		zassert_equal(foc_duty_hist_applied(&h).a, 65535U);
	}
}

ZTEST(foc_fixed_extreme, test_observer)
{
	uint32_t s = 2U;

	for (int t = 0; t < 400; t++) {
		struct foc_obs o;
		foc_q i_lim = pick(&s), v_lim = pick(&s);

		foc_obs_init(&o, pick(&s), pick(&s), pick(&s), pick(&s), i_lim, v_lim);
		/* Every tenth: a valid model, so that the step runs with real gains. */
		if (t % 10 == 0) {
			i_lim = ft_i(6.0f);
			v_lim = ft_v(48.0f);
			ft_obs_init(&o, 3.6, 1.5e-3, 50e-6, 2000.0f, 6.0f, 48.0f);
		}
		for (int n = 0; n < 30; n++) {
			struct foc_ab e =
				foc_obs_step(&o, (struct foc_ab){pick(&s), pick(&s)},
					     (struct foc_ab){pick(&s), pick(&s)}, pick(&s));
			foc_q il = foc_q_max(o.i_lim, 0), vl = foc_q_max(o.v_lim, 0);

			zassert_true(foc_q_abs(e.alpha) <= vl && foc_q_abs(e.beta) <= vl);
			zassert_true(foc_q_abs(o.i.alpha) <= il && foc_q_abs(o.i.beta) <= il);
		}
		foc_obs_reset(&o);
	}
}

ZTEST(foc_fixed_extreme, test_pll)
{
	uint32_t s = 3U;

	for (int t = 0; t < 400; t++) {
		struct foc_pll p;
		struct foc_pi_gains g = foc_gains_pll(pick(&s), pick(&s));

		if (t % 7 == 0) {
			g.kp = gains[t % N_GAIN];
			g.ki_ts = gains[(t / 7) % N_GAIN];
		}
		foc_pll_init(&p, g, pick(&s), pick(&s), pick(&s));
		zassert_true(p.w_max >= 0 && p.e_min > 0);
		foc_pll_reset(&p, (foc_ang)pick(&s), pick(&s));
		zassert_true(foc_q_abs(p.omega) <= p.w_max);
		for (int n = 0; n < 30; n++) {
			switch (n % 3) {
			case 0:
				foc_pll_step(&p, (struct foc_ab){pick(&s), pick(&s)});
				break;
			case 1:
				foc_pll_step_err(&p, pick(&s), (foc_ang)pick(&s));
				break;
			default:
				foc_pll_step_mix(&p, (struct foc_ab){pick(&s), pick(&s)}, pick(&s),
						 (foc_ang)pick(&s), pick(&s));
				break;
			}
			zassert_true(foc_q_abs(p.omega) <= p.w_max, "%d %d", p.omega, p.w_max);
			zassert_true(foc_q_abs(p.err) <= FOC_Q_ONE * 4, "err %d", p.err);
		}
	}
}

ZTEST(foc_fixed_extreme, test_hfi)
{
	uint32_t s = 4U;

	for (int t = 0; t < 200; t++) {
		struct foc_hfi h;

		foc_hfi_init(&h, pick(&s), (unsigned int)pick(&s), gains[t % N_GAIN]);
		zassert_true(h.delay <= FOC_DUTY_DELAY_MAX);
		zassert_true(h.di_min.m >= 0 && h.di_min.sh >= 1U && h.di_min.sh <= 62U);
		for (int n = 0; n < 20; n++) {
			foc_ang th = (foc_ang)pick(&s);
			struct foc_hfi_split r =
				foc_hfi_split(&h, (struct foc_ab){pick(&s), pick(&s)});
			foc_q eps = foc_hfi_error(&h, r.hf);

			zassert_true(eps >= -FOC_Q_ONE && eps <= FOC_Q_ONE);
			eps = foc_hfi_error(&h, (struct foc_ab){pick(&s), pick(&s)});
			zassert_true(eps >= -FOC_Q_ONE && eps <= FOC_Q_ONE);
			eps = foc_hfi_eps(&h, (struct foc_dq){pick(&s), pick(&s)}, pick(&s));
			zassert_true(eps >= -FOC_Q_ONE && eps <= FOC_Q_ONE);
			(void)foc_hfi_applied(&h);
			(void)foc_hfi_axis(&h);
			(void)foc_hfi_inject(&h, th, foc_q_sincos(th), pick(&s));
		}
		foc_hfi_reset(&h);
	}
}

/* Random extreme settings. */
static struct foc_cycle_cfg rand_cfg(uint32_t *s, int t)
{
	struct foc_cycle_cfg cfg = {
		.ts = pick(s),
		.rs = pick(s),
		.ls = pick(s),
		.max_duty = (uint16_t)pick(s),
		.t_adv = pick(s),
		.delay = (unsigned int)pick(s),
		.bw_current = pick(s),
		.bw_obs = pick(s),
		.bw_pll = pick(s),
		.bw_omega = pick(s),
		.omega_avg_angle = (foc_ang)pick(s),
		.omega_avg_n_max = (unsigned int)pick(s),
		.w_max = pick(s),
		.e_min = pick(s),
		.i_trip = pick(s),
		.vbus_min = pick(s),
		.vbus_max = pick(s),
		.hfi_vh = pick(s),
		.hfi_ks = (t % 2 == 0) ? ft_pu(0.2f) : pick(s),
		.hfi_w_lo = pick(s),
		.hfi_w_hi = pick(s),
		.hfi_w_off = pick(s),
		.hfi_fade_cycles = (uint32_t)pick(s),
		.hfi_psi = pick(s),
		.hfi_k_cross = pick(s),
		.hfi_offset = (foc_ang)pick(s),
	};

	for (unsigned int k = 0; k < FOC_HFI_MAP_MAX; k++) {
		cfg.hfi_map[k] = (struct foc_harm){(unsigned int)pick(s) % 80U, pick(s), pick(s)};
	}
	/* Trip levels wide open now and then, so that the active paths run. */
	if (t % 3 == 0) {
		cfg.i_trip = INT32_MAX;
		cfg.vbus_min = INT32_MIN;
		cfg.vbus_max = INT32_MAX;
	}
	cfg.div = (unsigned int)pick(s);
	return cfg;
}

/* Random extreme settings and inputs: duties in range, speeds within w_max. */
ZTEST(foc_fixed_extreme, test_cycle)
{
	static struct foc_cycle c;
	uint32_t s = 5U;

	for (int t = 0; t < 300; t++) {
		struct foc_cycle_cfg cfg = rand_cfg(&s, t);

		foc_cycle_init(&c, &cfg);

		struct foc_speed sp;
		struct foc_cmd cmd = {0};
		struct foc_status st;

		foc_speed_init(&sp, &cfg);

		for (int n = 0; n < 60; n++) {
			if (n % 10 == 0) {
				cmd.state = (enum foc_state)((uint32_t)pick(&s) % 8U);
				cmd.pll_hold = (unsigned char)(pick(&s) & 1);
				cmd.hf_meas = (unsigned char)(pick(&s) & 3);
				cmd.flip = (unsigned char)pick(&s);
				if ((n / 10) % 2 == 0) {
					cmd.state = FOC_STATE_RUN;
				}
			}
			cmd.i_ref = (struct foc_dq){pick(&s), pick(&s)};
			cmd.w_forced = pick(&s);
			cmd.omega_f = (n % 5 == 0) ? foc_speed_step(&sp, &c) : pick(&s);
			zassert_true(foc_q_abs(sp.omega_f) <= sp.w_max);
			if (n % 17 == 0) {
				foc_cycle_trip(&c, (unsigned int)pick(&s));
			}

			struct foc_duty_q16 d = foc_cycle_step(
				&c, &cmd, (struct foc_abc){pick(&s), pick(&s), pick(&s)}, pick(&s),
				&st);

			duty_in_range(d, c.cur.max_duty);
			zassert_true(foc_q_abs(st.omega) <= c.w_max);
			zassert_true(foc_q_abs(st.omega_f) <= c.w_max);
			zassert_true(st.hf_level >= 0 && st.hf_level <= FOC_Q_ONE);
			zassert_true(st.hf_w >= 0 && st.hf_w <= FOC_Q_ONE);
			zassert_true(st.hf_eps >= -FOC_Q_ONE && st.hf_eps <= FOC_Q_ONE);
			zassert_true(st.state <= FOC_STATE_FAULT);
		}
	}
}

/* Split cycle: random settings, inputs, pairs and windows; outputs in range. */
ZTEST(foc_fixed_extreme, test_cycle_split)
{
	static struct foc_cycle c;
	static struct foc_fast f;
	uint32_t s = 6U;

	for (int t = 0; t < 300; t++) {
		struct foc_cycle_cfg cfg = rand_cfg(&s, t);

		if (t % 2 == 0) {
			cfg.div = 2U + (unsigned int)t % 3U;
		}
		foc_cycle_init(&c, &cfg);
		zassert_true(c.div >= 1U && c.div <= FOC_DIV_MAX);
		foc_fast_init(&f, &c);

		struct foc_cmd cmd = {0};
		struct foc_status st;
		/* Duties only ever come from foc_cycle_slow(): in range from the start. */
		struct foc_pair p = {.d = {{32768U, 32768U, 32768U}, {32768U, 32768U, 32768U}}};

		for (int n = 0; n < 80; n++) {
			if (n % 10 == 0) {
				cmd.state = (enum foc_state)((uint32_t)pick(&s) % 8U);
				cmd.pll_hold = (unsigned char)(pick(&s) & 1);
				cmd.hf_meas = (unsigned char)(pick(&s) & 3);
				cmd.flip = (unsigned char)pick(&s);
				if ((n / 10) % 2 == 0) {
					cmd.state = FOC_STATE_RUN;
				}
			}
			cmd.i_ref = (struct foc_dq){pick(&s), pick(&s)};
			cmd.w_forced = pick(&s);
			if (n % 17 == 0) {
				foc_fast_trip(&f, (unsigned int)pick(&s));
			}

			struct foc_pair q = p;

			if (n % 13 == 0) {
				/* Sequence numbers and switch from nowhere. */
				q.seq = (uint32_t)pick(&s);
				q.win = (uint32_t)pick(&s);
				q.on = (unsigned char)pick(&s);
			}

			struct foc_fast_out o = foc_cycle_fast(
				&f, &q, (struct foc_abc){pick(&s), pick(&s), pick(&s)}, pick(&s));

			zassert_true(o.on <= 1U && o.done <= 1U);
			if (o.on != 0U) {
				duty_in_range(o.duty, c.cur.max_duty);
			}
			if (o.done == 0U) {
				continue;
			}

			struct foc_win w = f.win;

			if (n % 7 == 0) {
				/* A window from nowhere. */
				w.n = (unsigned int)pick(&s);
				for (unsigned int k = 0; k <= FOC_DIV_MAX; k++) {
					w.tag[k] = (struct foc_tag){(uint32_t)pick(&s),
								    (unsigned char)pick(&s),
								    (unsigned char)pick(&s)};
				}
			}
			foc_cycle_slow(&c, &cmd, &w, &st, &p);
			if (p.on != 0U) {
				duty_in_range(p.d[0], c.cur.max_duty);
				duty_in_range(p.d[1], c.cur.max_duty);
			}
			zassert_true(foc_q_abs(st.omega) <= c.w_max);
			zassert_true(st.hf_level >= 0 && st.hf_level <= FOC_Q_ONE);
			zassert_true(st.hf_eps >= -FOC_Q_ONE && st.hf_eps <= FOC_Q_ONE);
			zassert_true(st.state <= FOC_STATE_FAULT);
		}
	}
}

/* v5 estimators (thread side): FIT1036-like values on the test bases (foc_test_fixed.h). */
static const int32_t ints[] = {INT32_MIN, -200001, -1, 0, 1, 25000, 200001, INT32_MAX};
#define N_INT ARRAY_SIZE(ints)

static struct foc_bridge_params xb_params(void)
{
	foc_q td = ft_q_of(160e-9 / FT_T_BASE), r = ft_q_of(0.6 / FT_R_BASE);

	return (struct foc_bridge_params){
		.t_dead = {td, td, td},
		.i_dead = ft_q_of(0.02 / FT_I_BASE),
		.r_hs = {r, r, r},
		.r_ls = {r, r, r},
		.alpha_ppm = 5000,
		.t_ref_mc = 25000,
		.ld = ft_q_of(472e-6 / FT_L_BASE),
		.lq = ft_q_of(807e-6 / FT_L_BASE),
		.rs = ft_q_of(2.53 / FT_R_BASE),
		.ts = ft_q_of(1.0 / 36000.0 / FT_T_BASE),
	};
}

static struct foc_bridge_period xb_in(void)
{
	return (struct foc_bridge_period){
		.duty = {39322U, 29491U, 29491U},
		.i0 = {ft_q_of(0.05), 0},
		.i1 = {ft_q_of(0.05), ft_q_of(0.01)},
		.sc = foc_q_sincos(0x12345678U),
		.vbus = FOC_Q_ONE,
	};
}

/* Each leg loses at most its pulse or vbus t_dead / ts: |Clarke| <= 4/3 vbus. */
static void xb_bounded(struct foc_ab e, foc_q vbus)
{
	int64_t lim = 4 * (int64_t)((vbus > 0) ? vbus : 0) / 3 + 8;

	zassert_true(e.alpha >= -lim && e.alpha <= lim && e.beta >= -lim && e.beta <= lim,
		     "%d %d (vbus %d)", e.alpha, e.beta, vbus);
}

ZTEST(foc_fixed_extreme, test_bridge)
{
	struct foc_bridge b;
	const struct foc_bridge_period in = xb_in();

	/* Every per-unit parameter alone, then the integer ones. */
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f < 17U; f++) {
			struct foc_bridge_params p = xb_params();
			foc_q *fields[17] = {
				&p.t_dead[0],  &p.t_dead[1],  &p.t_dead[2],  &p.i_dead,  &p.r_hs[0],
				&p.r_hs[1],    &p.r_hs[2],    &p.r_ls[0],    &p.r_ls[1], &p.r_ls[2],
				&p.r_shunt[0], &p.r_shunt[1], &p.r_shunt[2], &p.ld,      &p.lq,
				&p.rs,         &p.ts,
			};

			*fields[f] = bad[i];

			bool ok = foc_bridge_init(&b, &p);
			struct foc_ab e = foc_bridge_dead_time(&b, &in);
			struct foc_ab r = foc_bridge_drop(&b, in.i0, in.duty, 30000);

			xb_bounded(e, in.vbus);
			if (!ok) {
				zassert_true(e.alpha == 0 && e.beta == 0 && r.alpha == 0 &&
					     r.beta == 0);
			}
		}
	}
	for (size_t i = 0; i < N_INT; i++) {
		struct foc_bridge_params p = xb_params();

		p.alpha_ppm = ints[i];
		(void)foc_bridge_init(&b, &p);
		(void)foc_bridge_drop(&b, in.i0, in.duty, INT32_MAX);
		p = xb_params();
		p.t_ref_mc = ints[i];
		(void)foc_bridge_init(&b, &p);
		(void)foc_bridge_drop(&b, in.i0, in.duty, INT32_MIN);
	}

	/* Every input alone and all at once, on a valid model (hard and soft sign). */
	for (int soft = 0; soft <= 1; soft++) {
		struct foc_bridge_params p = xb_params();

		p.i_dead = soft ? p.i_dead : 0;
		zassert_true(foc_bridge_init(&b, &p));
		for (size_t i = 0; i < N_BAD; i++) {
			for (unsigned int f = 0U; f <= 8U; f++) {
				struct foc_bridge_period x = xb_in();
				foc_q *fields[7] = {&x.i0.alpha, &x.i0.beta, &x.i1.alpha,
						    &x.i1.beta,  &x.sc.sin,  &x.sc.cos,
						    &x.vbus};
				uint16_t du = duties[i % N_DUTY];

				for (unsigned int k = 0U; k < 7U; k++) {
					if (f == k || f == 8U) {
						*fields[k] = bad[i];
					}
				}
				if (f == 7U || f == 8U) {
					x.duty = (struct foc_duty_q16){du, (uint16_t)(65535U - du),
								       duties[(i + 2U) % N_DUTY]};
				}
				xb_bounded(foc_bridge_dead_time(&b, &x), x.vbus);
				(void)foc_bridge_drop(&b, x.i0, x.duty, ints[i % N_INT]);
			}
		}
	}
}

static struct foc_resist_params xr_params(void)
{
	return (struct foc_resist_params){
		.r0 = ft_q_of(1.93 / FT_R_BASE),
		.psi0 = ft_q_of(9.6e-3 / (FT_V_BASE * FT_T_BASE)),
		.r_sigma0 = ft_q_of(0.2 / FT_R_BASE),
		.psi_sigma0 = ft_q_of(0.05 * 9.6e-3 / (FT_V_BASE * FT_T_BASE)),
		.r_rate = ft_q_of(2e-3 / FT_R_BASE),
		.psi_rate = ft_q_of(1e-6 / (FT_V_BASE * FT_T_BASE)),
		.v_floor = ft_q_of(2e-3 / FT_V_BASE),
		.i_min = ft_q_of(0.1 / FT_I_BASE),
		.di_max = ft_q_of(0.1 / FT_I_BASE),
		.dw_max = ft_q_of(30.0 / FT_W_BASE),
		.t_block_us = 2000U,
		.n_block = 4U,
		.ld = ft_q_of(472e-6 / FT_L_BASE),
		.lq = ft_q_of(807e-6 / FT_L_BASE),
		.ts = ft_q_of(1.0 / 36000.0 / FT_T_BASE),
	};
}

static void xr_ok(const struct foc_resist *e, const struct foc_resist_params *p)
{
	int64_t c = (int64_t)(foc_i64_sqrt(e->p_rr) * foc_i64_sqrt(e->p_pp));

	zassert_true(e->r >= p->r0 / 2 && e->r <= 2 * (int64_t)p->r0, "r %d", e->r);
	zassert_true(e->psi >= (int64_t)p->psi0 * 2 / 3 - 1 &&
			     e->psi <= (int64_t)p->psi0 + p->psi0 / 2,
		     "psi %d", e->psi);
	zassert_true(e->p_rr >= 0 && e->p_rr <= (int64_t)p->r_sigma0 * p->r_sigma0);
	zassert_true(e->p_pp >= 0 && e->p_pp <= (int64_t)p->psi_sigma0 * p->psi_sigma0);
	zassert_true(e->p_rp >= -c && e->p_rp <= c);
	zassert_true(e->r_meas_var >= 0);
}

static struct foc_resist_period xr_in(void)
{
	return (struct foc_resist_period){
		.b = xb_in(),
		.omega = 0,
		.t_pcb_mc = 25000,
		.use = FOC_RESIST_Q | FOC_RESIST_D,
	};
}

ZTEST(foc_fixed_extreme, test_resist)
{
	struct foc_bridge b;
	struct foc_bridge_params bp = xb_params();
	struct foc_resist e;

	zassert_true(foc_bridge_init(&b, &bp));
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f < 14U; f++) {
			struct foc_resist_params p = xr_params();
			foc_q *fields[14] = {&p.r0,     &p.psi0,     &p.r_sigma0, &p.psi_sigma0,
					     &p.r_rate, &p.psi_rate, &p.v_floor,  &p.i_min,
					     &p.di_max, &p.dw_max,   &p.ld,       &p.lq,
					     &p.ts,     &p.r_rate};
			const struct foc_resist_period in = xr_in();

			*fields[f] = bad[i];

			bool ok = foc_resist_init(&e, &p, &b);

			for (int k = 0; k < 8; k++) {
				(void)foc_resist_period(&e, &in);
			}
			if (ok) {
				xr_ok(&e, &p);
			} else {
				zassert_true(e.r == 0 && e.psi == 0 && e.updates == 0U);
			}
		}
	}

	struct foc_resist_params p = xr_params();
	static const unsigned int nb[] = {0U, 1U, FOC_RESIST_N_MAX + 1U};

	for (size_t k = 0; k < ARRAY_SIZE(nb); k++) {
		p.n_block = nb[k];
		zassert_false(foc_resist_init(&e, &p, &b));
	}
	p = xr_params();
	p.t_block_us = UINT32_MAX;
	zassert_true(foc_resist_init(&e, &p, &b));

	/* Each input alone and all at once, also as whole blocks. */
	p = xr_params();
	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 10U; f++) {
			zassert_true(foc_resist_init(&e, &p, &b));
			for (int k = 0; k < 12; k++) {
				struct foc_resist_period in = xr_in();
				foc_q *fields[9] = {&in.b.i0.alpha, &in.b.i0.beta, &in.b.i1.alpha,
						    &in.b.i1.beta,  &in.b.sc.sin,  &in.b.sc.cos,
						    &in.b.vbus,     &in.omega,     &in.t_pcb_mc};
				bool hit = k % 2 == 0 || k >= 8;

				for (unsigned int n = 0U; hit && n < 9U; n++) {
					if (f == n || f == 10U) {
						*fields[n] = bad[i];
					}
				}
				if (hit && (f == 9U || f == 10U)) {
					uint16_t du = duties[i % N_DUTY];

					in.b.duty = (struct foc_duty_q16){du, du, 0U};
				}
				(void)foc_resist_period(&e, &in);
				xr_ok(&e, &p);
			}
		}
	}

	/* Good periods only: blocks are taken. */
	zassert_true(foc_resist_init(&e, &p, &b));
	for (int k = 0; k < 40; k++) {
		const struct foc_resist_period in = xr_in();

		(void)foc_resist_period(&e, &in);
	}
	zassert_equal(e.updates, 10U);
	zassert_equal(e.gate, FOC_RESIST_UPDATED);
	xr_ok(&e, &p);
}

static struct foc_thermal_params xt_params(void)
{
	return (struct foc_thermal_params){
		.r_ref = ft_q_of(1.93 / FT_R_BASE),
		.t_ref_mc = 20000,
		.alpha_ppm = 3930,
		.tau_ms = 200000U,
		.r_th_mk = (int32_t)(20.0 * FT_V_BASE * FT_I_BASE * 1e3),
		.p_w1 = ft_q_of(1e-4),
		.p_w2 = ft_q_of(1e-7),
		.t0_mc = 25000,
		.t_sigma0_mk = 5000,
		.w_rate_mk = 100,
		.amb_rate_mk = 50,
	};
}

static void xt_ok(const struct foc_thermal *t)
{
	int64_t c = (int64_t)(foc_i64_sqrt(t->p_ww) * foc_i64_sqrt(t->p_aa));

	zassert_true(t->tw_uc >= FOC_THERMAL_T_MIN_UC && t->tw_uc <= FOC_THERMAL_T_MAX_UC);
	zassert_true(t->tamb_uc >= FOC_THERMAL_T_MIN_UC && t->tamb_uc <= FOC_THERMAL_T_MAX_UC);
	zassert_true(t->p_ww >= 0 && t->p_ww <= FOC_THERMAL_VAR_MAX);
	zassert_true(t->p_aa >= 0 && t->p_aa <= FOC_THERMAL_VAR_MAX);
	zassert_true(t->p_wa >= -c && t->p_wa <= c);
}

ZTEST(foc_fixed_extreme, test_thermal)
{
	static const uint32_t us[] = {0U, 1U, 1000U, 4000000000U, UINT32_MAX};
	static const int64_t vars[] = {INT64_MIN, -1, 0, 1, (int64_t)1 << 40, INT64_MAX};
	struct foc_thermal t;

	for (size_t i = 0; i < N_INT; i++) {
		for (unsigned int f = 0U; f < 11U; f++) {
			struct foc_thermal_params p = xt_params();

			switch (f) {
			case 0U:
				p.r_ref = bad[i % N_BAD];
				break;
			case 1U:
				p.t_ref_mc = ints[i];
				break;
			case 2U:
				p.alpha_ppm = ints[i];
				break;
			case 3U:
				p.tau_ms = us[i % ARRAY_SIZE(us)];
				break;
			case 4U:
				p.r_th_mk = ints[i];
				break;
			case 5U:
				p.p_w1 = bad[i % N_BAD];
				break;
			case 6U:
				p.p_w2 = bad[(i + 5U) % N_BAD];
				break;
			case 7U:
				p.t0_mc = ints[i];
				break;
			case 8U:
				p.t_sigma0_mk = ints[i];
				break;
			case 9U:
				p.w_rate_mk = ints[i];
				break;
			default:
				p.amb_rate_mk = ints[i];
				break;
			}

			bool ok = foc_thermal_init(&t, &p);

			foc_thermal_predict(&t, 1000U, FOC_Q_ONE, FOC_Q_ONE);
			(void)foc_thermal_update(&t, ft_q_of(2.1 / FT_R_BASE), (int64_t)1 << 40);
			xt_ok(&t);
			if (!ok) {
				zassert_true(t.tw_uc == 0 && t.tamb_uc == 0 && t.updates == 0U);
			}
		}
	}

	/* Each input alone and all at once, repeated. */
	struct foc_thermal_params p = xt_params();

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 5U; f++) {
			zassert_true(foc_thermal_init(&t, &p));
			for (int k = 0; k < 4; k++) {
				uint32_t dt = (f == 0U || f == 5U) ? us[i % ARRAY_SIZE(us)] : 1000U;
				foc_q i2 = (f == 1U || f == 5U) ? bad[i] : ft_q_of(0.01);
				foc_q w = (f == 2U || f == 5U) ? bad[i] : 0;
				foc_q r = (f == 3U || f == 5U) ? bad[i] : ft_q_of(2.1 / FT_R_BASE);
				int64_t v = (f == 4U || f == 5U) ? vars[i % ARRAY_SIZE(vars)]
								 : (int64_t)1 << 40;

				foc_thermal_predict(&t, dt, i2, w);
				(void)foc_thermal_update(&t, r, v);
				xt_ok(&t);
			}
		}
	}
}

static struct foc_temp_params xtp_params(void)
{
	return (struct foc_temp_params){
		.bridge = xb_params(),
		.resist = xr_params(),
		.thermal = xt_params(),
		.t_pcb_mc = 25000,
		.t_limit_mc = 120000,
		.t_band_mk = 10000,
	};
}

static struct foc_rec xtp_rec(void)
{
	struct foc_resist_period in = xr_in();
	struct foc_rec r = {.vbus = in.b.vbus};

	for (unsigned int k = 0U; k <= FOC_REC_N; k++) {
		r.i[k] = in.b.i0;
	}
	for (unsigned int k = 0U; k < FOC_REC_N; k++) {
		r.duty[k] = in.b.duty;
		r.theta[k] = 0x12345678U;
		r.use[k] = in.use;
	}
	return r;
}

static void xtp_ok(const struct foc_temp *t, const struct foc_temp_params *p)
{
	xr_ok(&t->resist, &p->resist);
	xt_ok(&t->thermal);
	zassert_true(t->derate >= 0 && t->derate <= FOC_Q_ONE, "derate %d", t->derate);
}

ZTEST(foc_fixed_extreme, test_temp)
{
	struct foc_temp t;
	struct foc_rec r = xtp_rec();

	/* Own parameters alone. */
	for (size_t i = 0; i < N_INT; i++) {
		for (unsigned int f = 0U; f < 3U; f++) {
			struct foc_temp_params p = xtp_params();
			int32_t *fields[3] = {&p.t_pcb_mc, &p.t_limit_mc, &p.t_band_mk};

			*fields[f] = ints[i];

			bool ok = foc_temp_init(&t, &p);

			foc_temp_step(&t, &r, 0, FOC_Q_ONE / 100, 1000U);
			if (ok) {
				xtp_ok(&t, &p);
			} else {
				zassert_equal(t.derate, FOC_Q_ONE);
				zassert_equal(t.recs, 0U);
			}
		}
	}

	/* Each input alone and all at once, repeated, with and without a record. */
	static const uint32_t us[] = {0U, 1U, 1000U, 4000000000U, UINT32_MAX};
	struct foc_temp_params p = xtp_params();

	for (size_t i = 0; i < N_BAD; i++) {
		for (unsigned int f = 0U; f <= 12U; f++) {
			zassert_true(foc_temp_init(&t, &p));
			for (int k = 0; k < 16; k++) {
				struct foc_rec x = xtp_rec();
				bool all = f == 12U;
				foc_q w = (f == 0U || all) ? bad[i] : 0;
				foc_q i2 = (f == 1U || all) ? bad[i] : FOC_Q_ONE / 100;
				uint32_t dt = (f == 2U || all) ? us[i % ARRAY_SIZE(us)] : 1000U;

				if (f == 3U || all) {
					x.i[0].alpha = bad[i];
				}
				if (f == 4U || all) {
					x.i[1].beta = bad[i];
				}
				if (f == 5U || all) {
					x.i[2].alpha = bad[(i + 3U) % N_BAD];
				}
				if (f == 6U || all) {
					x.duty[0] = (struct foc_duty_q16){duties[i % N_DUTY], 0U,
									  65535U};
				}
				if (f == 7U || all) {
					x.theta[1] = angs[i % N_ANG];
				}
				if (f == 8U || all) {
					x.vbus = bad[i];
				}
				if (f == 9U || all) {
					x.use[0] = 0xffU;
				}
				if (f == 10U || all) {
					x.i[1].alpha = bad[(i + 5U) % N_BAD];
				}
				if (f == 11U || all) {
					x.duty[1] = (struct foc_duty_q16){65535U,
									  duties[i % N_DUTY], 0U};
				}
				foc_temp_step(&t, (k % 2 == 0) ? &x : NULL, w, i2, dt);
				xtp_ok(&t, &p);
			}
		}
	}

	/* Good records take blocks; over the limit the factor falls. */
	zassert_true(foc_temp_init(&t, &p));
	for (int k = 0; k < 20; k++) {
		foc_temp_step(&t, &r, 0, 0, 1000U);
	}
	zassert_equal(t.recs, 20U);
	zassert_true(t.resist.updates >= 9U, "%u", t.resist.updates);
	p.t_limit_mc = 30000;
	zassert_true(foc_temp_init(&t, &p));
	foc_temp_step(&t, NULL, 0, 0, 1000U);
	zassert_true(t.derate > 0 && t.derate < FOC_Q_ONE, "derate %d", t.derate);
	foc_temp_step(&t, NULL, 0, INT32_MAX, UINT32_MAX);
	zassert_equal(t.derate, 0);
}

/* Ambient at the int32 extremes: rejected and nothing changed, or in range. */
ZTEST(foc_fixed_extreme, test_temp_reset)
{
	struct foc_temp_params p = xtp_params();
	struct foc_rec r = xtp_rec();
	struct foc_temp t, t0;

	zassert_true(foc_temp_init(&t, &p));
	for (int k = 0; k < 50; k++) {
		foc_temp_step(&t, &r, 0, FOC_Q_ONE / 100, 1000U);
	}
	for (size_t i = 0; i < N_INT; i++) {
		t0 = t;

		bool ok = foc_temp_reset(&t, ints[i]);
		bool in = (int64_t)ints[i] * 1000 >= FOC_THERMAL_T_MIN_UC &&
			  (int64_t)ints[i] * 1000 <= FOC_THERMAL_T_MAX_UC;

		zassert_equal(ok, in, "%d", ints[i]);
		if (ok) {
			xr_ok(&t.resist, &t.resist.p);
			xt_ok(&t.thermal);
			zassert_equal(t.thermal.tw_uc, (int64_t)ints[i] * 1000);
		} else {
			zassert_mem_equal(&t, &t0, sizeof(t), "%d", ints[i]);
		}
		foc_temp_step(&t, &r, 0, FOC_Q_ONE / 100, 1000U);
		xtp_ok(&t, &(struct foc_temp_params){.resist = t.resist.p});
	}

	/* 10 K above t_ref: r0 = r_ref (1 + 10 alpha), sigma in proportion. */
	zassert_true(foc_temp_init(&t, &p));
	zassert_true(foc_temp_reset(&t, p.thermal.t_ref_mc + 10000));

	double f = 1.0 + 10.0 * p.thermal.alpha_ppm * 1e-6;

	zassert_within((double)t.resist.r, p.thermal.r_ref * f, 4.0);
	zassert_within((double)t.resist.p.r_sigma0,
		       p.resist.r_sigma0 * (p.thermal.r_ref * f / p.resist.r0), 4.0);
	zassert_equal(t.resist.psi, p.resist.psi0);
	zassert_equal(t.resist.updates, 0U);

	/* The factor is limited to 2; an estimator that did not initialise stays off. */
	p.thermal.alpha_ppm = 20000;
	zassert_true(foc_temp_init(&t, &p));
	zassert_true(foc_temp_reset(&t, 250000));
	zassert_within((double)t.resist.r, 2.0 * p.thermal.r_ref, 2.0);
	p.t_pcb_mc = INT32_MIN;
	zassert_false(foc_temp_init(&t, &p));
	zassert_false(foc_temp_reset(&t, 25000));
}

ZTEST_SUITE(foc_fixed_extreme, NULL, NULL, NULL, NULL, NULL);
