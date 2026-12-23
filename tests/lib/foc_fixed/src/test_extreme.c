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

ZTEST_SUITE(foc_fixed_extreme, NULL, NULL, NULL, NULL, NULL);
