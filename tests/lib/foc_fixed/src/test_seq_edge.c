/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed sequencer and harmonics at the edges of their integer ranges (the
 * fixed counterpart of the float non-finite tests): every setting, argument
 * and status field at INT32_MIN/MAX and friends, alone and all at once. The
 * commands must stay in range; the sanitize scenario catches overflow.
 */

#include <stddef.h>
#include <zephyr/ztest.h>
#include "seq_test.h"

static struct foc_seq_cfg cfg_ok(void)
{
	struct foc_seq_cfg c = {
		.bw_speed = st_bw(50.0),
		.i_max = st_i(1.4),
		.i_start = st_i(1.0),
		.t_align = 100U,
		.accel_start = st_acc(300.0),
		.w_handover = st_w(30.0),
		.accel = st_acc(500.0),
		.w_max = st_w(100.0),
		.hfi = 1U,
		.t_lock = 50U,
		.i_pol = st_i(0.5),
		.t_pol_ramp = 3U,
		.t_pol_meas = 5U,
		.bw_pos = st_bw(10.0),
		.lag = st_pos(0.5),
		.bw_wfb = st_bw(70.0),
		.bw_obs = st_bw(30.0),
		.bw_obs_loop = st_bw(60.0),
		.detent = {{.n = 2U, .a = st_i(0.05)}},
		.detent_m = {{.n = 7U, .b = st_i(0.02)}},
	};

	st_base(&c, 6e-6, 0.011);
	return c;
}

static const size_t q_fields[] = {
	offsetof(struct foc_seq_cfg, bw_speed),   offsetof(struct foc_seq_cfg, i_max),
	offsetof(struct foc_seq_cfg, i_start),    offsetof(struct foc_seq_cfg, accel_start),
	offsetof(struct foc_seq_cfg, w_handover), offsetof(struct foc_seq_cfg, accel),
	offsetof(struct foc_seq_cfg, w_max),      offsetof(struct foc_seq_cfg, i_pol),
	offsetof(struct foc_seq_cfg, bw_pos),     offsetof(struct foc_seq_cfg, bw_wfb),
	offsetof(struct foc_seq_cfg, bw_obs),     offsetof(struct foc_seq_cfg, bw_obs_loop),
};

static const size_t u_fields[] = {
	offsetof(struct foc_seq_cfg, t_align),    offsetof(struct foc_seq_cfg, t_lock),
	offsetof(struct foc_seq_cfg, t_pol_ramp), offsetof(struct foc_seq_cfg, t_pol_meas),
	offsetof(struct foc_seq_cfg, ts_us),
};

static const struct foc_q_gain gains[] = {
	{.m = 0, .sh = 1},          {.m = INT32_MAX, .sh = 1},  {.m = 1, .sh = 62},
	{.m = -INT32_MAX, .sh = 1}, {.m = INT32_MAX, .sh = 62}, {.m = 1, .sh = 1},
};

static const uint32_t u_edge[] = {0U, 1U, 2U, INT32_MAX, UINT32_MAX - 1U, UINT32_MAX};

/* The command is in range for the sequencer's settings. */
static bool cmd_ok(const struct foc_seq *s, const struct foc_cmd *c)
{
	foc_q id_max = foc_q_max(s->i_start, s->i_pol);

	return c->state <= FOC_STATE_FAULT && foc_q_abs(c->i_ref.q) <= s->i_max &&
	       c->i_ref.d >= 0 && c->i_ref.d <= id_max && s->w_handover <= s->w_max &&
	       s->a_wfb > 0 && s->a_wfb <= FOC_Q_ONE && foc_q_abs(s->target) <= s->w_max &&
	       llabs(s->pos_target) <= FOC_SEQ_POS_MAX && foc_q_abs(s->iq_target) <= s->i_max;
}

/* From start through the start states into RUN with every mode, fit and alignment. */
static void drive(struct foc_seq *s, struct foc_status st, const char *what, long long x)
{
	const unsigned int n[FOC_HARM_MAX] = {2U, 4U, 1U};
	struct foc_harm h[FOC_SEQ_MECH_MAX];
	unsigned int cnt;
	foc_q corr;

	foc_seq_start(s, st.omega_f);
	for (int k = 0; k < 400; k++) {
		switch (k) {
		case 100:
			/* Into RUN however far the start got. */
			s->state = FOC_STATE_RUN;
			s->run = 1U;
			foc_seq_fit_start(s, n);
			foc_seq_fit_start_mech(s, n);
			break;
		case 150:
			(void)foc_seq_set_position(s, (foc_pos)st.omega_f * (1 << 20), st.omega_f);
			break;
		case 200:
			foc_seq_set_speed(s, foc_q_neg(st.omega_f));
			foc_seq_mech_align_start(s, s->detent_m);
			break;
		case 250:
			(void)foc_seq_set_current(s, st.omega_f);
			break;
		case 300:
			foc_seq_fit_stop(s, h, &cnt);
			foc_seq_fit_stop_mech(s, h, &cnt);
			zassert_true(foc_seq_mech_align_stop(s, &corr) < (int)FOC_SEQ_ALIGN_MAX);
			foc_seq_set_speed(s, st.omega_f);
			break;
		default:
			break;
		}
		const struct foc_cmd *c = foc_seq_step(s, &st);

		zassert_true(cmd_ok(s, c), "%s %lld step %d: q %d d %d", what, x, k, c->i_ref.q,
			     c->i_ref.d);
		/* Echo as a controller would; a fast-turning, jumping rotor. */
		st.state = (k >= 100) ? FOC_STATE_RUN : c->state;
		st.hf_meas = c->hf_meas;
		st.theta += 0x9e3779b9U;
		st.turns += 0x7fffffffU;
	}
	foc_seq_stop(s);
	zassert_true(cmd_ok(s, foc_seq_step(s, &st)));
}

static void set_cfg(struct foc_seq_cfg *c, size_t k, int32_t v, uint32_t u, struct foc_q_gain g,
		    size_t nq, size_t nu)
{
	if (k < nq) {
		*(foc_q *)((char *)c + q_fields[k]) = v;
	} else if (k < nq + nu) {
		*(uint32_t *)((char *)c + u_fields[k - nq]) = u;
	} else if (k == nq + nu) {
		c->ts = g;
	} else if (k == nq + nu + 1U) {
		c->k_acc = g;
	} else if (k == nq + nu + 2U) {
		c->lag = (v < 0) ? INT64_MIN : INT64_MAX;
	} else {
		c->pole_pairs = u;
	}
}

/* Each setting alone, then all at once, at each edge value; with and without HFI. */
ZTEST(foc_fixed_seq_edge, test_cfg)
{
	const size_t nq = ARRAY_SIZE(q_fields), nu = ARRAY_SIZE(u_fields);
	const size_t nf = nq + nu + 4U;

	for (size_t i = 0; i < FX_N_EDGE; i++) {
		uint32_t u = u_edge[i % ARRAY_SIZE(u_edge)];
		struct foc_q_gain g = gains[i % ARRAY_SIZE(gains)];

		for (int hfi = 0; hfi <= 1; hfi++) {
			for (size_t k = 0; k <= nf; k++) {
				struct foc_seq_cfg c = cfg_ok();
				struct foc_seq s;

				c.hfi = (unsigned char)hfi;
				for (size_t f = 0; f < nf; f++) {
					if (f == k || k == nf) {
						set_cfg(&c, f, fx_edge[i], u, g, nq, nu);
					}
				}
				foc_seq_init(&s, &c);
				drive(&s,
				      (struct foc_status){.omega_f = st_w(50.0),
							  .hf_n = 5U,
							  .hf_par = FOC_Q(0.1)},
				      "field", (long long)k);
			}
		}
	}
}

/* Arguments and status fields at the edges, alone and together. */
ZTEST(foc_fixed_seq_edge, test_args_and_status)
{
	const struct foc_seq_cfg c = cfg_ok();

	for (size_t i = 0; i < FX_N_EDGE; i++) {
		foc_q x = fx_edge[i];
		struct foc_seq s;

		for (int k = 0; k <= 4; k++) {
			struct foc_status st = {
				.omega_f = (k == 0 || k == 4) ? x : st_w(50.0),
				.omega = (k == 1 || k == 4) ? x : 0,
				.delta = (k == 2 || k == 4) ? x : 0,
				.hf_par = (k == 3 || k == 4) ? x : FOC_Q(0.1),
				.hf_n = 5U,
				.theta = (foc_ang)x,
				.turns = (uint32_t)x,
			};

			foc_seq_init(&s, &c);
			drive(&s, st, "status", (long long)x);
		}
		foc_seq_init(&s, &c);
		foc_seq_set_gains(&s, x, x);
		foc_seq_set_speed_filter(&s, x);
		foc_seq_set_observer(&s, x);
		foc_seq_set_observer_feedback(&s, x);
		zassert_true(s.speed.kp.sh >= 1U && s.speed.kp.sh <= 62U && s.speed.kp.m >= 0);
		zassert_true(s.k_pos.m >= 0);
		drive(&s, (struct foc_status){.omega_f = st_w(-20.0)}, "setters", (long long)x);
	}
}

/* Harmonics: edge coefficients, every angle class, alone and together. */
ZTEST(foc_fixed_seq_edge, test_harm)
{
	const struct foc_seq_cfg c = cfg_ok();

	for (size_t i = 0; i < FX_N_EDGE; i++) {
		foc_q x = fx_edge[i];
		struct foc_harm h[FOC_SEQ_MECH_MAX];

		for (unsigned int k = 0; k < FOC_SEQ_MECH_MAX; k++) {
			h[k] = (struct foc_harm){.n = (k == 0U) ? FOC_SEQ_MECH_ORDER_MAX : k + 1U,
						 .a = x,
						 .b = foc_q_neg(x)};
		}
		(void)foc_harm_eval(h, (foc_ang)x);

		struct foc_seq s;

		foc_seq_init(&s, &c);
		foc_seq_set_detent(&s, h);
		foc_seq_set_detent_mech(&s, h);
		drive(&s, (struct foc_status){.omega_f = x}, "detent", (long long)x);
		zassert_true(foc_q_abs(s.i_det) <= s.i_max);
	}
}

ZTEST_SUITE(foc_fixed_seq_edge, NULL, NULL, NULL, NULL, NULL);
