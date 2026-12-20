/*
 * SPDX-License-Identifier: MIT
 *
 * Speed average of the thread, see struct foc_speed in pmsm/foc.h.
 *
 * foc_cycle_step() stores the PLL angle of every active cycle in a ring
 * (one store and a counter, O(1) in the interrupt). Here, at the
 * sequencer's rate, the mean speed over the last avg_angle of rotation is
 * the angle difference between the newest entry and the one x cycles
 * older, divided by x ts. The ring is per cycle, so the window is as exact
 * as when the interrupt computed it every cycle (v1-v6): the 6 f_e ripple
 * still cancels. Reading while the interrupt writes: the count is
 * published after its entry (store-release / load-acquire); a read the
 * interrupt may have spoilt (it advanced by more than the margin, or reset)
 * is repeated.
 */

#include <math.h>
#include <float.h>

#include <pmsm/foc.h>

#define MASK (FOC_SPEED_RING - 1U)

/* Cycles the interrupt may run during one read before an entry in use is overwritten. */
#define MARGIN (FOC_SPEED_RING - FOC_OMEGA_AVG_MAX - 2U)

/* Window refinements per step (see foc_speed_step()). */
#define REFINE 2

/* Reads that may be spoilt by the interrupt before the step gives up (keeps the value). */
#define TRIES 4

static float pos_or_zero(float x)
{
	return (x >= 0.0f && x <= FLT_MAX) ? x : 0.0f;
}

void foc_speed_init(struct foc_speed *sp, const struct foc_cycle_cfg *cfg)
{
	float ts = pos_or_zero(cfg->ts);

	*sp = (struct foc_speed){
		.ts = ts,
		.w_max = pos_or_zero(cfg->w_max),
		.bw_hz = pos_or_zero(cfg->bw_omega_hz),
		.avg_angle = fminf(pos_or_zero(cfg->omega_avg_angle), FOC_OMEGA_AVG_ANGLE_MAX),
		/* ts == 0 gives +Inf, clamped. */
		.avg_n_max = foc_clampf(floorf(FOC_OMEGA_AVG_T_MAX / ts + 0.5f), 1.0f,
					(float)FOC_OMEGA_AVG_MAX),
		.k = 1.0f,
	};
}

/* Entry \p age cycles older than the newest of \p cnt; 0 before the reset. */
static float th_at(const struct foc_cycle *c, uint32_t cnt, uint32_t valid, unsigned int age)
{
	float v = 0.0f;

	if (age < valid) {
		__atomic_load(&c->th_hist[(cnt - 1U - age) & MASK], &v, __ATOMIC_RELAXED);
	}
	return v;
}

/*
 * Mean PLL speed over the last avg_angle of rotation, ending at the newest
 * entry; the window from the speed \p w_win.
 */
static float average(const struct foc_speed *sp, const struct foc_cycle *c, uint32_t cnt,
		     uint32_t valid, float w_win)
{
	if (sp->avg_angle <= 0.0f) {
		float w;

		__atomic_load(&c->pll.omega, &w, __ATOMIC_RELAXED);
		return foc_sanitizef(w, sp->w_max);
	}

	float th = th_at(c, cnt, valid, 0U);
	/* Cycles per window; |omega_f| * ts == 0 gives +Inf, clamped. */
	float x = foc_clampf(sp->avg_angle / (fabsf(w_win) * sp->ts), 1.0f, sp->avg_n_max);
	unsigned int n = (unsigned int)x;
	float frac = x - (float)n;
	float a = th_at(c, cnt, valid, n);
	float b = th_at(c, cnt, valid, n + 1U);
	float th_old = a + frac * foc_wrap_pi(b - a);

	return foc_sanitizef(foc_wrap_pi(th - th_old) / (x * sp->ts), sp->w_max);
}

/*
 * First-order low-pass over \p n cycles: 1 - exp(-2 pi bw n ts), exact for
 * an input held over them; 1 without a filter.
 */
static float coeff(struct foc_speed *sp, uint32_t n)
{
	if (sp->bw_hz <= 0.0f) {
		return 1.0f;
	}
	if (n != sp->k_n) {
		sp->k = foc_clampf(1.0f - expf(-FOC_2PI_F * sp->bw_hz * sp->ts * (float)n), 0.0f,
				   1.0f);
		sp->k_n = n;
	}
	return sp->k;
}

float foc_speed_step(struct foc_speed *sp, const struct foc_cycle *c)
{
	for (int k = 0; k < TRIES; k++) {
		uint32_t base = __atomic_load_n(&c->th_base, __ATOMIC_ACQUIRE);
		uint32_t cnt = __atomic_load_n(&c->th_cnt, __ATOMIC_ACQUIRE);

		if (base != sp->base) {
			/* The cycle left STOP: a new run starts from 0. */
			sp->base = base;
			sp->cnt = base;
			sp->omega_f = 0.0f;
		}

		uint32_t fresh = cnt - sp->cnt;

		if (fresh == 0U) {
			return sp->omega_f;
		}

		uint32_t valid = cnt - base;
		float k_lp = coeff(sp, fresh);

		valid = (valid < FOC_SPEED_RING) ? valid : FOC_SPEED_RING;

		/*
		 * The window follows from the filtered speed. Computed every cycle
		 * (v1-v6), it adapted within a few cycles; once per step it would
		 * lag by a step while the speed changes fast (fixed sim start:
		 * overshoot 57 -> 65 rad/s). So refined with the window of the new
		 * value (REFINE times: 57.0 again).
		 */
		float w = average(sp, c, cnt, valid, sp->omega_f);

		for (int r = 0; r < REFINE; r++) {
			w = average(sp, c, cnt, valid, sp->omega_f + k_lp * (w - sp->omega_f));
		}

		if (__atomic_load_n(&c->th_base, __ATOMIC_ACQUIRE) != base ||
		    __atomic_load_n(&c->th_cnt, __ATOMIC_ACQUIRE) - cnt > MARGIN) {
			continue;
		}
		/* average() is finite and clamped, so omega_f stays within +-w_max. */
		sp->omega_f += k_lp * (w - sp->omega_f);
		sp->cnt = cnt;
		break;
	}
	return sp->omega_f;
}
