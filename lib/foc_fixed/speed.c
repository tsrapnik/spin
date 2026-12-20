/*
 * SPDX-License-Identifier: MIT
 *
 * Speed average of the thread, see struct foc_speed in pmsm/foc_fixed.h and
 * lib/foc/speed.c for the method. The per-cycle part is one ring entry in
 * foc_cycle_step(); this runs at the sequencer's rate, in flash.
 */

#include <pmsm/foc_fixed.h>

/* 2 pi 2^44, rounded (as gains.c). */
#define TWO_PI_2_44 110534964875444LL

#define HALF 0x80000000U
#define MASK (FOC_SPEED_RING - 1U)

/* Default window when the cfg gives none, cycles. */
#define AVG_N_DEFAULT 128U

/* Cycles the interrupt may run during one read before an entry in use is overwritten. */
#define MARGIN (FOC_SPEED_RING - FOC_OMEGA_AVG_MAX - 2U)

/* Window refinements per step (see foc_speed_step()). */
#define REFINE 2

/* Reads that may be spoilt by the interrupt before the step gives up (keeps the value). */
#define TRIES 4

void foc_speed_init(struct foc_speed *sp, const struct foc_cycle_cfg *cfg)
{
	foc_q ts = (cfg->ts > 0) ? cfg->ts : 0;
	foc_q avg =
		(cfg->omega_avg_angle < HALF) ? foc_ang_to_rad(cfg->omega_avg_angle) : FOC_Q(3.0);
	unsigned int n = (cfg->omega_avg_n_max > 0U) ? cfg->omega_avg_n_max : AVG_N_DEFAULT;

	n = (n < FOC_OMEGA_AVG_MAX) ? n : FOC_OMEGA_AVG_MAX;
	*sp = (struct foc_speed){
		.ts = ts,
		.w_max = (cfg->w_max > 0) ? cfg->w_max : 0,
		.bw = (cfg->bw_omega > 0) ? cfg->bw_omega : 0,
		.avg_rad = foc_q_min(avg, FOC_Q(3.0)),
		.avg_n_max = (int32_t)(n << 16),
		.k_ang2w = (ts > 0) ? foc_q_gain_ratio(TWO_PI_2_44, (int64_t)ts << FOC_Q_FRAC)
				    : FOC_Q_GAIN_ZERO,
		.k = FOC_Q_ONE,
	};
}

/* Entry \p age cycles older than the newest of \p cnt; 0 before the reset. */
static foc_ang th_at(const struct foc_cycle *c, uint32_t cnt, uint32_t valid, unsigned int age)
{
	return (age < valid)
		       ? __atomic_load_n(&c->th_hist[(cnt - 1U - age) & MASK], __ATOMIC_RELAXED)
		       : 0U;
}

/*
 * Mean PLL speed over the last avg_rad of rotation, ending at the newest
 * entry: x (cycles, Q16) from the speed \p w_win; the angle difference over
 * x cycles to speed: Q20 rad per time unit (k_ang2w), then / x.
 */
static foc_q average(const struct foc_speed *sp, const struct foc_cycle *c, uint32_t cnt,
		     uint32_t valid, foc_q w_win)
{
	if (sp->avg_rad <= 0) {
		return foc_q_clamp(__atomic_load_n(&c->pll.omega, __ATOMIC_RELAXED), -sp->w_max,
				   sp->w_max);
	}

	foc_ang th = th_at(c, cnt, valid, 0U);
	foc_q den = foc_q_mul(foc_q_abs(w_win), sp->ts); /* rad per cycle */
	int32_t x =
		(den > 0) ? foc_q_gmul_sh_big(foc_q_recip(den), sp->avg_rad, 12U) : sp->avg_n_max;

	x = (x < (1 << 16)) ? (1 << 16) : ((x > sp->avg_n_max) ? sp->avg_n_max : x);

	unsigned int n = (unsigned int)x >> 16;
	int32_t frac = x & 0xFFFF;
	foc_ang a = th_at(c, cnt, valid, n);
	foc_ang b = th_at(c, cnt, valid, n + 1U);
	foc_ang th_old = a + (uint32_t)(int32_t)(((int64_t)frac * foc_ang_diff(b, a)) >> 16);
	int32_t t20 = foc_q_gmul(sp->k_ang2w, foc_ang_diff(th, th_old));
	foc_q w = foc_q_gmul_sh_big(foc_q_recip(x), t20, 4U);

	return foc_q_clamp(w, -sp->w_max, sp->w_max);
}

/* Low-pass coefficient for \p n cycles: 1 - exp(-bw ts n); 1 without a filter. */
static foc_q coeff(struct foc_speed *sp, uint32_t n)
{
	if (sp->bw <= 0) {
		return FOC_Q_ONE;
	}
	if (n != sp->k_n) {
		foc_q x = foc_q_mul_int(foc_q_mul(sp->bw, sp->ts),
					(int32_t)((n < 1024U) ? n : 1024U));

		sp->k = FOC_Q_ONE - foc_q_exp_neg(x);
		sp->k_n = n;
	}
	return sp->k;
}

foc_q foc_speed_step(struct foc_speed *sp, const struct foc_cycle *c)
{
	for (int k = 0; k < TRIES; k++) {
		uint32_t base = __atomic_load_n(&c->th_base, __ATOMIC_ACQUIRE);
		uint32_t cnt = __atomic_load_n(&c->th_cnt, __ATOMIC_ACQUIRE);

		if (base != sp->base) {
			/* The cycle left STOP: a new run starts from 0. */
			sp->base = base;
			sp->cnt = base;
			sp->omega_f = 0;
		}

		uint32_t fresh = cnt - sp->cnt;

		if (fresh == 0U) {
			return sp->omega_f;
		}

		uint32_t valid = cnt - base;
		foc_q k_lp = coeff(sp, fresh);

		valid = (valid < FOC_SPEED_RING) ? valid : FOC_SPEED_RING;

		/*
		 * The window follows from the filtered speed. Computed every cycle
		 * (v1-v6), it adapted within a few cycles; once per step it would
		 * lag by a step while the speed changes fast (fixed sim start:
		 * overshoot 57 -> 65 rad/s). So refined with the window of the new
		 * value (REFINE times: 57.0 again).
		 */
		foc_q w = average(sp, c, cnt, valid, sp->omega_f);

		for (int r = 0; r < REFINE; r++) {
			w = average(
				sp, c, cnt, valid,
				foc_q_add(sp->omega_f, foc_q_mul(k_lp, foc_q_sub(w, sp->omega_f))));
		}
		if (__atomic_load_n(&c->th_base, __ATOMIC_ACQUIRE) != base ||
		    __atomic_load_n(&c->th_cnt, __ATOMIC_ACQUIRE) - cnt > MARGIN) {
			continue;
		}
		sp->omega_f = foc_q_add(sp->omega_f, foc_q_mul(k_lp, foc_q_sub(w, sp->omega_f)));
		sp->cnt = cnt;
		break;
	}
	return sp->omega_f;
}
