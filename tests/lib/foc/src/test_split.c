/*
 * SPDX-License-Identifier: MIT
 *
 * Split cycle (foc_cycle_fast() every PWM period, foc_cycle_slow() every
 * div periods), shared by both cores: the A/B alternation and when a pair
 * is taken, the window's samples and tags, overruns, fault latching and
 * acknowledgement, the controller states through the slow step, and the
 * injection in the duty pair.
 */

#include <math.h>
#include <stdbool.h>
#include <zephyr/ztest.h>

#include "foc_test_core.h"

#define TP 25e-6

static const struct foc_duty_q16 half = {32768U, 32768U, 32768U};

static bool same(struct foc_duty_q16 x, struct foc_duty_q16 y)
{
	return x.a == y.a && x.b == y.b && x.c == y.c;
}

static struct foc_pair pair_of(uint32_t seq, uint32_t win, bool on)
{
	return (struct foc_pair){
		.d = {{40000U, 30000U, 28000U}, {30000U, 36000U, 32000U}},
		.seq = seq,
		.win = win,
		.on = on ? 1U : 0U,
	};
}

static struct foc_abc amps(float a, float b)
{
	return (struct foc_abc){ft_i(a), ft_i(b), ft_i(-a - b)};
}

/* One period of the fast path; a stand-in slow step answers each window in time. */
static struct foc_fast_out fast(struct foc_fast *f, struct foc_pair *p, struct foc_abc i)
{
	struct foc_fast_out o = foc_cycle_fast(f, p, i, ft_v(24.0f));

	if (o.done != 0U) {
		*p = pair_of(p->seq + 1U, f->win.seq, true);
	}
	return o;
}

static void setup(struct foc_cycle *c, struct foc_fast *f, unsigned int div, bool hfi)
{
	struct foc_cycle_cfg cfg = ft_cycle_cfg(TP, div, hfi);

	foc_cycle_init(c, &cfg);
	foc_fast_init(f, c);
}

/* Off until the first pair; from the end of the first window on, A and B in turn. */
ZTEST(foc_split, test_pair_alternates)
{
	for (unsigned int div = 2U; div <= FOC_DIV_MAX; div++) {
		struct foc_cycle c;
		struct foc_fast f;
		struct foc_pair p = pair_of(1U, 0U, true);
		struct foc_pair in_use = {0};

		setup(&c, &f, div, false);
		for (unsigned int j = 0U; j < 5U * div; j++) {
			struct foc_pair offered = p;
			struct foc_fast_out o = fast(&f, &p, amps(0.1f, 0.0f));
			bool end = (j + 1U) % div == 0U;

			zassert_equal(o.done, end ? 1U : 0U, "div %u j %u", div, j);
			if (end) {
				/* Taken at the window's end, written from this period on. */
				in_use = offered;
			}
			if (in_use.seq == 0U) {
				zassert_equal(o.on, 0U, "div %u j %u", div, j);
				zassert_true(same(o.duty, half));
			} else {
				zassert_equal(o.on, 1U, "div %u j %u", div, j);
				zassert_true(same(o.duty, in_use.d[j & 1U]), "div %u j %u", div, j);
			}
		}
		zassert_equal(f.late, 0U, "div %u", div);
		zassert_equal(f.win.seq, 5U);
		zassert_equal(f.win.n, div);
	}
}

/* The window holds the sample before it and, per sample, what drove its period. */
ZTEST(foc_split, test_window_samples_and_tags)
{
	for (unsigned int div = 2U; div <= 3U; div++) {
		struct foc_cycle c;
		struct foc_fast f;
		struct foc_pair p = pair_of(1U, 0U, true);
		struct foc_tag wrote[64];
		struct foc_abc smp[64];

		setup(&c, &f, div, false);
		for (unsigned int j = 0U; j < 40U; j++) {
			smp[j] = amps(0.01f * (float)j, 0.0f);

			struct foc_fast_out o = foc_cycle_fast(&f, &p, smp[j], ft_v(24.0f));

			wrote[j] = (struct foc_tag){.pair = f.pair.seq, .set = j & 1U, .on = o.on};
			if (o.done == 0U) {
				continue;
			}
			for (unsigned int k = 0U; k <= div; k++) {
				/* Sample j - div + k, driven by the write two before it. */
				int js = (int)j - (int)div + (int)k;
				struct foc_tag want =
					(js >= 2) ? wrote[js - 2] : (struct foc_tag){0};

				if (js < 0) {
					continue;
				}
				zassert_equal(f.win.i[k].a, smp[js].a, "div %u j %u k %u", div, j,
					      k);
				zassert_equal(f.win.tag[k].pair, want.pair, "div %u j %u k %u", div,
					      j, k);
				zassert_equal(f.win.tag[k].set, want.set, "div %u j %u k %u", div,
					      j, k);
				zassert_equal(f.win.tag[k].on, want.on, "div %u j %u k %u", div, j,
					      k);
			}
			zassert_equal(f.win.vbus, ft_v(24.0f));
			p = pair_of(p.seq + 1U, f.win.seq, true);
		}
	}
}

/* Without a new pair the old one goes on (A, B); FOC_LATE_MAX in a row trip. */
ZTEST(foc_split, test_overrun)
{
	struct foc_cycle c;
	struct foc_fast f;
	struct foc_pair p = pair_of(1U, 0U, true);
	unsigned int div = 2U;
	unsigned int w = 0U;

	setup(&c, &f, div, false);
	/* Two windows in time. */
	for (unsigned int j = 0U; j < 2U * div; j++) {
		(void)fast(&f, &p, amps(0.1f, 0.0f));
	}
	zassert_equal(f.late, 0U);

	struct foc_pair stuck = f.pair;

	/* The slow step stalls: p no longer changes. */
	for (unsigned int j = 2U * div; w < FOC_LATE_MAX; j++) {
		struct foc_fast_out o = foc_cycle_fast(&f, &stuck, amps(0.1f, 0.0f), ft_v(24.0f));

		w += o.done;
		if (w < FOC_LATE_MAX) {
			zassert_equal(o.on, 1U, "j %u", j);
			zassert_true(same(o.duty, stuck.d[j & 1U]), "j %u", j);
		} else {
			zassert_equal(o.on, 0U, "j %u", j);
			zassert_true((f.win.faults & FOC_FAULT_LATE) != 0U);
		}
	}
	zassert_equal(f.late, FOC_LATE_MAX);
	zassert_equal(f.late_run, FOC_LATE_MAX);

	/* A late pair is taken but counted; the fault holds until acknowledged. */
	p = pair_of(stuck.seq + 1U, f.win.seq - 2U, true);
	for (unsigned int j = 0U; j < div; j++) {
		struct foc_fast_out o = foc_cycle_fast(&f, &p, amps(0.1f, 0.0f), ft_v(24.0f));

		zassert_equal(o.on, 0U);
	}
	zassert_equal(f.late, FOC_LATE_MAX + 1U);
	zassert_equal(f.pair.seq, p.seq);

	/* Acknowledged: an off pair answering the window that reported it. */
	p = pair_of(p.seq + 1U, f.win.seq, false);
	for (unsigned int j = 0U; j < div; j++) {
		(void)foc_cycle_fast(&f, &p, amps(0.1f, 0.0f), ft_v(24.0f));
	}
	zassert_equal(f.faults, 0U);
	zassert_equal(f.late_run, 0U);
	zassert_equal(f.win.faults, 0U);
}

/* A fault switches off in its own period and is reported until a pair has seen it. */
ZTEST(foc_split, test_fault_latch)
{
	const unsigned int div = 3U;
	const struct foc_abc bad[] = {amps(3.5f, 0.0f), amps(0.0f, -3.5f)};

	for (size_t b = 0; b < ARRAY_SIZE(bad) + 2U; b++) {
		struct foc_cycle c;
		struct foc_fast f;
		struct foc_pair p = pair_of(1U, 0U, true);
		float vbus = 24.0f;
		struct foc_abc i = amps(0.1f, 0.0f);

		setup(&c, &f, div, false);
		for (unsigned int j = 0U; j < 2U * div; j++) {
			(void)fast(&f, &p, i);
		}
		/* Mid-window. */
		(void)fast(&f, &p, i);
		if (b < ARRAY_SIZE(bad)) {
			i = bad[b];
		} else if (b == ARRAY_SIZE(bad)) {
			vbus = 31.0f;
		} else {
			foc_fast_trip(&f, FOC_FAULT_EXT);
		}

		struct foc_fast_out o = foc_cycle_fast(&f, &p, i, ft_v(vbus));
		uint32_t trip_win = f.win.seq + 1U;

		zassert_equal(o.on, 0U, "case %zu", b);
		zassert_true(same(o.duty, half));
		i = amps(0.1f, 0.0f);
		vbus = 24.0f;
		/* Pairs that have not seen it (they answer older windows) stay off. */
		for (unsigned int j = 0U; j < 3U * div; j++) {
			o = foc_cycle_fast(&f, &p, i, ft_v(vbus));
			zassert_equal(o.on, 0U, "case %zu j %u", b, j);
			if (o.done != 0U) {
				zassert_true(f.win.faults != 0U);
				p = pair_of(p.seq + 1U, trip_win - 1U, true);
			}
		}
		/* The slow step saw it: off pair answering that window; then on again. */
		p = pair_of(p.seq + 1U, trip_win, false);
		do {
			o = foc_cycle_fast(&f, &p, i, ft_v(vbus));
		} while (o.done == 0U);
		zassert_equal(f.faults, 0U, "case %zu", b);
		zassert_equal(f.win.faults, 0U);
		p = pair_of(p.seq + 1U, f.win.seq, true);
		do {
			o = fast(&f, &p, i);
		} while (o.done == 0U);
		zassert_equal(o.on, 1U, "case %zu", b);
	}
}

/* Fast and slow together: the controller states, faults through the window, restart. */
ZTEST(foc_split, test_slow_states)
{
	const unsigned int div = 2U;
	struct foc_cycle c;
	struct foc_fast f;
	struct foc_pair p = {0};
	struct foc_status st = {0};
	struct foc_cmd cmd = {.state = FOC_STATE_ALIGN, .i_ref = {.d = ft_i(1.0f)}, .pll_hold = 1U};
	unsigned int on = 0U;

	setup(&c, &f, div, false);
	for (unsigned int j = 0U; j < 20U * div; j++) {
		struct foc_fast_out o = foc_cycle_fast(&f, &p, amps(0.0f, 0.0f), ft_v(24.0f));

		if (o.done != 0U) {
			foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
			zassert_equal(p.win, f.win.seq);
			zassert_equal(p.seq, st.seq);
		}
		on += o.on;
		/* Off for the first two windows (no pair, then the ALIGN pair in flight). */
		zassert_equal(o.on, (j >= 2U * div - 1U) ? 1U : 0U, "j %u", j);
	}
	zassert_equal(st.state, FOC_STATE_ALIGN);
	zassert_equal(st.seq, 20U);
	/* Without injection both sets are the same voltage. */
	zassert_true(same(p.d[0], p.d[1]));
	zassert_false(same(p.d[0], half));
	zassert_equal(f.late, 0U);

	/* Break: off now, FAULT at the window's end. */
	foc_fast_trip(&f, FOC_FAULT_EXT);

	struct foc_fast_out o = foc_cycle_fast(&f, &p, amps(0.0f, 0.0f), ft_v(24.0f));

	zassert_equal(o.on, 0U);
	for (unsigned int j = 0U; j < 4U * div; j++) {
		o = foc_cycle_fast(&f, &p, amps(0.0f, 0.0f), ft_v(24.0f));
		if (o.done != 0U) {
			foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
		}
		zassert_equal(o.on, 0U);
	}
	zassert_equal(st.state, FOC_STATE_FAULT);
	zassert_equal(st.faults, FOC_FAULT_EXT);
	zassert_equal(f.faults, 0U, "acknowledged");

	/* STOP clears; ALIGN runs again. */
	cmd.state = FOC_STATE_STOP;
	for (unsigned int j = 0U; j < 2U * div; j++) {
		o = foc_cycle_fast(&f, &p, amps(0.0f, 0.0f), ft_v(24.0f));
		if (o.done != 0U) {
			foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
		}
	}
	zassert_equal(st.state, FOC_STATE_STOP);
	zassert_equal(st.faults, 0U);
	cmd.state = FOC_STATE_ALIGN;
	for (unsigned int j = 0U; j < 4U * div; j++) {
		o = foc_cycle_fast(&f, &p, amps(0.0f, 0.0f), ft_v(24.0f));
		if (o.done != 0U) {
			foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
		}
	}
	zassert_equal(o.on, 1U);
	zassert_equal(st.state, FOC_STATE_ALIGN);
}

/* Applied alpha/beta voltage of a Q16 duty set. */
static void volts(struct foc_duty_q16 d, float *a, float *b)
{
#if FT_FIXED
	struct foc_ab v = foc_duty_to_ab(d, ft_v(24.0f));
#else
	struct foc_ab v =
		foc_duty_to_ab((struct foc_abc){foc_duty_from_q16(d.a), foc_duty_from_q16(d.b),
						foc_duty_from_q16(d.c)},
			       24.0f);
#endif
	*a = ft_si_v(v.alpha);
	*b = ft_si_v(v.beta);
}

/* HF_LOCK: A and B differ by twice the injection, along the axis; the lock holds. */
ZTEST(foc_split, test_slow_hfi_pair)
{
	for (unsigned int div = 2U; div <= 3U; div++) {
		struct foc_cycle c;
		struct foc_fast f;
		struct foc_pair p = {0};
		struct foc_status st = {0};
		struct foc_cmd cmd = {.state = FOC_STATE_HF_LOCK, .hf_meas = 1U};

		setup(&c, &f, div, true);
		for (unsigned int j = 0U; j < 10U * div; j++) {
			struct foc_fast_out o =
				foc_cycle_fast(&f, &p, amps(0.0f, 0.0f), ft_v(24.0f));

			if (o.done != 0U) {
				foc_cycle_slow(&c, &cmd, &f.win, &st, &p);
			}
		}
		zassert_equal(st.state, FOC_STATE_HF_LOCK);
		zassert_equal(ft_si_pu(st.hf_level), 1.0f);

		float aa, ab, ba, bb;

		volts(p.d[0], &aa, &ab);
		volts(p.d[1], &ba, &bb);

		float th = ft_si_ang(c.pm[p.seq % FOC_PAIR_HIST].axis);
		float dpar = 0.5f * ((aa - ba) * cosf(th) + (ab - bb) * sinf(th));
		float dperp = 0.5f * (-(aa - ba) * sinf(th) + (ab - bb) * cosf(th));

		zassert_within(dpar, 1.5f, 0.01f, "div %u: %f", div, (double)dpar);
		zassert_within(dperp, 0.0f, 0.01f, "div %u: %f", div, (double)dperp);
		/* No current (no plant): no response, no error. */
		zassert_equal(st.hf_eps, 0);
		zassert_true(st.hf_n > 0U);
	}
}

ZTEST_SUITE(foc_split, NULL, NULL, NULL, NULL, NULL);
