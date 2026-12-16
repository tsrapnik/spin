/*
 * SPDX-License-Identifier: MIT
 *
 * Simulated power stage: API contract (timing, duty handling, offsets,
 * break) against the plant behind it.
 */

#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <pmsm/foc.h>
#include <pmsm/power_stage.h>
#include <pmsm/power_stage_sim.h>

#include "ps_test.h"

#define VBUS 24.0f

/* Q16 duty of \p x (0..1). */
#define Q(x) foc_q16_from_duty(x)

/* What the recording callback saw. */
struct rec {
	unsigned int n;
	struct power_stage_sample last;
	unsigned int brk; /* Samples with POWER_STAGE_FLAG_BREAK. */
	const struct device *dev;
	struct foc_duty_q16 duty; /* Set every cycle if set_duty is true. */
	bool set_duty;
};

static struct rec rec;

static void record(const struct device *dev, const struct power_stage_sample *s, void *user)
{
	struct rec *r = user;

	r->n++;
	r->last = *s;
	r->dev = dev;
	if ((s->flags & POWER_STAGE_FLAG_BREAK) != 0U) {
		r->brk++;
	}
	if (r->set_duty) {
		power_stage_set_duty(dev, r->duty.a, r->duty.b, r->duty.c);
	}
}

static struct plant plant_copy(const struct device *dev)
{
	k_spinlock_key_t key;
	struct plant p = *power_stage_sim_lock(dev, &key);

	power_stage_sim_unlock(dev, key);
	return p;
}

/* Value of current count \p c, A. */
static float amps(int16_t c)
{
	return (float)c * (float)power_stage_get_info(ps_manual)->current_lsb_ua * 1e-6f;
}

/* Half a current count, A: the quantisation error of a sample. */
static float half_lsb(void)
{
	return (float)power_stage_get_info(ps_manual)->current_lsb_ua * 0.5e-6f;
}

static void run(unsigned int n)
{
	zassert_ok(power_stage_sim_run(ps_manual, n));
}

static void before(void *f)
{
	ARG_UNUSED(f);
	ps_test_reset(ps_manual);
	rec = (struct rec){0};
	zassert_ok(power_stage_register_cb(ps_manual, record, &rec));
}

static void after(void *f)
{
	ARG_UNUSED(f);
	ps_test_reset(ps_manual);
}

ZTEST(power_stage_sim, test_info)
{
	const struct power_stage_info *info = power_stage_get_info(ps_manual);

	zassert_equal(info->ts_ns, 50000U);
	/* 0.95 * 65536 = 62259.2 */
	zassert_equal(info->max_duty, 62259U);
	zassert_equal(info->duty_delay, 1U);
	zassert_equal(info->dead_time_ns, 0U);
	/* Binding defaults. */
	zassert_equal(info->current_lsb_ua, 1000U);
	zassert_equal(info->vbus_lsb_uv, 1000U);
	zassert_equal(POWER_STAGE_Q16_PERMILLE(500), 32768U);
	zassert_equal(POWER_STAGE_Q16_PERMILLE(1000), 65535U);
}

/* One callback per cycle, with the plant's sample, whether the outputs are on or off. */
ZTEST(power_stage_sim, test_callback_every_cycle)
{
	uint64_t c0 = power_stage_sim_cycles(ps_manual);

	run(10U);
	zassert_equal(rec.n, 10U);
	zassert_equal(rec.dev, ps_manual);
	zassert_equal(power_stage_sim_cycles(ps_manual) - c0, 10U);
	zassert_equal(rec.last.vbus, 24000U);
	zassert_equal(rec.last.flags, 0U);

	zassert_ok(power_stage_enable(ps_manual));
	run(10U);
	zassert_equal(rec.n, 20U);
}

/* The sample is the plant state before the period, the currents are its phase currents. */
ZTEST(power_stage_sim, test_sample_matches_plant)
{
	rec.duty = (struct foc_duty_q16){.a = Q(0.6f), .b = Q(0.45f), .c = Q(0.45f)};
	rec.set_duty = true;
	zassert_ok(power_stage_enable(ps_manual));
	run(50U);

	struct plant p = plant_copy(ps_manual);
	struct plant_sample want = plant_sample(&p);
	float tol = half_lsb() * 1.0001f;

	run(1U);
	zassert_within(amps(rec.last.ia), want.ia, tol);
	zassert_within(amps(rec.last.ib), want.ib, tol);
	zassert_within(amps(rec.last.ic), want.ic, tol);
	zassert_true(amps(rec.last.ia) > 0.1f, "no current with the outputs on: %d counts",
		     rec.last.ia);
}

/* A duty written in cycle k is applied in the period after cycle k + delay. */
ZTEST(power_stage_sim, test_duty_delay)
{
	const struct foc_duty_q16 d = {.a = Q(0.7f), .b = Q(0.4f), .c = Q(0.5f)};

	zassert_ok(power_stage_enable(ps_manual));
	run(3U);

	/* Cycle k: the callback sets d. */
	rec.duty = d;
	rec.set_duty = true;
	run(1U);
	zassert_equal(plant_copy(ps_manual).applied.a, 0.5f, "applied without delay");

	run(1U);
	struct plant p = plant_copy(ps_manual);

	zassert_equal(p.applied.a, foc_duty_from_q16(d.a));
	zassert_equal(p.applied.b, foc_duty_from_q16(d.b));
	zassert_equal(p.applied.c, foc_duty_from_q16(d.c));
}

/* The duty holds when not set again, as a compare register does. */
ZTEST(power_stage_sim, test_duty_holds)
{
	zassert_ok(power_stage_enable(ps_manual));
	power_stage_set_duty(ps_manual, 39322U, POWER_STAGE_DUTY_HALF, 26214U);
	run(5U);
	zassert_equal(plant_copy(ps_manual).applied.a, 39322.0f / 65536.0f);
	zassert_equal(plant_copy(ps_manual).applied.c, 26214.0f / 65536.0f);
}

/* Duties are clamped to [65536 - max_duty, max_duty]. */
ZTEST(power_stage_sim, test_duty_clamp)
{
	const uint16_t hi = power_stage_get_info(ps_manual)->max_duty;
	const uint16_t lo = (uint16_t)(65536U - hi);
	const struct {
		uint16_t in, out;
	} v[] = {
		{0U, lo},           {65535U, hi},
		{lo, lo},           {hi, hi},
		{lo - 1U, lo},      {hi + 1U, hi},
		{lo + 1U, lo + 1U}, {POWER_STAGE_DUTY_HALF, POWER_STAGE_DUTY_HALF},
		{19661U, 19661U},
	};

	zassert_ok(power_stage_enable(ps_manual));
	for (size_t i = 0; i < ARRAY_SIZE(v); i++) {
		power_stage_set_duty(ps_manual, v[i].in, POWER_STAGE_DUTY_HALF, v[i].in);
		run(2U);

		struct plant p = plant_copy(ps_manual);

		zassert_equal(p.applied.a, foc_duty_from_q16(v[i].out), "in %u: %f", v[i].in,
			      (double)p.applied.a);
		zassert_equal(p.applied.c, foc_duty_from_q16(v[i].out));
		zassert_equal(p.applied.b, 0.5f);
	}
}

/* The clamp helper on its own, over the whole input range and the extreme limits. */
ZTEST(power_stage_sim, test_clamp_helper)
{
	const uint16_t lims[] = {32768U, 32769U, 62259U, 65534U, 65535U};

	for (size_t k = 0; k < ARRAY_SIZE(lims); k++) {
		uint16_t hi = lims[k];
		uint16_t lo = (uint16_t)(65536U - hi);

		for (uint32_t x = 0U; x <= UINT16_MAX; x++) {
			uint16_t y = power_stage_clamp_duty((uint16_t)x, hi);
			uint16_t want = (x < lo) ? lo : ((x > hi) ? hi : (uint16_t)x);

			zassert_equal(y, want, "x %u hi %u: %u", x, hi, y);
		}
	}
}

/* Outputs off: the plant coasts and the duty is ignored. */
ZTEST(power_stage_sim, test_outputs_off)
{
	rec.duty = (struct foc_duty_q16){.a = Q(0.9f), .b = Q(0.1f), .c = Q(0.5f)};
	rec.set_duty = true;
	run(100U);

	struct plant p = plant_copy(ps_manual);

	zassert_equal(p.id, 0.0);
	zassert_equal(p.iq, 0.0);
	zassert_equal(p.applied.a, 0.5f);
	zassert_within(p.t, 101.0 * 50e-6, 1e-9, "time advances while off");
}

/* Disable switches off at once and resets the duty; enable resumes at 0.5. */
ZTEST(power_stage_sim, test_disable)
{
	zassert_ok(power_stage_enable(ps_manual));
	power_stage_set_duty(ps_manual, Q(0.7f), Q(0.4f), Q(0.4f));
	run(40U);
	zassert_true(fabs(plant_copy(ps_manual).id) + fabs(plant_copy(ps_manual).iq) > 0.1);

	power_stage_disable(ps_manual);
	run(1U);
	zassert_equal(plant_copy(ps_manual).id, 0.0);

	zassert_ok(power_stage_enable(ps_manual));
	run(3U);

	struct plant p = plant_copy(ps_manual);

	zassert_equal(p.applied.a, 0.5f);
	zassert_equal(p.applied.b, 0.5f);
}

/* Callback changes and calibration need the outputs off. */
ZTEST(power_stage_sim, test_busy_when_on)
{
	zassert_ok(power_stage_enable(ps_manual));
	zassert_equal(power_stage_register_cb(ps_manual, NULL, NULL), -EBUSY);
	zassert_equal(power_stage_calibrate_offsets(ps_manual), -EBUSY);
	run(1U);
	zassert_equal(rec.n, 1U, "callback was replaced");
}

/* Calibration removes an injected sense offset. */
ZTEST(power_stage_sim, test_offset_calibration)
{
	/* Whole counts of the 1 mA default LSB, so calibration removes them exactly. */
	power_stage_sim_set_offset(ps_manual, 0.12f, -0.05f, 0.3f);
	run(1U);
	zassert_equal(rec.last.ia, 120);
	zassert_equal(rec.last.ib, -50);
	zassert_equal(rec.last.ic, 300);

	zassert_ok(power_stage_calibrate_offsets(ps_manual));
	run(1U);
	zassert_equal(rec.last.ia, 0);
	zassert_equal(rec.last.ib, 0);
	zassert_equal(rec.last.ic, 0);

	/* Calibrated offsets stay removed with current flowing. */
	zassert_ok(power_stage_enable(ps_manual));
	power_stage_set_duty(ps_manual, Q(0.6f), Q(0.45f), Q(0.45f));
	run(50U);

	struct plant p = plant_copy(ps_manual);
	struct plant_sample want = plant_sample(&p);
	float tol = half_lsb() * 1.0001f;

	run(1U);
	zassert_within(amps(rec.last.ia), want.ia, tol);
	zassert_within(amps(rec.last.ib), want.ib, tol);
	zassert_within(amps(rec.last.ic), want.ic, tol);
}

/* An offset beyond the sensing range is rejected; the old calibration stays. */
ZTEST(power_stage_sim, test_offset_out_of_range)
{
	power_stage_sim_set_offset(ps_manual, 2.0f, 0.0f, 0.0f);
	zassert_equal(power_stage_calibrate_offsets(ps_manual), -ERANGE);
	power_stage_sim_set_offset(ps_manual, NAN, 0.0f, 0.0f);
	zassert_equal(power_stage_calibrate_offsets(ps_manual), -ERANGE);

	power_stage_sim_set_offset(ps_manual, 0.0f, 0.0f, 0.0f);
	run(1U);
	zassert_equal(rec.last.ia, 0);
}

/* The break switches off at once, is reported in one sample, and blocks enable while active. */
ZTEST(power_stage_sim, test_break)
{
	zassert_ok(power_stage_enable(ps_manual));
	power_stage_set_duty(ps_manual, Q(0.7f), Q(0.4f), Q(0.4f));
	run(20U);

	power_stage_sim_brk(ps_manual, true);
	run(1U);
	zassert_equal(rec.brk, 1U);
	zassert_equal(rec.last.flags, POWER_STAGE_FLAG_BREAK);
	zassert_equal(plant_copy(ps_manual).id, 0.0, "outputs still on");
	zassert_equal(power_stage_enable(ps_manual), -EIO);

	run(5U);
	zassert_equal(rec.brk, 1U, "break reported more than once");
	zassert_equal(plant_copy(ps_manual).id, 0.0);

	power_stage_sim_brk(ps_manual, false);
	zassert_ok(power_stage_enable(ps_manual));
	power_stage_set_duty(ps_manual, Q(0.7f), Q(0.4f), Q(0.4f));
	run(20U);
	zassert_true(plant_copy(ps_manual).id > 0.1);
	zassert_equal(rec.brk, 1U);
}

/* Disable from the callback (the controller's fault path) acts in the same cycle. */
static void disable_in_cb(const struct device *dev, const struct power_stage_sample *s, void *user)
{
	ARG_UNUSED(s);
	ARG_UNUSED(user);
	power_stage_set_duty(dev, Q(0.9f), Q(0.1f), Q(0.1f));
	power_stage_disable(dev);
}

ZTEST(power_stage_sim, test_disable_in_callback)
{
	zassert_ok(power_stage_register_cb(ps_manual, disable_in_cb, NULL));
	zassert_ok(power_stage_enable(ps_manual));
	run(1U);

	struct plant p = plant_copy(ps_manual);

	zassert_equal(p.id, 0.0);
	zassert_equal(p.applied.a, 0.5f);
}

/* The timer instance runs on its own, in batches; manual stepping is refused. */
ZTEST(power_stage_sim, test_timer_source)
{
	struct rec r = {0};

	ps_test_reset(ps_timer);
	zassert_equal(power_stage_sim_run(ps_timer, 1U), -EBUSY);
	zassert_ok(power_stage_register_cb(ps_timer, record, &r));

	uint64_t c0 = power_stage_sim_cycles(ps_timer);

	k_msleep(100);

	uint64_t n = power_stage_sim_cycles(ps_timer) - c0;

	zassert_ok(power_stage_register_cb(ps_timer, NULL, NULL));
	/* 20 cycles per ms, run in batches of up to one kernel tick. */
	unsigned int batch = 20000U / CONFIG_SYS_CLOCK_TICKS_PER_SEC + 1U;

	zassert_true(n + batch >= 2000U && n <= 2000U + batch, "%u cycles in 100 ms",
		     (unsigned int)n);
	zassert_true(r.n + batch >= 2000U && r.n <= n);
	zassert_equal(r.dev, ps_timer);
}

ZTEST_SUITE(power_stage_sim, NULL, NULL, before, after, NULL);
