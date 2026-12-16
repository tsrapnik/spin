/*
 * SPDX-License-Identifier: MIT
 *
 * Double tap on the motor housing, see touch.h.
 *
 * Front end: per PWM period the tap capacitor moves the charge
 * C_m (dV_h - 2 V_f - v_out) into R_L || C_L, so
 * v_out = k (dV_h - 2 V_f) / (1 + k) with k = R_L f_pwm C_m, and
 * dV_h = v_out (1 + k) / k + 2 V_f. The ratio r = dV_h / V_bus does not
 * depend on the bus voltage.
 *
 * Detector: r is averaged over the last TOUCH_WIN_US (one mains period: hum
 * on an unearthed board cancels), that is over TOUCH_WIN_US / mean step
 * samples. The released level is not constant: it moves by a few percent
 * with the rotor angle, the motor current and the application (bench,
 * docs/LOG.md v4). So a touch is a dip against a local reference: the
 * reference follows the mean within TOUCH_REF_US and stays while touched. A
 * touch starts TOUCH_ON_PPM below it and ends TOUCH_OFF_PPM below it, or
 * when TOUCH_REC_PPM of the dip is recovered. A touch longer than
 * TOUCH_LONG_US is not a tap: its level becomes the reference (a grab, a
 * level change). A touch of TOUCH_TAP_MIN_US..TOUCH_TAP_MAX_US is a tap. The
 * first tap must start after TOUCH_QUIET_US without a touch
 * (TOUCH_QUIET_EVENT_US after a double tap); a second tap starting within
 * TOUCH_GAP_MAX_US of its end reports when it is released.
 * So three or more taps in a row are one event, and a hand that turns the
 * rotor, gripping again and again, is none. Above TOUCH_I_MAX_UA a hand
 * forces the rotor and the pump output rises: nothing is evaluated.
 *
 * Integers only, so the fixed-point build links no float. The ratio is
 * Q24 (resolution 6e-8, as fine as a float near 1), comparisons against
 * the reference are exact products, times are whole microseconds: on the
 * bench recordings the events are those of the former float detector
 * (tests/touch).
 */

#include <string.h>

#include "touch.h"

#define PPM 1000000

/* a / b rounded to nearest (half away from zero), b > 0. */
static int64_t div_round(int64_t a, int64_t b)
{
	return (a >= 0) ? (a + b / 2) / b : -((-a + b / 2) / b);
}

static int32_t sat32(int64_t x)
{
	return (x > INT32_MAX) ? INT32_MAX : (x < INT32_MIN) ? INT32_MIN : (int32_t)x;
}

static int32_t clamp32(int32_t x, int32_t lo, int32_t hi)
{
	return (x < lo) ? lo : (x > hi) ? hi : x;
}

void touch_init(struct touch *t, uint32_t f_pwm_hz, uint32_t rl_ohm, uint32_t cm_pf, int32_t vd_uv)
{
	/* k = R_L f_pwm C_m = prod / 1e12; (1 + k) / k = 1 + 1e12 / prod. */
	uint64_t prod;
	bool big = __builtin_mul_overflow((uint64_t)rl_ohm * f_pwm_hz, (uint64_t)cm_pf, &prod);

	memset(t, 0, sizeof(*t));
	/* k < 0.001 (or a negative diode drop) disables the detector: touch_ratio() returns -1. */
	if (vd_uv >= 0 && (big || prod >= 1000000000U)) {
		t->g = TOUCH_ONE +
		       (big ? 0 : (int64_t)(((uint64_t)TOUCH_ONE * 1000000000000U) / prod));
	}
	t->vd = vd_uv;
	t->t_gap = TOUCH_QUIET_US;
}

void touch_reset(struct touch *t)
{
	int64_t g = t->g;
	int32_t vd = t->vd;

	memset(t, 0, sizeof(*t));
	t->g = g;
	t->vd = vd;
	t->t_gap = TOUCH_QUIET_US;
}

int32_t touch_ratio(const struct touch *t, int32_t vout_uv, int32_t vbus_mv)
{
	if (t->g == 0 || vbus_mv < TOUCH_VBUS_MIN_MV) {
		return -1;
	}

	/* r = (v_out (1 + k) / k + V_d) / V_bus; at most 1e7 * 2^34 + 2^55: no overflow. */
	int64_t swing =
		(int64_t)clamp32(vout_uv, 0, TOUCH_VOUT_MAX_UV) * t->g + (int64_t)t->vd * TOUCH_ONE;

	return sat32(div_round(swing, (int64_t)vbus_mv * 1000));
}

int32_t touch_vout(const struct touch *t, int32_t r, int32_t vbus_mv)
{
	if (t->g == 0) {
		return 0;
	}

	/* v_out = (r V_bus - V_d) k / (1 + k); V_bus up to 1 kV, r < 2^31: below 2^61. */
	int64_t v = (int64_t)clamp32(r, 0, INT32_MAX) * clamp32(vbus_mv, 0, 1000000) * 1000 -
		    (int64_t)t->vd * TOUCH_ONE;

	return clamp32(sat32(div_round(v, t->g)), 0, TOUCH_VOUT_MAX_UV);
}

void touch_pause(struct touch *t)
{
	t->fill = 0U;
	t->idx = 0U;
	t->t_gate = 0U;
	t->have_base = false;
	t->touched = false;
	t->first = false;
	t->t_gap = TOUCH_QUIET_US;
}

bool touch_step(struct touch *t, int32_t vout_uv, int32_t vbus_mv, int32_t i_ua, bool gate,
		uint32_t dt_us)
{
	int32_t x = touch_ratio(t, vout_uv, vbus_mv);

	if (x < 0 || dt_us == 0U || dt_us >= 1000000U) {
		return false;
	}
	if (!gate) {
		touch_pause(t);
		return false;
	}
	if (i_ua <= -TOUCH_I_MAX_UA || i_ua >= TOUCH_I_MAX_UA) {
		/* A hand on the rotor: start again, and from a quiet time. */
		touch_pause(t);
		t->t_gap = 0U;
		return false;
	}
	if (t->t_gate < TOUCH_SETTLE_US) {
		t->t_gate += dt_us;
		return false;
	}

	/* Moving mean over the samples that cover TOUCH_WIN_US at the mean step. */
	int32_t dt_ns = (int32_t)(dt_us * 1000U);

	t->dt = (t->dt > 0U) ? (uint32_t)((int32_t)t->dt + (dt_ns - (int32_t)t->dt) / 50)
			     : (uint32_t)dt_ns;

	uint32_t n = (TOUCH_WIN_US * 1000U + t->dt / 2U) / t->dt;

	n = (n >= TOUCH_WIN_MAX) ? TOUCH_WIN_MAX : (n >= 1U) ? n : 1U;
	t->win[t->idx] = x;
	t->idx = (t->idx + 1U) % TOUCH_WIN_MAX;
	if (t->fill < TOUCH_WIN_MAX) {
		t->fill++;
	}
	if (t->fill < n) {
		return false;
	}

	int64_t sum = 0;

	for (unsigned int i = 0U, k = t->idx; i < n; i++) {
		k = (k + TOUCH_WIN_MAX - 1U) % TOUCH_WIN_MAX;
		sum += t->win[k];
	}
	t->r = (int32_t)div_round(sum, n);

	if (!t->have_base) {
		t->base = t->r;
		t->have_base = true;
		return false;
	}

	if (!t->touched) {
		if ((int64_t)t->r * PPM < (int64_t)t->base * (PPM - TOUCH_ON_PPM)) {
			t->touched = true;
			t->t_touch = 0U;
			t->min = t->r;
			t->quiet = t->t_gap >= TOUCH_QUIET_US;
			return false;
		}
		uint32_t a = (dt_us < TOUCH_REF_US) ? dt_us : TOUCH_REF_US;

		t->base += (int32_t)div_round((int64_t)(t->r - t->base) * a, TOUCH_REF_US);
		t->t_gap = (t->t_gap + dt_us < TOUCH_QUIET_US) ? t->t_gap + dt_us : TOUCH_QUIET_US;
		if (t->t_gap > TOUCH_GAP_MAX_US) {
			t->first = false;
		}
		return false;
	}

	t->t_touch += dt_us;
	t->min = (t->r < t->min) ? t->r : t->min;
	if (t->t_touch > TOUCH_LONG_US) {
		/* Not a tap: a grab, or the level moved. Go on from here. */
		t->base = t->r;
		t->touched = false;
		t->first = false;
		t->t_gap = 0U;
		return false;
	}
	if ((int64_t)t->r * PPM <= (int64_t)t->base * (PPM - TOUCH_OFF_PPM) &&
	    (int64_t)(t->r - t->min) * PPM <= (int64_t)TOUCH_REC_PPM * (t->base - t->min)) {
		return false;
	}

	/* Released. */
	bool tap = t->t_touch >= TOUCH_TAP_MIN_US && t->t_touch <= TOUCH_TAP_MAX_US;
	bool event = tap && t->first;

	t->touched = false;
	/* A second tap never starts a new pair: it began too soon after the first. */
	t->first = tap && t->quiet && !event;
	/* The next double tap may follow sooner than a first one after other touches. */
	t->t_gap = event ? TOUCH_QUIET_US - TOUCH_QUIET_EVENT_US : 0U;
	/* Released by the recovery with the level lower than before: not a new dip. */
	int32_t lim = sat32((int64_t)t->r * PPM / (PPM - TOUCH_OFF_PPM));

	t->base = (lim < t->base) ? lim : t->base;
	return event;
}
