/*
 * SPDX-License-Identifier: MIT
 *
 * Out-of-line fixed-point primitives of pmsm/foc_fixed.h: division, square
 * roots, gain construction and the arctangent.
 */

#include <stdbool.h>
#include <stdint.h>

#include <pmsm/foc_fixed.h>

/* |x| of an int64_t as uint64_t (INT64_MIN included). */
static uint64_t mag64(int64_t x)
{
	return (x < 0) ? (uint64_t)0 - (uint64_t)x : (uint64_t)x;
}

/* \p q (a magnitude) with the sign \p neg, saturated to +-FOC_Q_MAX. */
static foc_q signed_sat(uint64_t q, bool neg)
{
	foc_q r = (q > (uint64_t)FOC_Q_MAX) ? FOC_Q_MAX : (foc_q)q;

	return neg ? -r : r;
}

foc_q foc_q_div(foc_q a, foc_q b)
{
	bool neg = (a < 0) != (b < 0);
	uint64_t ua = mag64(a);
	uint64_t ub = mag64(b);

	if (ub == 0U) {
		return (a == 0) ? 0 : signed_sat(UINT64_MAX, a < 0);
	}
	/* ua <= 2^31: ua 2^28 < 2^60, no overflow; round to nearest. */
	return signed_sat(((ua << FOC_Q_FRAC) + (ub >> 1)) / ub, neg);
}

int64_t foc_i64_muldiv(int64_t a, int64_t b, int64_t c)
{
	bool neg = (a < 0) != (b < 0);
	uint64_t ua = mag64(a), ub = mag64(b), uc = mag64(c);

	if (c < 0) {
		neg = !neg;
	}
	if (ua == 0U || ub == 0U) {
		return 0;
	}
	if (uc == 0U) {
		return neg ? INT64_MIN + 1 : INT64_MAX;
	}

	/* 128-bit product from 32-bit halves. */
	uint64_t al = ua & 0xffffffffU, ah = ua >> 32, bl = ub & 0xffffffffU, bh = ub >> 32;
	uint64_t ll = al * bl, lh = al * bh, hl = ah * bl, hh = ah * bh;
	uint64_t mid = (ll >> 32) + (lh & 0xffffffffU) + (hl & 0xffffffffU);
	uint64_t lo = (ll & 0xffffffffU) | (mid << 32);
	uint64_t hi = hh + (lh >> 32) + (hl >> 32) + (mid >> 32);

	if (hi >= uc) {
		return neg ? INT64_MIN + 1 : INT64_MAX; /* The quotient needs more than 64 bits. */
	}

	/* Restoring division of hi:lo by uc, remainder kept below uc (hi < uc). */
	uint64_t q = 0U, r = hi;

	for (int k = 63; k >= 0; k--) {
		bool top = (r >> 63) != 0U;

		r = (r << 1) | ((lo >> k) & 1U);
		q <<= 1;
		if (top || r >= uc) {
			r -= uc;
			q |= 1U;
		}
	}
	/* Round to nearest: r >= uc / 2, without overflowing 2 r. */
	if (r >= uc - r) {
		q++;
	}
	if (q > (uint64_t)INT64_MAX) {
		return neg ? INT64_MIN + 1 : INT64_MAX;
	}
	return neg ? -(int64_t)q : (int64_t)q;
}

/* 1 / sqrt(x) at the middle of [k / 8, (k + 1) / 8), k = 8..31, Q2.30. */
static const uint32_t rsqrt_tab[24] = {
	1041682578U, 985333074U, 937238702U, 895562589U, 858993459U, 826566842U,
	797555404U,  771398898U, 747657839U, 725981977U, 706088274U, 687745184U,
	670761200U,  654976372U, 640255922U, 626485368U, 613566757U, 601415717U,
	589959130U,  579133272U, 568882316U, 559157115U, 549914212U, 541115017U,
};

/*
 * 1 / sqrt(t 2^-30) in Q2.30 for t in [2^30, 2^32): the table, then Newton
 * steps r = r (3 - t r^2) / 2. Each step about squares the relative error
 * (3 % -> 1.4e-3 -> 2.7e-6 -> 1e-9, the last limited by 32 bits) and, up to
 * the truncation of the products, ends below the true value.
 */
static uint32_t rsqrt_q30(uint32_t t, int steps)
{
	uint32_t r = rsqrt_tab[(t >> 27) - 8U];

	for (int k = 0; k < steps; k++) {
		uint32_t r2 = (uint32_t)(((uint64_t)r * r) >> 30);
		uint32_t tr2 = (uint32_t)(((uint64_t)t * r2) >> 30);

		r = (uint32_t)(((uint64_t)r * ((3U << 30) - tr2)) >> 31);
	}
	return r;
}

/*
 * sqrt(v) for 0 < v < 2^63 from \p steps Newton steps, without correction:
 * normalise to u = v 4^k in [2^62, 2^64); the top 32 bits are t 2^-30 in
 * [1, 4); sqrt(u) ~ t r. Sets *rs = r and *k2 = k.
 */
static uint64_t sqrt_newton(uint64_t v, int steps, uint32_t *rs, int *k2)
{
	int n = __builtin_clzll(v) & ~1;
	uint32_t t = (uint32_t)((v << n) >> 32);
	uint32_t r = rsqrt_q30(t, steps);

	*rs = r;
	*k2 = n / 2;
	/* t r 2^-29 = sqrt(t 2^-30) 2^31 ~ sqrt(u); y < 2^31.5, (y + 1)^2 < 2^64. */
	return (((uint64_t)t * r) >> 29) >> (n / 2);
}

/*
 * floor(sqrt(v)) for v < 2^63, without division: three Newton steps, then
 * an exact correction (at most 5 steps, 0.26 on average over random inputs;
 * tests/lib/foc_fixed test_arith checks against the digit-by-digit method).
 */
static uint64_t isqrt64(uint64_t v)
{
	if (v == 0U) {
		return 0U;
	}

	uint32_t r;
	int k2;
	uint64_t y = sqrt_newton(v, 3, &r, &k2);

	while (y * y > v) {
		y--;
	}
	while ((y + 1U) * (y + 1U) <= v) {
		y++;
	}
	return y;
}

uint64_t foc_i64_sqrt(int64_t x)
{
	return (x > 0) ? isqrt64((uint64_t)x) : 0U;
}

foc_q foc_q_sqrt(foc_q x)
{
	if (x <= 0) {
		return 0;
	}
	/* sqrt(x 2^-28) 2^28 = sqrt(x 2^28) for the raw x < 2^31: below 2^29.5, fits. */
	return (foc_q)isqrt64((uint64_t)x << FOC_Q_FRAC);
}

foc_q foc_q_sqrt_approx(foc_q x)
{
	if (x <= 0) {
		return 0;
	}

	uint32_t r;
	int k2;

	return (foc_q)sqrt_newton((uint64_t)x << FOC_Q_FRAC, 3, &r, &k2);
}

struct foc_q_gain foc_q_inv_mag(foc_q a, foc_q b, foc_q *mag)
{
	uint64_t ua = mag64(a);
	uint64_t ub = mag64(b);
	uint64_t s = ua * ua + ub * ub; /* < 2^63 */

	if (s == 0U) {
		*mag = 0;
		return FOC_Q_GAIN_MAX;
	}

	uint32_t r;
	int k2;

	*mag = signed_sat(sqrt_newton(s, 2, &r, &k2), false);
	/*
	 * |v| = sqrt(s) 2^-28 with sqrt(s) ~ 2^61 / r 2^-k2 (sqrt_newton), so
	 * 1 / |v| = r 2^(k2 - 33): r in (2^29, 2^30], shift 33 - k2 in [2, 33].
	 * r - 2: the truncated products can leave r up to ~1e-9 high; this keeps
	 * the gain below 1 / |v| (a normalised vector inside the unit circle).
	 */
	return (struct foc_q_gain){.m = (int32_t)(r - 2U), .sh = (uint8_t)(33 - k2)};
}

/* The general path of foc_q_gmul() out of line (see foc_q_gmul_sh_()). */
foc_q foc_q_gmul_slow_(int32_t m, int32_t x, unsigned int sh)
{
	return foc_q_gmul_gen_(m, x, sh);
}

foc_q foc_q_mag(foc_q a, foc_q b)
{
	uint64_t ua = mag64(a);
	uint64_t ub = mag64(b);

	/* Each square at most 2^62: the sum fits in 63 bits. */
	return signed_sat(isqrt64(ua * ua + ub * ub), false);
}

struct foc_q_gain foc_q_gain_ratio(int64_t num, int64_t den)
{
	bool neg = (num < 0) != (den < 0);
	uint64_t a = mag64(num);
	uint64_t b = mag64(den);

	if (a == 0U) {
		return FOC_Q_GAIN_ZERO;
	}
	if (b == 0U || a / b >= ((uint64_t)1 << 30)) {
		return (struct foc_q_gain){.m = neg ? -INT32_MAX : INT32_MAX, .sh = 1};
	}

	/*
	 * Long division: m = floor(a 2^sh / b) one bit at a time, until m has
	 * 31 bits (m >= 2^30) or sh reaches 62. r < b <= 2^63, so 2 r fits.
	 * sh starts at 1: the integer part is below 2^30, so m stays below 2^31.
	 */
	uint64_t m = a / b;
	uint64_t r = a % b;
	unsigned int sh = 0U;

	while (sh < 62U && (sh == 0U || m < ((uint64_t)1 << 30))) {
		bool carry = r >= b - r; /* 2 r >= b, without overflow */

		r = carry ? r - (b - r) : 2U * r;
		m = 2U * m + (carry ? 1U : 0U);
		sh++;
	}
	/* Round to nearest with the next bit. */
	if (r >= b - r) {
		m++;
		if (m >= ((uint64_t)1 << 31)) {
			if (sh == 1U) {
				/* Rounded up to 2^30: one step past the largest gain. */
				return (struct foc_q_gain){.m = neg ? -INT32_MAX : INT32_MAX,
							   .sh = 1};
			}
			m >>= 1;
			sh--;
		}
	}
	if (m == 0U) {
		return FOC_Q_GAIN_ZERO;
	}
	return (struct foc_q_gain){.m = neg ? -(int32_t)m : (int32_t)m, .sh = (uint8_t)sh};
}

foc_ang foc_q_atan2(foc_q y, foc_q x)
{
	if (x == 0 && y == 0) {
		return 0U;
	}

	/* Left half-plane: rotate by half a turn (negate both, in 64 bits for INT32_MIN). */
	int64_t xx = x;
	int64_t yy = y;
	uint32_t z = 0U;

	if (xx < 0) {
		xx = -xx;
		yy = -yy;
		z = FOC_ANG_HALF;
	}

	/*
	 * Normalise so that the larger component is in [2^28, 2^29): the
	 * CORDIC gain (1.65) and the 45 degree rotation then stay below 2^31,
	 * and small vectors keep all their bits.
	 */
	uint64_t big = (uint64_t)xx > mag64(yy) ? (uint64_t)xx : mag64(yy);
	int n = 0;

	while (big >= ((uint64_t)1 << 29)) {
		big >>= 1;
		n--;
	}
	while (big < ((uint64_t)1 << 28)) {
		big <<= 1;
		n++;
	}

	int32_t cx = (int32_t)((n >= 0) ? xx * ((int64_t)1 << n) : xx >> -n);
	int32_t cy = (int32_t)((n >= 0) ? yy * ((int64_t)1 << n) : yy >> -n);

	/* Vectoring mode: rotate (cx, cy) onto the x axis, summing the steps. */
	for (int i = 0; i < FOC_Q_ATAN_N; i++) {
		int32_t tx = cx;

		if (cy > 0) {
			cx += cy >> i;
			cy -= tx >> i;
			z += foc_q_atan_tab[i];
		} else {
			cx -= cy >> i;
			cy += tx >> i;
			z -= foc_q_atan_tab[i];
		}
	}
	return z;
}
