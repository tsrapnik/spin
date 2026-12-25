/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed-point FOC core (CONFIG_PMSM_FOC_FIXED): number formats and the
 * arithmetic primitives. Plain C99, integers only, no Zephyr dependencies.
 * Mirrors pmsm/foc.h (the float core); only one of the two is linked.
 *
 * Number formats:
 * - foc_q: per unit in Q3.28, an int32_t holding value * 2^28. Range
 *   +-8 bases, resolution 2^-28 (3.7e-9) of the base. The bases (current,
 *   voltage, speed and the derived ones) are compile-time constants from the
 *   devicetree; these primitives do not depend on them.
 * - foc_ang: electrical angle, a uint32_t with 2^32 = one turn. Sums and
 *   differences wrap for free; foc_ang_diff() reads a difference as signed.
 * - struct foc_q_gain: a constant set at init whose per-unit value is not
 *   bounded by the bases (PI gains, model coefficients), as a 31-bit
 *   mantissa and a right shift: value = m * 2^-sh. See foc_q_gain_ratio().
 *
 * Saturation instead of NaN/Inf: products, quotients and sums that can
 * leave the range saturate at +-FOC_Q_MAX (symmetric; INT32_MIN is accepted
 * as input but never returned). Plain + and - are fine where the operands
 * are known to stay well inside the range.
 *
 * Multiplications are 32 x 32 -> 64 bit (SMULL on Cortex-M33) and a shift;
 * no 64-bit division in the per-cycle helpers.
 */

#ifndef PMSM_FOC_FIXED_H_
#define PMSM_FOC_FIXED_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Helpers used in the per-cycle path. Forced inline: at -Os (Zephyr's
 * default) GCC otherwise keeps some of them as out-of-line calls.
 */
#ifndef FOC_INLINE
#if defined(__GNUC__) || defined(__clang__)
#define FOC_INLINE static inline __attribute__((always_inline))
#else
#define FOC_INLINE static inline
#endif
#endif

/**
 * \brief Fixed-point FOC core: primitives
 * \defgroup pmsm_foc_fixed Fixed-point primitives
 * \{
 */

/** \brief Per-unit value, Q3.28 in an int32_t. */
typedef int32_t foc_q;

/** \brief Electrical angle, 2^32 = one turn (wraps). */
typedef uint32_t foc_ang;

/** \brief Fraction bits of foc_q. */
#define FOC_Q_FRAC 28
/** \brief 1.0 as foc_q. */
#define FOC_Q_ONE  ((foc_q)1 << FOC_Q_FRAC)
/** \brief Largest foc_q (about 8); results saturate at +-FOC_Q_MAX. */
#define FOC_Q_MAX  INT32_MAX

/**
 * \brief Compile-time foc_q constant from a constant expression \p x,
 *        |x| < 8, rounded. Folds at compile time: no floating point in
 *        the code.
 */
#define FOC_Q(x) ((foc_q)((x) * 268435456.0 + (((x) < 0) ? -0.5 : 0.5)))

/** \brief Compile-time angle constant from \p x turns (any sign, wraps). */
#define FOC_ANG_TURNS(x) ((foc_ang)(int64_t)((x) * 4294967296.0 + (((x) < 0) ? -0.5 : 0.5)))

/** \brief Half a turn (pi). */
#define FOC_ANG_HALF    0x80000000U
/** \brief A quarter turn (pi/2). */
#define FOC_ANG_QUARTER 0x40000000U

/** \brief pi in Q3.28. */
#define FOC_Q_PI FOC_Q(3.14159265358979323846)

/**
 * \name Saturating arithmetic
 * \{
 */

#if defined(FOC_Q_FAST)
/*
 * Fast arithmetic (CONFIG_PMSM_FOC_FIXED_FAST): sums saturate by QADD /
 * QSUB, products keep the high word (SMMULR: 24 fractional bits, rounded)
 * and saturate by SSAT; INT32_MIN still becomes -FOC_Q_MAX. The C versions
 * give the same results where the DSP instructions are missing (the host).
 */
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
#include <arm_acle.h>

#define FOC_Q_QADD_(a, b) __qadd((a), (b))
#define FOC_Q_QSUB_(a, b) __qsub((a), (b))
#define FOC_Q_SSAT28_(x)  __ssat((x), 28)

/* (a b + 2^31) >> 32: SMMULR. */
FOC_INLINE int32_t foc_q_mmulr_(int32_t a, int32_t b)
{
	int32_t r;

	__asm__("smmulr %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

/* (acc 2^32 + a b + 2^31) >> 32: SMMLAR. */
FOC_INLINE int32_t foc_q_mmlar_(int32_t a, int32_t b, int32_t acc)
{
	int32_t r;

	__asm__("smmlar %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(acc));
	return r;
}

/* (acc 2^32 - a b + 2^31) >> 32: SMMLSR. */
FOC_INLINE int32_t foc_q_mmlsr_(int32_t a, int32_t b, int32_t acc)
{
	int32_t r;

	__asm__("smmlsr %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(acc));
	return r;
}
#else
FOC_INLINE int32_t foc_q_qadd_c_(int64_t s)
{
	return (s > INT32_MAX) ? INT32_MAX : ((s < INT32_MIN) ? INT32_MIN : (int32_t)s);
}

#define FOC_Q_QADD_(a, b) foc_q_qadd_c_((int64_t)(a) + (b))
#define FOC_Q_QSUB_(a, b) foc_q_qadd_c_((int64_t)(a) - (b))
#define FOC_Q_SSAT28_(x)  (((x) > 134217727) ? 134217727 : (((x) < -134217728) ? -134217728 : (x)))

FOC_INLINE int32_t foc_q_mmulr_(int32_t a, int32_t b)
{
	return (int32_t)(((int64_t)a * b + ((int64_t)1 << 31)) >> 32);
}

FOC_INLINE int32_t foc_q_mmlar_(int32_t a, int32_t b, int32_t acc)
{
	return (int32_t)(((int64_t)acc * ((int64_t)1 << 32) + (int64_t)a * b +
			  ((int64_t)1 << 31)) >>
			 32);
}

FOC_INLINE int32_t foc_q_mmlsr_(int32_t a, int32_t b, int32_t acc)
{
	return (int32_t)(((int64_t)acc * ((int64_t)1 << 32) - (int64_t)a * b +
			  ((int64_t)1 << 31)) >>
			 32);
}
#endif

/*
 * INT32_MIN to -FOC_Q_MAX (CMP, IT, ADD): the range stays symmetric, as the
 * core negates values without foc_q_neg() (allowing INT32_MIN: 6 % faster
 * still, LOG.md v7).
 */
FOC_INLINE int32_t foc_q_sym_(int32_t x)
{
	return (x == INT32_MIN) ? INT32_MIN + 1 : x;
}

/* A Q3.24 product (Q3.28 x Q3.28 >> 32) back to Q3.28, saturated (x 16: no shift of a negative). */
#define FOC_Q_FROM24_(x) foc_q_sym_((int32_t)FOC_Q_SSAT28_(x) * 16)
#endif

/** \brief Saturate an int64_t to [-FOC_Q_MAX, FOC_Q_MAX]. */
FOC_INLINE foc_q foc_q_sat(int64_t x)
{
	/* In int32_t range when the high word is the sign of the low word (3 instructions). */
	int32_t lo = (int32_t)x;
	int32_t hi = (int32_t)(x >> 32);

	if (hi != (lo >> 31)) {
		return (hi < 0) ? -FOC_Q_MAX : FOC_Q_MAX;
	}
	return (lo == INT32_MIN) ? -FOC_Q_MAX : lo;
}

/** \brief Saturating a + b (CONFIG_PMSM_FOC_FIXED_FAST: QADD). */
FOC_INLINE foc_q foc_q_add(foc_q a, foc_q b)
{
#if defined(FOC_Q_FAST)
	return foc_q_sym_(FOC_Q_QADD_(a, b));
#else
	int32_t r;

	/* ADDS + a branch on overflow: smaller than the 64-bit sum and foc_q_sat(). */
	if (__builtin_add_overflow(a, b, &r)) {
		return (a < 0) ? -FOC_Q_MAX : FOC_Q_MAX;
	}
	return (r == INT32_MIN) ? -FOC_Q_MAX : r;
#endif
}

/** \brief Saturating a - b (CONFIG_PMSM_FOC_FIXED_FAST: QSUB). */
FOC_INLINE foc_q foc_q_sub(foc_q a, foc_q b)
{
#if defined(FOC_Q_FAST)
	return foc_q_sym_(FOC_Q_QSUB_(a, b));
#else
	int32_t r;

	if (__builtin_sub_overflow(a, b, &r)) {
		return (a < 0) ? -FOC_Q_MAX : FOC_Q_MAX;
	}
	return (r == INT32_MIN) ? -FOC_Q_MAX : r;
#endif
}

/** \brief Saturating -x. */
FOC_INLINE foc_q foc_q_neg(foc_q x)
{
	return (x == INT32_MIN) ? FOC_Q_MAX : -x;
}

/** \brief Saturating |x|. */
FOC_INLINE foc_q foc_q_abs(foc_q x)
{
	return (x < 0) ? foc_q_neg(x) : x;
}

/** \brief Smaller of \p a and \p b. */
FOC_INLINE foc_q foc_q_min(foc_q a, foc_q b)
{
	return (a < b) ? a : b;
}

/** \brief Larger of \p a and \p b. */
FOC_INLINE foc_q foc_q_max(foc_q a, foc_q b)
{
	return (a > b) ? a : b;
}

/**
 * \brief \p x limited to [\p lo, \p hi].
 *
 * \pre \p lo <= \p hi (otherwise the result is \p hi).
 */
FOC_INLINE foc_q foc_q_clamp(foc_q x, foc_q lo, foc_q hi)
{
	return (x > hi) ? hi : ((x < lo) ? lo : x);
}

/**
 * \brief Rounded, saturating a * b (SMULL, add, shift;
 *        CONFIG_PMSM_FOC_FIXED_FAST: SMMULR, SSAT, 24 fractional bits).
 */
FOC_INLINE foc_q foc_q_mul(foc_q a, foc_q b)
{
#if defined(FOC_Q_FAST)
	return FOC_Q_FROM24_(foc_q_mmulr_(a, b));
#else
	return foc_q_sat(((int64_t)a * b + ((int64_t)1 << (FOC_Q_FRAC - 1))) >> FOC_Q_FRAC);
#endif
}

/** \brief Saturating x * n for an integer \p n. */
FOC_INLINE foc_q foc_q_mul_int(foc_q x, int32_t n)
{
	return foc_q_sat((int64_t)x * n);
}

/** \brief Integer \p n as foc_q, saturating (|n| <= 7 fits). */
FOC_INLINE foc_q foc_q_from_int(int32_t n)
{
	return foc_q_sat((int64_t)n * FOC_Q_ONE);
}

/**
 * \brief Rounded, saturating a / b.
 *
 * \return a / b to nearest; b == 0 gives +-FOC_Q_MAX by the sign of \p a
 *         (0 / 0 = 0). Uses one 64-bit division: not for the per-cycle path.
 */
foc_q foc_q_div(foc_q a, foc_q b);

/** \brief Square root of \p x, truncated (exact to the last bit); 0 for x <= 0. */
foc_q foc_q_sqrt(foc_q x);

/**
 * \brief Square root of \p x for the per-cycle path; 0 for x <= 0.
 *
 * As foc_q_sqrt() without its exact correction (three Newton steps from a
 * table): within a few LSB below the exact value, at most 1 LSB above.
 */
foc_q foc_q_sqrt_approx(foc_q x);

/**
 * \brief Magnitude sqrt(a^2 + b^2), truncated, saturating at FOC_Q_MAX.
 *
 * Any inputs, INT32_MIN included: the sum of squares is formed in 64 bits.
 */
foc_q foc_q_mag(foc_q a, foc_q b);

/**
 * \brief a b / c rounded to nearest, with a 128-bit intermediate, saturating
 *        to +-INT64_MAX (symmetric); c == 0 saturates by the sign of a b.
 *
 * For the thread-side estimators (v5): their variances are int64 with 56
 * fractional bits. A 64-step division loop: not for the per-cycle path.
 */
int64_t foc_i64_muldiv(int64_t a, int64_t b, int64_t c);

/** \brief a + b saturated to +-INT64_MAX (symmetric). */
FOC_INLINE int64_t foc_i64_add_sat(int64_t a, int64_t b)
{
	int64_t r;

	if (__builtin_add_overflow(a, b, &r)) {
		return (b > 0) ? INT64_MAX : -INT64_MAX;
	}
	return (r == INT64_MIN) ? -INT64_MAX : r;
}

/** \brief Square root of \p x, truncated; 0 for x <= 0 (thread-side estimators). */
uint64_t foc_i64_sqrt(int64_t x);

/** \} */

/**
 * \name Gains
 *
 * Format: value = m * 2^-sh with a signed 31-bit mantissa \p m and a shift
 * sh in [1, 62]. Applying one costs SMULL, an add and a shift, like
 * foc_q_mul(), and keeps 30-31 significant bits however large or small
 * the gain: controller and model gains span 2^-30 (integral gain times the
 * cycle time) to 2^20 per unit, beyond what any one Q format holds with
 * useful resolution (Q16.16 gives 1e-3 per unit only 66 steps). Gains are
 * built once at init with integers only (foc_q_gain_ratio()).
 * \{
 */

/** \brief Gain m * 2^-sh. */
struct foc_q_gain {
	int32_t m;  /**< Mantissa, |m| < 2^31. */
	uint8_t sh; /**< Right shift, 1..62. */
};

/** \brief The gain 0. */
#define FOC_Q_GAIN_ZERO ((struct foc_q_gain){.m = 0, .sh = 1})

/** \brief Largest gain magnitude, (2^31 - 1) / 2. */
#define FOC_Q_GAIN_MAX ((struct foc_q_gain){.m = INT32_MAX, .sh = 1})

/**
 * \brief Gain of value \p num / \p den, rounded to nearest.
 *
 * Integers only; init time (bit-serial division, about 60 steps).
 *
 * \return The gain with the largest shift (most bits) that holds the
 *         value: 31 significant bits from 2^-31 up to 2^30, fewer below
 *         (down to 2^-62, then 0). |value| >= 2^30 and \p den == 0
 *         saturate to +-#FOC_Q_GAIN_MAX by the sign of \p num (0 / 0 = 0).
 */
struct foc_q_gain foc_q_gain_ratio(int64_t num, int64_t den);

/** \cond INTERNAL_HIDDEN */
/*
 * m x 2^-sh, rounded and saturated: ((p >> (sh - 1)) + 1) >> 1 with
 * p = m x, |p| < 2^62 (m != INT32_MIN; no gain constructor makes it).
 * Out of line (q.c): the general path, a variable 64-bit shift and the
 * saturation. Inline: sh 31..62 (gains below 1, most of them), where the
 * result stays within (-2^31, 2^31) and needs neither: with
 * P = p >> (sh - 1), floor((P + 1) / 2) = (p >> sh) + bit sh - 1 of p, and
 * q = p >> 31 fits in 32 bits (floor shifts compose):
 * - sh 32..62: (q >> (sh - 31)) + ((q >> (sh - 32)) & 1);
 * - sh == 31: q + bit 30 of p.
 * sh 63 (foc_q_gmul_sh() allows sh + extra = 63) takes the general path: the
 * 32-bit shift by sh - 31 = 32 would be undefined.
 * Only the short path inline: both inline at every gain site cost 1.2 KiB
 * of SRAM text (LOG.md, v8); per-cycle sites with gains of 1/8 and more use
 * foc_q_gmul_big(). Bit-identical to the general formula
 * (tests/lib/foc_fixed test_gmul_exact).
 */
foc_q foc_q_gmul_slow_(int32_t m, int32_t x, unsigned int sh);

/* The general path inline (foc_q_gmul_big()). */
FOC_INLINE foc_q foc_q_gmul_gen_(int32_t m, int32_t x, unsigned int sh)
{
	/* Shift by sh - 1, round with the last bit: one variable 64-bit shift. */
	return foc_q_sat(((((int64_t)m * x) >> (sh - 1U)) + 1) >> 1);
}

FOC_INLINE foc_q foc_q_gmul_sh_(int32_t m, int32_t x, unsigned int sh)
{
	if (sh >= 31U && sh <= 62U) {
		int64_t p = (int64_t)m * x;
		int32_t q = (int32_t)(p >> 31);

		if (sh == 31U) {
			return q + (int32_t)(((uint32_t)p >> 30) & 1U);
		}
		return (q >> (sh - 31U)) + ((q >> (sh - 32U)) & 1);
	}
	return foc_q_gmul_slow_(m, x, sh);
}
/** \endcond */

/** \brief g * x, rounded and saturated. */
FOC_INLINE foc_q foc_q_gmul(struct foc_q_gain g, foc_q x)
{
	return foc_q_gmul_sh_(g.m, x, g.sh);
}

/**
 * \brief As foc_q_gmul() (same result), always by the general formula inline.
 *
 * For per-cycle sites whose gain is mostly 1/8 or more (shift below 31,
 * e.g. a reciprocal): there foc_q_gmul() would test the shift and call its
 * general path out of line.
 */
FOC_INLINE foc_q foc_q_gmul_big(struct foc_q_gain g, foc_q x)
{
	return foc_q_gmul_gen_(g.m, x, g.sh);
}

/** \} */

/**
 * \name Angles
 * \{
 */

/** \brief a - b as a signed angle, [-2^31, 2^31) = [-pi, pi). */
FOC_INLINE int32_t foc_ang_diff(foc_ang a, foc_ang b)
{
	/* Modulo 2^32, then two's complement reading without implementation-defined casts. */
	uint32_t d = a - b;

	return (d < FOC_ANG_HALF) ? (int32_t)d : -(int32_t)(~d) - 1;
}

/** \brief Angle in radians (Q3.28, any value) to foc_ang, wrapped, rounded. */
FOC_INLINE foc_ang foc_ang_from_rad(foc_q x)
{
	/*
	 * Turns * 2^32 per 2^-28 rad, times 2^30: 2^34 / (2 pi) =
	 * 2734261102 + 1313084714 / 2^32. The fraction matters: alone it is
	 * 0.6 angle LSB at the range ends.
	 */
	int64_t p = (int64_t)x * 2734261102LL + (((int64_t)x * 1313084714LL) >> 32);

	return (foc_ang)(uint64_t)((p + ((int64_t)1 << 29)) >> 30);
}

/** \brief Angle as radians in [-pi, pi), Q3.28, rounded. */
FOC_INLINE foc_q foc_ang_to_rad(foc_ang a)
{
	/* 2 pi 2^28 rad per turn, i.e. per 2^32. */
	return (foc_q)(((int64_t)foc_ang_diff(a, 0U) * 1686629713LL + ((int64_t)1 << 31)) >> 32);
}

/** \brief Segments of the quarter-wave sine table. */
#define FOC_Q_SIN_SEG 256
/** \brief CORDIC iterations of foc_q_atan2(). */
#define FOC_Q_ATAN_N  28

/** \cond INTERNAL_HIDDEN */
extern const int32_t foc_q_sin_tab[FOC_Q_SIN_SEG + 1];
extern const uint32_t foc_q_atan_tab[FOC_Q_ATAN_N];

/* sin of p * pi/2 / 2^30 for p in [0, 2^30], Q2.30: table and linear interpolation. */
FOC_INLINE int32_t foc_q_sin_quarter(uint32_t p)
{
	uint32_t i = p >> 22;

	/* p = 2^30 (the end point) interpolates the last segment to its end. */
	i = (i < (uint32_t)FOC_Q_SIN_SEG) ? i : (uint32_t)FOC_Q_SIN_SEG - 1U;

	int32_t f = (int32_t)(p - (i << 22)); /* 0..2^22 */
	int32_t a = foc_q_sin_tab[i];
	int32_t d = foc_q_sin_tab[i + 1U] - a;

	return a + (int32_t)(((int64_t)d * f + ((int64_t)1 << 21)) >> 22);
}
/** \endcond */

/** \brief sin and cos of an angle, Q3.28. */
struct foc_q_sincos {
	foc_q sin;
	foc_q cos;
};

/**
 * \brief sin and cos of \p a.
 *
 * Quarter-wave table of #FOC_Q_SIN_SEG segments with linear interpolation:
 * error at most 4.8e-6 (the chord error (pi/512)^2 / 8 plus rounding; the
 * chord lies inside the circle, so the magnitude is never too large by more
 * than rounding: |sin|, |cos| <= 1, sin^2 + cos^2 <= 1 + 2^-26). Exact
 * (0, +-1) at multiples of a quarter turn.
 */
FOC_INLINE struct foc_q_sincos foc_q_sincos(foc_ang a)
{
	uint32_t p = a & (FOC_ANG_QUARTER - 1U);
	/* Q2.30 to Q3.28, rounded (half up; values are within +-2^30). */
	foc_q s = (foc_q_sin_quarter(p) + 2) >> 2;
	foc_q c = (foc_q_sin_quarter(FOC_ANG_QUARTER - p) + 2) >> 2;

	switch (a >> 30) {
	case 0U:
		return (struct foc_q_sincos){.sin = s, .cos = c};
	case 1U:
		return (struct foc_q_sincos){.sin = c, .cos = -s};
	case 2U:
		return (struct foc_q_sincos){.sin = -s, .cos = -c};
	default:
		return (struct foc_q_sincos){.sin = -c, .cos = s};
	}
}

/**
 * \brief Angle of the vector (\p x, \p y), CORDIC.
 *
 * Scale-free (any two values of the same unit, INT32_MIN included).
 * Error below 3e-8 rad (about 20 angle LSB of 1.5e-9 rad) for vectors of 2^8 counts or
 * more; smaller vectors are exact to their own resolution.
 *
 * \return The angle; 0 for (0, 0).
 */
foc_ang foc_q_atan2(foc_q y, foc_q x);

/**
 * \brief 1 / \p b as a gain, so foc_q_gmul(foc_q_recip(b), a) = a / b.
 *
 * For the per-cycle path: normalisation, a linear first guess and three
 * Newton steps in 32 x 32 -> 64 bit multiplies, no division. Relative
 * error below 2^-29. \p b <= 0 gives #FOC_Q_GAIN_MAX.
 */
FOC_INLINE struct foc_q_gain foc_q_recip(foc_q b)
{
	if (b <= 0) {
		return FOC_Q_GAIN_MAX;
	}

	/* bn = b 2^s in [2^30, 2^31): value bn 2^-31 in [0.5, 1). */
	int s = __builtin_clz((uint32_t)b) - 1;
	int32_t bn = b << s;
	/* x ~ 1 / (bn 2^-31) in (1, 2], Q2.29: 48/17 - 32/17 bn 2^-31 (error <= 1/17). */
	int32_t x = 1515870810 - (int32_t)(((int64_t)bn * 1010580540) >> 31);

	for (int k = 0; k < 3; k++) {
		/* e = 2 - (bn 2^-31) x, Q2.29; x = x e. */
		int32_t e = (int32_t)(((int64_t)1 << 30) - (((int64_t)bn * x) >> 31));

		x = (int32_t)(((int64_t)x * e) >> 29);
	}
	/* b = (bn 2^-31) 2^(3 - s) per unit, so 1 / b = x 2^-29 2^(s - 3) = x 2^(s - 32). */
	return (struct foc_q_gain){.m = x, .sh = (uint8_t)(32 - s)};
}

/** \brief As foc_q_gmul() with \p extra more bits shifted out (sh + extra <= 63). */
FOC_INLINE foc_q foc_q_gmul_sh(struct foc_q_gain g, int32_t x, unsigned int extra)
{
	return foc_q_gmul_sh_(g.m, x, g.sh + extra);
}

/** \brief As foc_q_gmul_sh() (same result), by the general formula inline (see foc_q_gmul_big()).
 */
FOC_INLINE foc_q foc_q_gmul_sh_big(struct foc_q_gain g, int32_t x, unsigned int extra)
{
	return foc_q_gmul_gen_(g.m, x, g.sh + extra);
}

/**
 * \brief 1 / |(\p a, \p b)| as a gain, and the magnitude in \p mag.
 *
 * One reciprocal square root of a^2 + b^2 (table and two Newton steps, no
 * division): the gain up to 1e-5 relative below the exact value, never
 * above (a vector scaled by it stays within the unit circle); \p mag up to
 * 1e-5 relative below, at most 2^-28 relative + 1 LSB above, saturating at
 * FOC_Q_MAX. For the per-cycle path, where foc_q_mag() and
 * foc_q_recip() would cost two Newton series and a correction loop.
 * (0, 0) gives #FOC_Q_GAIN_MAX and \p mag 0.
 */
struct foc_q_gain foc_q_inv_mag(foc_q a, foc_q b, foc_q *mag);

/** \} */

/** \} */

/**
 * \name Core types (mirror pmsm/foc.h, per unit)
 *
 * Same names as the float core: only one core is built, and core code
 * never includes both headers. Units: current, voltage and electrical speed
 * per unit of the bases (pmsm/scale.h); resistance, inductance, flux and time
 * per unit of the derived bases; angles foc_ang; long times in PWM cycles.
 * \{
 */

/** \brief Three-phase quantity, per unit. */
struct foc_abc {
	foc_q a;
	foc_q b;
	foc_q c;
};

/** \brief Stationary-frame vector, per unit. */
struct foc_ab {
	foc_q alpha;
	foc_q beta;
};

/** \brief Rotating-frame vector, per unit. */
struct foc_dq {
	foc_q d;
	foc_q q;
};

#ifndef FOC_DUTY_Q16_DEFINED
#define FOC_DUTY_Q16_DEFINED
/** \brief Duties in Q16 (value / 65536), as the power stage takes them. */
struct foc_duty_q16 {
	uint16_t a;
	uint16_t b;
	uint16_t c;
};
#endif

/**
 * \brief Unwrapped electrical angle: 2^32 = one electrical turn, so the
 *        low 32 bits are the wrapped foc_ang and the high bits the turns.
 *        Range +-2^31 electrical turns.
 */
typedef int64_t foc_pos;

/** \brief Number of harmonics in a foc_harm table (detent feedforward). */
#define FOC_HARM_MAX 8U

/** \brief Highest order a foc_harm table may hold. */
#define FOC_HARM_ORDER_MAX 64U

/**
 * \brief One harmonic a cos(n theta) + b sin(n theta) of a periodic function
 *        of an angle; n = 0: unused. \p a, \p b in the unit of the function
 *        (per unit, or radians as Q3.28 for angle maps).
 */
struct foc_harm {
	unsigned int n;
	foc_q a, b;
};

/** \brief Drive state; as in pmsm/foc.h. */
enum foc_state {
	FOC_STATE_STOP = 0,
	FOC_STATE_ALIGN,
	FOC_STATE_IF,
	FOC_STATE_RUN,
	FOC_STATE_HF_LOCK,
	FOC_STATE_POLARITY,
	FOC_STATE_FAULT, /* Keep last: commands above it count as STOP. */
};

/**
 * \name Fault bits of foc_status.faults (as in pmsm/foc.h)
 * \{
 */
#define FOC_FAULT_OC   0x1U  /**< A phase current beyond the trip level. */
#define FOC_FAULT_OV   0x2U  /**< Bus voltage above the maximum. */
#define FOC_FAULT_UV   0x4U  /**< Bus voltage below the minimum. */
#define FOC_FAULT_EXT  0x8U  /**< Raised by the caller (hardware break). */
#define FOC_FAULT_CFG  0x10U /**< HF_LOCK or POLARITY without HF injection. */
#define FOC_FAULT_HFI  0x20U /**< Polarity test without a usable result. */
/** Split cycle: the controller missed #FOC_LATE_MAX windows in a row. */
#define FOC_FAULT_LATE 0x40U
/** \} */

/** \brief Command from the sequencer to the per-cycle controller. */
struct foc_cmd {
	enum foc_state state;   /**< Requested state; FAULT means PWM off. */
	struct foc_dq i_ref;    /**< Current reference in the control frame, per unit. */
	foc_q w_forced;         /**< Forced-angle speed (ALIGN, IF), per unit electrical. */
	unsigned char pll_hold; /**< In IF: the PLL follows the forced angle. */
	unsigned char hf_meas;  /**< HF measurement window id, 0: none. */
	unsigned char flip;     /**< Each change turns the PLL angle by pi. */
	/**
	 * Averaged, low-passed PLL speed from foc_speed_step() (thread), per
	 * unit electrical; the sequencer copies foc_status.omega_f here. The
	 * cycle uses it for the HF schedule and reports it in foc_status.
	 */
	foc_q omega_f;
};

/** \brief Status from the per-cycle controller to the sequencer. */
struct foc_status {
	enum foc_state state; /**< State the controller is in. */
	unsigned int faults;  /**< FOC_FAULT_* bits latched since the last STOP. */
	foc_ang theta;        /**< PLL angle. */
	/** Electrical turns of \p theta since leaving STOP, modulo 2^32. */
	uint32_t turns;
	foc_q omega; /**< PLL speed, per unit electrical. */
	/** foc_cmd.omega_f as the cycle got it (the thread fills its copy from foc_speed_step()).
	 */
	foc_q omega_f;
	int32_t delta;         /**< Forced angle minus PLL angle, signed foc_ang; 0 in RUN. */
	foc_q e_mag;           /**< Back-EMF estimate magnitude, per unit voltage. */
	struct foc_dq i;       /**< Measured current in the control frame, per unit. */
	struct foc_dq v;       /**< Voltage command in the control frame, per unit. */
	foc_q vbus;            /**< Measured bus voltage, per unit. */
	unsigned int seq;      /**< Incremented on every step. */
	unsigned char hf_meas; /**< Window id the following refer to. */
	unsigned int hf_n;     /**< Valid HF samples in the window. */
	foc_q hf_par;          /**< Mean along-axis HF response, current per voltage (per unit). */
	foc_q hf_w;            /**< Weight of the HF error in the PLL, 0..1. */
	foc_q hf_level;        /**< Injection level 0..1. */
	foc_q hf_eps;          /**< HF angle error of the last valid sample, [-1, 1] (~ rad). */
};

/** \brief Entries of the PLL-angle ring of the speed average (power of two). */
#define FOC_SPEED_RING    256U
/**
 * \brief Longest speed-average window, PWM cycles. The thread reads the ring
 *        while the interrupt writes it: the margin to #FOC_SPEED_RING lets
 *        the interrupt run 14 cycles during one read.
 */
#define FOC_OMEGA_AVG_MAX 240U
/** \brief Number of HF angle-map harmonics. */
#define FOC_HFI_MAP_MAX   4U

/**
 * \brief Settings of the per-cycle controller, per unit (see the top of
 *        this section). Bandwidths are angular frequencies per unit of the
 *        speed base (2 pi f / speed base).
 */
struct foc_cycle_cfg {
	/** Controller period, per unit time: the PWM period, or div of them (split cycle). */
	foc_q ts;
	foc_q rs;                     /**< Phase resistance, per unit. */
	foc_q ls;                     /**< Phase inductance, per unit. */
	uint16_t max_duty;            /**< Highest duty, Q16 (power_stage_info.max_duty). */
	foc_q t_adv;                  /**< Angle advance, per unit time (1.5 ts). */
	unsigned int delay;           /**< Duty-to-sample delay, PWM periods. */
	unsigned int div;             /**< PWM periods per controller step (as pmsm/foc.h). */
	foc_q bw_current;             /**< Current-loop bandwidth. */
	foc_q bw_obs;                 /**< Observer bandwidth. */
	foc_q bw_pll;                 /**< PLL natural frequency. */
	foc_q bw_omega;               /**< Low-pass corner of foc_status.omega_f; 0: none. */
	foc_ang omega_avg_angle;      /**< Speed-average window, angle; 0: off. */
	unsigned int omega_avg_n_max; /**< Longest speed-average window, cycles. */
	foc_q w_max;                  /**< PLL and forced speed limit, per unit electrical. */
	foc_q e_min;                  /**< PLL gain fall-off below this EMF, per unit voltage. */
	foc_q i_trip;                 /**< Over-current trip level, per unit (peak phase). */
	foc_q vbus_min;               /**< Under-voltage trip level, per unit. */
	foc_q vbus_max;               /**< Over-voltage trip level, per unit. */
	/** \name HF injection, see pmsm/foc.h \{ */
	foc_q hfi_vh;             /**< Injection amplitude, per unit voltage; 0: off. */
	foc_q hfi_ks;             /**< Saliency (L_q - L_d) / (L_q + L_d). */
	foc_q hfi_w_lo;           /**< Below: PLL on the HF error only, per unit speed. */
	foc_q hfi_w_hi;           /**< Above: PLL on the EMF only. */
	foc_q hfi_w_off;          /**< Above: injection fades out. */
	uint32_t hfi_fade_cycles; /**< Fade time towards the EMF, controller steps; 0: immediate. */
	foc_q hfi_psi;     /**< Flux linkage for the schedule speed, per unit; 0: |omega_f| only. */
	foc_q hfi_k_cross; /**< Axis turn per unit of i_q, rad (Q3.28). */
	foc_ang hfi_offset; /**< Constant part of the HF axis offset. */
	/** Angle-dependent part, rad (Q3.28). */
	struct foc_harm hfi_map[FOC_HFI_MAP_MAX];
	/** \} */
};

/**
 * \brief Discrete PI controller with clamping anti-windup (as in pmsm/foc.h).
 *
 * Gains are discrete: \p kp and \p ki_ts (integral gain times the sample
 * period), both foc_q_gain so any unit fits.
 */
struct foc_pi {
	struct foc_q_gain kp;    /**< Proportional gain. */
	struct foc_q_gain ki_ts; /**< Integral gain times the sample period. */
	foc_q integ;             /**< Integrator, in output units. */
};

/**
 * \brief Set the gains and clear the integrator. Negative gains, and gains
 *        with a shift outside 1..62, become 0.
 */
void foc_pi_init(struct foc_pi *pi, struct foc_q_gain kp, struct foc_q_gain ki_ts);

/** \brief Set the integrator; the next foc_pi_step() clamps it to its limits. */
FOC_INLINE void foc_pi_reset(struct foc_pi *pi, foc_q integ)
{
	pi->integ = integ;
}

/**
 * \brief One PI step: output clamped to [\p lo, \p hi]; the integrator moves
 *        towards a limit only until the output reaches it, and is always
 *        kept inside the limits. Saturating arithmetic throughout.
 *
 * \pre lo <= hi
 */
foc_q foc_pi_step(struct foc_pi *pi, foc_q err, foc_q lo, foc_q hi);

/** \} */

/**
 * \name Transforms, SVPWM, current loop (lib/foc_fixed: transforms.c, svpwm.c, pi.c, gains.c,
 *       foc.c)
 * \{
 */

/** \brief 1/3, 1/sqrt(3), sqrt(3)/2 in Q3.28. */
#define FOC_Q_THIRD     FOC_Q(1.0 / 3.0)
#define FOC_Q_INV_SQRT3 FOC_Q(0.57735026918962576)
#define FOC_Q_SQRT3_2   FOC_Q(0.86602540378443865)

/** \brief Clarke transform (amplitude-invariant); ignores the common mode. */
FOC_INLINE struct foc_ab foc_clarke(struct foc_abc x)
{
#if defined(FOC_Q_FAST)
	/* Q3.24 sums of three products: |sum| <= 4/3 * 8 * 2^24, no overflow before FOC_Q_FROM24_.
	 */
	int32_t al = foc_q_mmulr_(x.a, 2 * FOC_Q_THIRD);

	al = foc_q_mmlsr_(x.b, FOC_Q_THIRD, al);
	al = foc_q_mmlsr_(x.c, FOC_Q_THIRD, al);

	int32_t be = foc_q_mmlsr_(x.c, FOC_Q_INV_SQRT3, foc_q_mmulr_(x.b, FOC_Q_INV_SQRT3));

	return (struct foc_ab){.alpha = FOC_Q_FROM24_(al), .beta = FOC_Q_FROM24_(be)};
#else
	int64_t a2 = 2 * (int64_t)x.a - x.b - x.c;

	return (struct foc_ab){
		.alpha = foc_q_sat((a2 * FOC_Q_THIRD + ((int64_t)1 << 27)) >> FOC_Q_FRAC),
		.beta = foc_q_sat((((int64_t)x.b - x.c) * FOC_Q_INV_SQRT3 + ((int64_t)1 << 27)) >>
				  FOC_Q_FRAC),
	};
#endif
}

/** \brief Inverse Clarke transform; zero common mode. Saturating. */
FOC_INLINE struct foc_abc foc_inv_clarke(struct foc_ab x)
{
	int64_t h = -(int64_t)x.alpha * ((int64_t)1 << (FOC_Q_FRAC - 1));
	int64_t k = (int64_t)FOC_Q_SQRT3_2 * x.beta;
	int64_t r = (int64_t)1 << 27;

	return (struct foc_abc){.a = x.alpha,
				.b = foc_q_sat((h + k + r) >> FOC_Q_FRAC),
				.c = foc_q_sat((h - k + r) >> FOC_Q_FRAC)};
}

/** \brief Park transform: stationary to rotating frame. Saturating. */
FOC_INLINE struct foc_dq foc_park(struct foc_ab x, struct foc_q_sincos sc)
{
#if defined(FOC_Q_FAST)
	return (struct foc_dq){
		.d = FOC_Q_FROM24_(foc_q_mmlar_(x.alpha, sc.cos, foc_q_mmulr_(x.beta, sc.sin))),
		.q = FOC_Q_FROM24_(foc_q_mmlsr_(x.alpha, sc.sin, foc_q_mmulr_(x.beta, sc.cos))),
	};
#else
	int64_t r = (int64_t)1 << 27;

	return (struct foc_dq){
		.d = foc_q_sat(((int64_t)x.alpha * sc.cos + (int64_t)x.beta * sc.sin + r) >>
			       FOC_Q_FRAC),
		.q = foc_q_sat(((int64_t)x.beta * sc.cos - (int64_t)x.alpha * sc.sin + r) >>
			       FOC_Q_FRAC),
	};
#endif
}

/** \brief Inverse Park transform: rotating to stationary frame. Saturating. */
FOC_INLINE struct foc_ab foc_inv_park(struct foc_dq x, struct foc_q_sincos sc)
{
#if defined(FOC_Q_FAST)
	return (struct foc_ab){
		.alpha = FOC_Q_FROM24_(foc_q_mmlsr_(x.q, sc.sin, foc_q_mmulr_(x.d, sc.cos))),
		.beta = FOC_Q_FROM24_(foc_q_mmlar_(x.d, sc.sin, foc_q_mmulr_(x.q, sc.cos))),
	};
#else
	int64_t r = (int64_t)1 << 27;

	return (struct foc_ab){
		.alpha = foc_q_sat(((int64_t)x.d * sc.cos - (int64_t)x.q * sc.sin + r) >>
				   FOC_Q_FRAC),
		.beta = foc_q_sat(((int64_t)x.d * sc.sin + (int64_t)x.q * sc.cos + r) >>
				  FOC_Q_FRAC),
	};
#endif
}

/**
 * \brief Room left for q once d is set: sqrt(vmax^2 - d^2); 0 when
 *        |\p d| >= \p vmax or \p vmax <= 0.
 */
foc_q foc_q_limit(foc_q d, foc_q vmax);

/** \brief Limit a dq vector to a circle of radius \p vmax, d first (vmax < 0 counts as 0). */
struct foc_dq foc_limit_circle(struct foc_dq v, foc_q vmax);

/** \brief Lowest bus voltage foc_svpwm() modulates with, per unit. */
#define FOC_SVPWM_VBUS_MIN (FOC_Q_ONE >> 12)

/**
 * \brief Largest voltage magnitude SVPWM produces linearly:
 *        (2 max_duty - 1) vbus / sqrt(3); 0 for vbus <= 0.
 *
 * \param max_duty Q16, clamped to [32768, 65535].
 */
FOC_INLINE foc_q foc_svpwm_vmax(foc_q vbus, uint16_t max_duty)
{
	int32_t m = (max_duty < 32768U) ? 32768 : (int32_t)max_duty;
	/* (2 m - 65536) 2^-16 / sqrt(3) in Q3.28: (2 m - 65536) 2^12 / sqrt(3). */
	foc_q k = foc_q_mul((2 * m - 65536) << 12, FOC_Q_INV_SQRT3);

	return (vbus > 0) ? foc_q_mul(k, vbus) : 0;
}

/**
 * \brief Space-vector PWM via min/max zero-sequence injection, to Q16 duties.
 *
 * Duties centred on 32768, clamped to [65536 - max_duty, max_duty]; inside
 * foc_svpwm_vmax() no clamping. \p vbus below #FOC_SVPWM_VBUS_MIN gives
 * 32768 on all phases.
 */
struct foc_duty_q16 foc_svpwm(struct foc_ab v, foc_q vbus, uint16_t max_duty);

/**
 * \brief The two duty sets of the split cycle: set A = foc_svpwm(\p v +
 *        \p vh (cos, sin)), set B with the line voltages of \p v - \p vh
 *        (cos, sin) and the common mode of A.
 *
 * Set B costs no second SVPWM: it is A less 2 Clarke^-1(vh (cos, sin)) /
 * vbus. Both clamped to [65536 - max_duty, max_duty]. With |v| + |vh| within
 * foc_svpwm_vmax() set A never clamps; B, centred for A rather than for
 * itself, can clamp near that limit (by up to (1 - sqrt(3)/2) vh). \p vbus below
 * #FOC_SVPWM_VBUS_MIN gives 32768 on all phases.
 *
 * \param sc sin/cos of the injection axis (|sin|, |cos| <= 1).
 * \param d  Out: d[0] set A, d[1] set B.
 */
void foc_svpwm_hf(struct foc_ab v, foc_q vh, struct foc_q_sincos sc, foc_q vbus, uint16_t max_duty,
		  struct foc_duty_q16 d[2]);

/** \brief Applied alpha/beta voltage of Q16 duties: Clarke(d) vbus. */
FOC_INLINE struct foc_ab foc_duty_to_ab(struct foc_duty_q16 d, foc_q vbus)
{
	/* Duty differences in Q16, times vbus: Q3.28 after >> 16. */
	int64_t a2 = 2 * (int32_t)d.a - (int32_t)d.b - (int32_t)d.c; /* |.| < 2^18 */
	int64_t bc = (int32_t)d.b - (int32_t)d.c;
	int64_t va = (a2 * vbus + ((int64_t)1 << 15)) >> 16; /* (2a - b - c) vbus */
	int64_t vb = (bc * vbus + ((int64_t)1 << 15)) >> 16;

	return (struct foc_ab){
		.alpha = foc_q_sat((va * FOC_Q_THIRD + ((int64_t)1 << 27)) >> FOC_Q_FRAC),
		.beta = foc_q_sat((vb * FOC_Q_INV_SQRT3 + ((int64_t)1 << 27)) >> FOC_Q_FRAC),
	};
}

/** \brief Discrete PI gains: proportional, and integral times the sample period. */
struct foc_pi_gains {
	struct foc_q_gain kp;
	struct foc_q_gain ki_ts;
};

/**
 * \brief Gain of value \p a x \p b (per unit), integers only (init time).
 */
struct foc_q_gain foc_q_gain_mul(foc_q a, foc_q b);

/**
 * \brief Gain from a per-unit speed to the angle (foc_ang) turned in the
 *        per-unit time \p t: foc_q_gmul(foc_q_gain_ang(t), w). 0 for t <= 0.
 */
struct foc_q_gain foc_q_gain_ang(foc_q t);

/** \brief Gain of value \p a x \p b x \p c (per unit), integers only. */
struct foc_q_gain foc_q_gain_mul3(foc_q a, foc_q b, foc_q c);

/**
 * \brief e^-x for x >= 0 (per unit), Q3.28, integers only (init time).
 *
 * Range reduction by halving and a Taylor series; error about 1e-8.
 * Negative \p x counts as 0.
 */
foc_q foc_q_exp_neg(foc_q x);

/**
 * \brief Current PI gains by pole cancellation: Kp = L wc, Ki ts = R wc ts.
 *
 * \param rs, ls Per unit.
 * \param bw Closed-loop bandwidth, angular, per unit of the speed base.
 * \param ts Sample period, per unit time.
 * \return Gains; 0 for negative inputs.
 */
struct foc_pi_gains foc_gains_current(foc_q rs, foc_q ls, foc_q bw, foc_q ts);

/** \brief PLL gains: Kp = 2 wn, Ki ts = wn^2 ts (\p bw = wn per unit, angular). */
struct foc_pi_gains foc_gains_pll(foc_q bw, foc_q ts);

/** \brief Current loop: d/q PIs, voltage limit, angle advance. */
struct foc_current {
	struct foc_pi d;          /**< d-axis PI, output per-unit voltage. */
	struct foc_pi q;          /**< q-axis PI. */
	uint16_t max_duty;        /**< Q16. */
	struct foc_q_gain k_adv;  /**< Speed (per unit) to advance angle (foc_ang). */
	struct foc_dq i;          /**< Measured current of the last step. */
	struct foc_dq v;          /**< Voltage command of the last step. */
	foc_ang theta_v;          /**< Advanced angle of the last inverse Park. */
	struct foc_q_sincos sc_v; /**< sin/cos of theta_v. */
};

/** \brief Angle advance, PWM periods (as pmsm/foc.h). */
#define FOC_ADVANCE_PERIODS_Q FOC_Q(1.5)

/**
 * \brief Set gains and clear the state.
 *
 * \param t_adv Angle advance, per unit time (#FOC_ADVANCE_PERIODS_Q x ts);
 *        negative counts as 0.
 */
void foc_current_init(struct foc_current *c, struct foc_pi_gains g, uint16_t max_duty, foc_q t_adv);

/** \brief Clear the integrators and the last voltage. */
FOC_INLINE void foc_current_reset(struct foc_current *c)
{
	foc_pi_reset(&c->d, 0);
	foc_pi_reset(&c->q, 0);
	c->v = (struct foc_dq){0};
}

/**
 * \brief Current-loop step in the stationary frame: returns the alpha/beta
 *        voltage command, limited to the circle \p vmax.
 */
struct foc_ab foc_current_step_ab(struct foc_current *c, struct foc_ab i_ab, foc_q vmax,
				  foc_ang theta, foc_q omega, struct foc_dq ref);

/**
 * \brief As foc_current_step_ab() with \p sc = foc_q_sincos(\p theta) given
 *        (the PLL's, when it has the same angle).
 *
 * \pre \p sc from foc_q_sincos() (|sin|, |cos| <= 1, as foc_park() needs).
 */
struct foc_ab foc_current_step_sc(struct foc_current *c, struct foc_ab i_ab, foc_q vmax,
				  foc_ang theta, struct foc_q_sincos sc, foc_q omega,
				  struct foc_dq ref);

/** \brief Full current-loop step: Clarke, PIs, inverse Park, SVPWM. */
struct foc_duty_q16 foc_current_step(struct foc_current *c, struct foc_abc i_abc, foc_q vbus,
				     foc_ang theta, foc_q omega, struct foc_dq ref);

/** \brief Longest duty-to-sample delay, periods. */
#define FOC_DUTY_DELAY_MAX 2U

/** \brief Duties of the last periods, to know which one the sample saw. */
struct foc_duty_hist {
	struct foc_duty_q16 d[FOC_DUTY_DELAY_MAX + 1U]; /**< d[0] is the oldest. */
	unsigned int delay;
};

/** \brief Set the delay (clamped) and fill with 32768. */
void foc_duty_hist_init(struct foc_duty_hist *h, unsigned int delay);

/** \brief The duty applied in the period the latest sample ends. */
FOC_INLINE struct foc_duty_q16 foc_duty_hist_applied(const struct foc_duty_hist *h)
{
	return h->d[0];
}

/** \brief Record the duty written now. */
FOC_INLINE void foc_duty_hist_push(struct foc_duty_hist *h, struct foc_duty_q16 duty)
{
	unsigned int last = (h->delay < FOC_DUTY_DELAY_MAX) ? h->delay : FOC_DUTY_DELAY_MAX;

	for (unsigned int k = 0U; k < FOC_DUTY_DELAY_MAX; k++) {
		h->d[k] = h->d[k + 1U];
	}
	h->d[last] = duty;
}

/** \} */

/**
 * \name Observer and PLL (observer.c, pll.c)
 * \{
 */

/** \brief Luenberger current/back-EMF observer (as pmsm/foc.h), per unit. */
struct foc_obs {
	struct foc_q_gain a;      /**< exp(-R ts / L). */
	struct foc_q_gain b;      /**< (1 - a) / R. */
	struct foc_q_gain g_i;    /**< Current correction gain. */
	struct foc_q_gain g_e;    /**< Back-EMF correction gain. */
	struct foc_q_gain k_half; /**< Speed to half the rotation per period, foc_ang. */
	foc_q i_lim;              /**< Clamp of the estimated current. */
	foc_q v_lim;              /**< Clamp of the voltage input and the EMF. */
	struct foc_ab i;          /**< Estimated current. */
	struct foc_ab e;          /**< Estimated back-EMF. */
	struct foc_ab err;        /**< Prediction error of the latest step. */
};

/**
 * \brief Gains from the motor model; invalid settings (rs < 0, ls, ts,
 *        bw or a limit <= 0) leave all gains 0 (e stays 0).
 */
void foc_obs_init(struct foc_obs *o, foc_q rs, foc_q ls, foc_q ts, foc_q bw, foc_q i_lim,
		  foc_q v_lim);

/** \brief Clear the state. */
FOC_INLINE void foc_obs_reset(struct foc_obs *o)
{
	o->i = (struct foc_ab){0};
	o->e = (struct foc_ab){0};
	o->err = (struct foc_ab){0};
}

/** \brief One step: measured current \p i, applied voltage \p v; returns the EMF. */
struct foc_ab foc_obs_step(struct foc_obs *o, struct foc_ab i, struct foc_ab v, foc_q omega);

/** \brief Back-EMF PLL with frequency aid (as pmsm/foc.h). */
struct foc_pll {
	struct foc_pi pi;            /**< Angle error (rad) to speed (per unit). */
	struct foc_q_gain k_w;       /**< Speed (per unit) to angle per period (foc_ang). */
	struct foc_q_gain k_f;       /**< Frequency-aid gain on the normalised EMF cross product. */
	foc_q w_max;                 /**< Speed limit. */
	foc_q e_min;                 /**< EMF magnitude below which the gain falls off. */
	struct foc_q_gain inv_e_min; /**< 1 / e_min. */
	foc_ang theta;               /**< Angle estimate. */
	foc_q omega;                 /**< Speed estimate. */
	foc_q err;                   /**< Normalised angle error of the latest step. */
	foc_q f_err;            /**< Normalised EMF rotation of the latest step (frequency aid). */
	foc_q f_lim;            /**< Limit of f_err (2 w_max ts). */
	foc_q e_mag;            /**< |e| of the latest EMF step. */
	struct foc_dq e_prev;   /**< Normalised EMF of the previous step, its PLL frame. */
	struct foc_q_sincos sc; /**< sin/cos of sc_theta, from the latest EMF step (for reuse). */
	foc_ang sc_theta;       /**< The angle sc belongs to. */
};

/** \brief Frequency-aid gain relative to Kp (as pmsm/foc.h). */
#define FOC_PLL_FLL_RATIO_Q FOC_Q(0.25)

/** \brief Set gains and limits; negative values count as 0, e_min at least 1 LSB. */
void foc_pll_init(struct foc_pll *p, struct foc_pi_gains g, foc_q ts, foc_q w_max, foc_q e_min);

/** \brief Restart at \p theta, \p omega (clamped to w_max). */
void foc_pll_reset(struct foc_pll *p, foc_ang theta, foc_q omega);

/** \brief Step on the back-EMF \p e. */
void foc_pll_step(struct foc_pll *p, struct foc_ab e);

/** \brief Step on an external angle error \p err ([-1, 1], ~rad) against \p theta_ref. */
void foc_pll_step_err(struct foc_pll *p, foc_q err, foc_ang theta_ref);

/** \brief Weighted mix: \p w (0..1) of the external error, the rest EMF. */
void foc_pll_step_mix(struct foc_pll *p, struct foc_ab e, foc_q err, foc_ang theta_ref, foc_q w);

/** \} */

/**
 * \name HF injection (hfi.c)
 * \{
 */

/** \brief Square-wave HF injection along the estimated d axis (as pmsm/foc.h). */
struct foc_hfi {
	struct {
		foc_q u;                /**< Signed amplitude (0: none). */
		foc_ang theta;          /**< Injection axis. */
		struct foc_q_sincos sc; /**< sin/cos of theta. */
	} h[FOC_DUTY_DELAY_MAX + 1U];
	unsigned int delay;
	struct foc_q_gain k_eps;  /**< (1 + k_s) / (2 k_s); 0 disables the error. */
	struct foc_q_gain di_min; /**< Smallest along-axis response per volt for a valid error. */
	foc_q u_prev;
	struct foc_ab i_prev;
	unsigned char have_prev;
	unsigned char pos;
};

/** \brief Accepted saliency range (as pmsm/foc.h). */
#define FOC_HFI_KS_MAX_Q   FOC_Q(0.9)
#define FOC_HFI_KS_MIN_Q   FOC_Q(0.01)
/** \brief Largest HF angle correction, rad (Q3.28). */
#define FOC_HFI_CORR_MAX_Q FOC_Q(0.5236)
/** \brief Points of the tabulated HF angle map. */
#define FOC_HFI_TAB_N      128U

/** \brief Fundamental and HF part of a sample. */
struct foc_hfi_split {
	struct foc_ab fund;
	struct foc_ab hf;
	unsigned char hf_valid;
};

/**
 * \brief Set up; \p di_min is the smallest along-axis response per volt
 *        (per unit current per unit voltage) for a valid error.
 */
void foc_hfi_init(struct foc_hfi *h, foc_q ks, unsigned int delay, struct foc_q_gain di_min);

/** \brief Clear the history; the next injection is positive. */
void foc_hfi_reset(struct foc_hfi *h);

/** \brief Split sample \p i into fundamental and HF response (see pmsm/foc.h). */
FOC_INLINE struct foc_hfi_split foc_hfi_split(struct foc_hfi *h, struct foc_ab i)
{
	struct foc_hfi_split r = {.fund = i, .hf = {0, 0}, .hf_valid = 0U};
	foc_q u = h->h[0].u;

	if (h->have_prev != 0U) {
		if (u != 0 || h->u_prev != 0) {
			r.fund.alpha = (foc_q)(((int64_t)i.alpha + h->i_prev.alpha) >> 1);
			r.fund.beta = (foc_q)(((int64_t)i.beta + h->i_prev.beta) >> 1);
		}
		if (u != 0) {
			foc_q da = foc_q_sub(i.alpha, h->i_prev.alpha);
			foc_q db = foc_q_sub(i.beta, h->i_prev.beta);

			r.hf.alpha = (u > 0) ? da : -da;
			r.hf.beta = (u > 0) ? db : -db;
			r.hf_valid = 1U;
		}
	}
	h->u_prev = u;
	h->i_prev = i;
	h->have_prev = 1U;
	return r;
}

/**
 * \brief HF angle error from a response in the frame of its injection axis
 *        (d along, q across) for the amplitude \p u (as pmsm/foc.h).
 */
FOC_INLINE foc_q foc_hfi_eps(const struct foc_hfi *h, struct foc_dq d, foc_q u)
{
	foc_q thr = foc_q_gmul(h->di_min, foc_q_abs(u));

	if (!(d.d > thr) || h->k_eps.m == 0) {
		return 0;
	}
	/* q / d; |q / d| > 8 saturates and the clamp below takes it. */
	foc_q r = foc_q_gmul_big(foc_q_recip(d.d), d.q);

	return foc_q_clamp(foc_q_gmul_big(h->k_eps, r), -FOC_Q_ONE, FOC_Q_ONE);
}

/** \brief HF angle error in [-1, 1] (~rad); 0 if the response is too small. */
FOC_INLINE foc_q foc_hfi_error(const struct foc_hfi *h, struct foc_ab hf)
{
	return foc_hfi_eps(h, foc_park(hf, h->h[0].sc), h->h[0].u);
}

/** \brief Injection voltage applied in the period the latest sample ends. */
FOC_INLINE struct foc_ab foc_hfi_applied(const struct foc_hfi *h)
{
	return (struct foc_ab){.alpha = foc_q_mul(h->h[0].u, h->h[0].sc.cos),
			       .beta = foc_q_mul(h->h[0].u, h->h[0].sc.sin)};
}

/** \brief Injection axis of that period. */
FOC_INLINE foc_ang foc_hfi_axis(const struct foc_hfi *h)
{
	return h->h[0].theta;
}

/** \brief Next injection along \p theta, amplitude \p vh (>= 0), sign alternating. */
FOC_INLINE struct foc_ab foc_hfi_inject(struct foc_hfi *h, foc_ang theta, struct foc_q_sincos sc,
					foc_q vh)
{
	foc_q a = (vh > 0) ? vh : 0;
	foc_q u = (h->pos != 0U) ? a : -a;
	unsigned int last = (h->delay < FOC_DUTY_DELAY_MAX) ? h->delay : FOC_DUTY_DELAY_MAX;

	for (unsigned int k = 0U; k < FOC_DUTY_DELAY_MAX; k++) {
		h->h[k] = h->h[k + 1U];
	}
	h->h[last].u = u;
	h->h[last].theta = theta;
	h->h[last].sc = sc;
	h->pos = (h->pos != 0U) ? 0U : 1U;
	return (struct foc_ab){.alpha = foc_q_mul(u, sc.cos), .beta = foc_q_mul(u, sc.sin)};
}

/** \} */

/**
 * \name Per-cycle controller (cycle.c)
 * \{
 */

/** \brief Consecutive PWM periods in one struct foc_rec. */
#define FOC_REC_N 2U

/**
 * \brief Consecutive PWM periods recorded by the controller for the thread's
 *        resistance estimator (as pmsm/foc.h).
 */
struct foc_rec {
	struct foc_ab i[FOC_REC_N + 1U];     /**< Samples, alpha/beta. */
	struct foc_duty_q16 duty[FOC_REC_N]; /**< Duty applied during period k. */
	foc_ang theta[FOC_REC_N];            /**< Angle at sample i[k]. */
	unsigned char use[FOC_REC_N];        /**< #FOC_RESIST_Q, #FOC_RESIST_D, or 0. */
	foc_q vbus;                          /**< Bus voltage at the last sample. */
	uint32_t req;                        /**< Requests (thread; store-release). */
	uint32_t done;                       /**< Requests answered (controller; store-release). */
	unsigned int k;                      /**< Samples taken of the record being filled. */
};

/** \brief Ask for a new record (thread). The previous one must not be read after this. */
FOC_INLINE void foc_rec_request(struct foc_rec *r)
{
	uint32_t n = __atomic_load_n(&r->req, __ATOMIC_RELAXED);

	__atomic_store_n(&r->req, n + 1U, __ATOMIC_RELEASE);
}

/** \brief The last request is answered: the record may be read (thread). */
FOC_INLINE bool foc_rec_ready(const struct foc_rec *r)
{
	return __atomic_load_n(&r->done, __ATOMIC_ACQUIRE) ==
	       __atomic_load_n(&r->req, __ATOMIC_RELAXED);
}

/**
 * \name Split cycle (foc_cycle_cfg.div > 1), as pmsm/foc.h
 * \{
 */

/** \brief Largest foc_cycle_cfg.div. */
#define FOC_DIV_MAX   8U
/** \brief Overruns in a row that trip with #FOC_FAULT_LATE. */
#define FOC_LATE_MAX  3U
/** \brief Duty pairs the slow step remembers. */
#define FOC_PAIR_HIST 4U

/** \brief One write of the fast path: what drove one PWM period. */
struct foc_tag {
	uint32_t pair;     /**< foc_pair.seq of the pair written. */
	unsigned char set; /**< 0: set A (+v_h), 1: set B (-v_h). */
	unsigned char on;  /**< The outputs were on. */
};

/** \brief Samples of one window, fast -> slow. */
struct foc_win {
	struct foc_abc i[FOC_DIV_MAX + 1U];   /**< i[0]: last sample of the window before. */
	struct foc_tag tag[FOC_DIV_MAX + 1U]; /**< What drove the period ending at i[k]. */
	foc_q vbus;                           /**< Bus voltage at the last sample. */
	uint32_t seq;                         /**< Window number, from 1. */
	unsigned int n;                       /**< Samples in the window. */
	unsigned int faults;                  /**< Unacknowledged fault bits of the fast path. */
};

/** \brief Duty pair, slow -> fast. */
struct foc_pair {
	struct foc_duty_q16 d[2]; /**< Set A, set B. */
	uint32_t seq;             /**< Slow step that made it; 0: none yet. */
	uint32_t win;             /**< Window it answers. */
	unsigned char on;         /**< The controller wants the outputs on. */
};

/** \brief What the slow step remembers of a pair it published. */
struct foc_pair_meta {
	uint32_t seq;             /**< foc_pair.seq; matched against foc_tag.pair. */
	struct foc_ab vf;         /**< Voltage without the injection (the current loop's output). */
	foc_q u;                  /**< Injection amplitude of set A (B: -u). */
	foc_ang axis;             /**< Injection axis. */
	struct foc_q_sincos sc;   /**< sin/cos of axis. */
	struct foc_duty_q16 d[2]; /**< Duties of sets A and B (struct foc_rec). */
};

/** \} */

/** \brief Per-PWM-cycle controller (as pmsm/foc.h, struct foc_cycle). */
struct foc_cycle {
	struct foc_current cur;
	struct foc_obs obs;
	struct foc_pll pll;
	struct foc_duty_hist hist;
	foc_q ts;
	struct foc_q_gain k_w; /**< Speed to angle per period (foc_ang). */
	foc_q w_max;
	foc_q i_trip, vbus_min, vbus_max;
	foc_ang theta_f; /**< Forced angle. */
	foc_q omega_f;   /**< foc_cmd.omega_f of this cycle, clamped to w_max. */
	/**
	 * PLL angles minus th_rot, one per active cycle, for foc_speed_step():
	 * entry k at k mod #FOC_SPEED_RING. Written by the interrupt only.
	 */
	foc_ang th_hist[FOC_SPEED_RING];
	uint32_t th_cnt;  /**< Entries written since init (store-release after the entry). */
	uint32_t th_base; /**< th_cnt at the last reset: older entries do not count. */
	foc_ang th_rot;   /**< 0 or half a turn. */
	enum foc_state state;
	unsigned int faults;
	unsigned int ext;
	unsigned int cfg_faults;
	unsigned int seq;
	struct foc_hfi hfi;
	unsigned char hfi_on;
	unsigned char hfi_req;
	unsigned char hfi_run;
	foc_q hfi_vh;
	foc_q hfi_w_lo, hfi_w_hi, hfi_w_off;
	struct foc_q_gain hfi_k_span;  /**< 1 / (w_hi - w_lo). */
	foc_q hfi_k_fade;              /**< Level change per cycle. */
	struct foc_q_gain hfi_inv_psi; /**< 1 / psi; m = 0: not used. */
	foc_q e_mag;
	foc_q hfi_level;
	foc_q hfi_s;
	foc_q hfi_w;
	foc_q hfi_eps;
	foc_q hfi_k_cross;
	foc_q hfi_offset;                  /**< rad, Q3.28. */
	foc_q hfi_tab[FOC_HFI_TAB_N + 1U]; /**< Map over one turn from 0, rad (Q3.28). */
	unsigned char hfi_corr_on;
	unsigned char meas_id;
	unsigned int meas_n;
	int64_t meas_sum;
	unsigned char flip_seen;
	uint32_t turns;
	foc_ang th_prev;
	unsigned int div;                       /**< foc_cycle_cfg.div, 1..#FOC_DIV_MAX. */
	struct foc_q_gain k_div;                /**< 1 / div. */
	struct foc_pair_meta pm[FOC_PAIR_HIST]; /**< Split cycle: the last pairs published. */
	struct foc_abc w_prev; /**< Window callback: the previous window's last sample. */
	/** Periods for the thread's resistance estimator, see struct foc_rec. */
	struct foc_rec rec;
};

/** \brief Compute gains and limits; start in STOP (as pmsm/foc.h). */
void foc_cycle_init(struct foc_cycle *c, const struct foc_cycle_cfg *cfg);

/**
 * \brief Run one PWM cycle (as pmsm/foc.h).
 *
 * \return Q16 duties for the next period; 32768 on all phases in STOP and FAULT.
 */
struct foc_duty_q16 foc_cycle_step(struct foc_cycle *c, const struct foc_cmd *cmd,
				   struct foc_abc i_abc, foc_q vbus, struct foc_status *st);

/** \brief Raise fault bits from outside; acts at the next step. */
FOC_INLINE void foc_cycle_trip(struct foc_cycle *c, unsigned int bits)
{
	c->ext |= bits;
}

/** \brief Fast path of the split cycle (as pmsm/foc.h). */
struct foc_fast {
	foc_q i_trip, vbus_min, vbus_max;
	unsigned int cfg_faults;
	unsigned int n;
	unsigned int delay;
	unsigned int k;
	unsigned char set;
	struct foc_tag wr[FOC_DUTY_DELAY_MAX + 1U];
	struct foc_pair pair;
	struct foc_win win;
	unsigned int faults;
	uint32_t trip_win;
	unsigned int ext;
	uint32_t late;
	unsigned int late_run;
};

/** \brief Result of foc_cycle_fast(). */
struct foc_fast_out {
	struct foc_duty_q16 duty;
	unsigned char on;
	unsigned char done;
};

/** \brief Set up the fast path for \p c (as pmsm/foc.h). */
void foc_fast_init(struct foc_fast *f, const struct foc_cycle *c);

/** \brief One PWM period of the fast path (as pmsm/foc.h). */
struct foc_fast_out foc_cycle_fast(struct foc_fast *f, const struct foc_pair *p, struct foc_abc i,
				   foc_q vbus);

/** \brief Raise fault bits from outside; act in the next foc_cycle_fast(). */
FOC_INLINE void foc_fast_trip(struct foc_fast *f, unsigned int bits)
{
	f->ext |= bits;
}

/** \brief One controller step on a window (as pmsm/foc.h). */
void foc_cycle_slow(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_win *w,
		    struct foc_status *st, struct foc_pair *p);

/** \brief One controller step on a window's samples (as pmsm/foc.h). */
void foc_cycle_win(struct foc_cycle *c, const struct foc_cmd *cmd, const struct foc_abc *i,
		   unsigned int n, unsigned int set0, foc_q vbus, struct foc_status *st,
		   struct foc_pair *p);

/**
 * \brief Speed average of the thread (as pmsm/foc.h, struct foc_speed).
 *
 * The PLL speed averaged over the last foc_cycle_cfg.omega_avg_angle of
 * rotation, from the cycle's per-cycle angle ring, then low-passed at
 * foc_cycle_cfg.bw_omega. Owned by the thread; reads struct foc_cycle only.
 */
struct foc_speed {
	foc_q ts;
	foc_q w_max;
	foc_q bw;                  /**< Low-pass corner, per unit; 0: none. */
	foc_q avg_rad;             /**< Window, rad (Q3.28); 0: off (the newest PLL speed). */
	int32_t avg_n_max;         /**< Longest window, cycles, Q16. */
	struct foc_q_gain k_ang2w; /**< Angle (foc_ang) per period to speed, Q20 output. */
	foc_q omega_f;             /**< The result. */
	foc_q k;                   /**< Low-pass coefficient for k_n cycles. */
	uint32_t k_n;              /**< Cycles \p k belongs to; 0: not computed. */
	uint32_t cnt;              /**< foc_cycle.th_cnt at the last step. */
	uint32_t base;             /**< foc_cycle.th_base at the last step. */
};

/** \brief Settings from the cycle's (\p ts, \p w_max, \p bw_omega, \p omega_avg_*). */
void foc_speed_init(struct foc_speed *sp, const struct foc_cycle_cfg *cfg);

/**
 * \brief Update from the angles \p c pushed since the last call (thread).
 *
 * Safe against foc_cycle_step() running meanwhile (lock-free: retried if
 * the interrupt overwrote what was read). A reset of the cycle (leaving
 * STOP) restarts at 0; no new angles (STOP, FAULT) keep the value.
 *
 * \return The averaged, low-passed speed, within +-w_max: put it in
 *         foc_status.omega_f before foc_seq_step(), which forwards it to
 *         the cycle in foc_cmd.omega_f.
 */
foc_q foc_speed_step(struct foc_speed *sp, const struct foc_cycle *c);

/** \} */

/* ---- Sequencer (lib/foc_fixed/seq.c, harm.c) ---- */

/**
 * \brief Fixed-point FOC core: harmonics and the sequencer
 * \defgroup pmsm_foc_fixed_seq Fixed-point sequencer
 * \{
 *
 * Units of the sequencer (thread side, 1 kHz typically):
 * - speeds: electrical, per unit of the speed base (foc_q); the float core
 *   uses mechanical rad/s, the motor glue converts (divide by pole pairs);
 * - positions: foc_pos, electrical (2^32 = one electrical turn), 0 where
 *   RUN began; mechanical = electrical / pole pairs;
 * - currents: per unit (foc_q);
 * - accelerations: speed change per step (foc_q);
 * - durations: steps;
 * - bandwidths: angular frequencies per unit of the speed base
 *   (2 pi f / speed base), as foc_cycle_cfg;
 * - the step period: foc_q_gain ts (step period times the speed base: it can
 *   exceed the Q3.28 range for fast motors).
 */

/** \brief a - b of two unwrapped angles, electrical angle units (2^32 a turn). */
FOC_INLINE int64_t foc_pos_sub(foc_pos a, foc_pos b)
{
	return (int64_t)((uint64_t)a - (uint64_t)b);
}

/** \brief Unwrapped angle from foc_status.turns and theta. */
FOC_INLINE foc_pos foc_pos_make(uint32_t turns, foc_ang theta)
{
	return (foc_pos)(((uint64_t)turns << 32) | theta);
}

/**
 * \brief Sum of the harmonics \p h[0..FOC_HARM_MAX) at \p theta, saturating.
 *
 * The angle of order n is n * theta modulo a turn (exact in foc_ang).
 */
foc_q foc_harm_eval(const struct foc_harm *h, foc_ang theta);

/** \brief As foc_harm_eval() over the first \p count entries of \p h only. */
foc_q foc_harm_eval_n(const struct foc_harm *h, unsigned int count, foc_ang theta);

/**
 * \brief Fourier fit of harmonics, as in pmsm/foc.h: sums x cos(n theta) and
 *        x sin(n theta) per order (64-bit), a = 2 / N sum x cos, b = 2 / N
 *        sum x sin.
 */
struct foc_harm_fit {
	unsigned int n[FOC_HARM_MAX]; /**< Orders; 0: unused. */
	int64_t sc[FOC_HARM_MAX];     /**< Sums of x cos, Q3.28. */
	int64_t ss[FOC_HARM_MAX];     /**< Sums of x sin, Q3.28. */
	uint32_t count;               /**< Samples; saturates (further samples dropped). */
};

/** \brief Start a fit for the orders \p n[0..FOC_HARM_MAX) (0: unused). */
void foc_harm_fit_init(struct foc_harm_fit *f, const unsigned int *n);
/** \brief Add one sample. */
void foc_harm_fit_add(struct foc_harm_fit *f, foc_ang theta, foc_q x);
/** \brief The fitted harmonics (all 0 before the first sample), saturating. */
void foc_harm_fit_get(const struct foc_harm_fit *f, struct foc_harm *h);

/** \brief Orders of the mechanical-order detent feedforward. */
#define FOC_SEQ_MECH_MAX       8U
/** \brief Highest order per turn of the mechanical-order detent feedforward. */
#define FOC_SEQ_MECH_ORDER_MAX 256U
/** \brief Low-pass of the alignment's signal and candidates, us. */
#define FOC_SEQ_ALIGN_TAU_US   10000U
/** \brief Most pole pairs foc_seq_mech_align_start() can tell apart. */
#define FOC_SEQ_ALIGN_MAX      32U
/** \brief Largest |position| of the position loop, electrical angle units (2^18 turns). */
#define FOC_SEQ_POS_MAX        ((int64_t)1 << 50)

/**
 * \brief Smallest polarity contrast |ratio - 1| accepted (0.01); below it the
 *        start fails with FOC_FAULT_HFI rather than guess.
 */
#define FOC_POL_MIN_CONTRAST FOC_Q(0.01)

/**
 * \brief Sequencer settings (see struct foc_seq_cfg in pmsm/foc.h for the
 *        behaviour; units at the top of this group).
 */
struct foc_seq_cfg {
	struct foc_q_gain ts;    /**< Step period, per unit time (ts * speed base). */
	uint32_t ts_us;          /**< Step period, us (alignment filter only). */
	unsigned int pole_pairs; /**< Number of pole pairs. */
	/**
	 * Speed change per step per unit of i_q (the rotor model): per unit
	 * electrical speed per step, pp K_t I_base ts / (J speed_base) with
	 * K_t = 1.5 pp psi. Speed-PI gains, acceleration feedforward and the
	 * speed observer follow from it; 0: no feedforward, no observer.
	 */
	struct foc_q_gain k_acc;
	foc_q bw_speed;      /**< Speed-loop crossover. */
	foc_q i_max;         /**< Speed-PI q-current limit. */
	foc_q i_start;       /**< ALIGN and IF current. */
	uint32_t t_align;    /**< ALIGN duration, steps. */
	foc_q accel_start;   /**< IF ramp, speed per step. */
	foc_q w_handover;    /**< Switch to the observer. */
	foc_q accel;         /**< RUN reference ramp, speed per step. */
	foc_q w_max;         /**< Largest target speed. */
	unsigned char hfi;   /**< Zero-speed start with HF injection. */
	uint32_t t_lock;     /**< HF_LOCK duration, steps. */
	foc_q i_pol;         /**< Polarity-test d bias. */
	uint32_t t_pol_ramp; /**< Bias ramp time (up and down each), steps. */
	uint32_t t_pol_meas; /**< Each measurement window, steps. */
	foc_q bw_pos;        /**< Position-loop gain K, per unit; 0: off (hfi only). */
	foc_pos lag;         /**< Speed mode: largest position error, electrical angle units. */
	foc_q bw_wfb;        /**< Speed-feedback low-pass corner; 0: off. */
	foc_q bw_obs;        /**< Speed observer, all three poles; 0: off. */
	foc_q bw_obs_loop;   /**< The speed PI on the observer at these poles; 0: off. */
	struct foc_harm detent[FOC_HARM_MAX];       /**< Detent feedforward, current. */
	struct foc_harm detent_m[FOC_SEQ_MECH_MAX]; /**< Per mechanical turn, current. */
};

/** \brief What RUN follows (position loop on). */
enum foc_seq_mode {
	FOC_SEQ_SPEED,    /**< foc_seq_set_speed(): ramped speed, position integrated. */
	FOC_SEQ_POSITION, /**< foc_seq_set_position(): trapezoid to a position. */
	FOC_SEQ_CURRENT,  /**< foc_seq_set_current(): fixed i_q, no speed or position loop. */
};

/** \brief Sequencer state, see struct foc_seq_cfg. */
struct foc_seq {
	struct foc_pi speed;
	struct foc_q_gain ts;
	uint32_t ts_us;
	unsigned int pp;
	foc_q i_max, i_start;
	foc_q i_max_cfg; /**< foc_seq_cfg.i_max; i_max is it times the derating. */
	uint32_t t_align;
	foc_q accel_start, w_handover, accel, w_max;
	unsigned char hfi;
	uint32_t t_lock;
	foc_q i_pol;
	uint32_t t_pol_ramp, t_pol_meas;
	struct foc_q_gain a2w;     /**< Angle units per step to speed. */
	struct foc_q_gain w2a;     /**< Speed to angle units per step. */
	struct foc_q_gain k_acc;   /**< See foc_seq_cfg.k_acc. */
	struct foc_q_gain k_ff;    /**< 1 / k_acc: current per speed change per step. */
	foc_q par_ref;             /**< Polarity test: response without bias. */
	foc_q pol_ratio;           /**< Last polarity test: response with / without bias. */
	unsigned char flip;        /**< Flip counter sent in foc_cmd.flip. */
	unsigned char pol_flipped; /**< The last polarity test flipped the angle. */
	enum foc_state state;
	unsigned int faults; /**< Fault bits that caused FAULT. */
	int dir;             /**< +1 or -1, fixed at start. */
	foc_q target;        /**< Requested speed. */
	foc_q w_ref;         /**< Ramped speed reference. */
	foc_q w_forced;      /**< Forced speed. */
	uint32_t t;          /**< Steps in the current state. */
	unsigned char run;   /**< Start requested and no stop since. */
	struct foc_cmd cmd;  /**< Last command written. */
	/* Position loop (k_pos nonzero); positions 0 at RUN entry. */
	struct foc_q_gain k_pos;     /**< Position gain, angle units to speed; zero: off. */
	foc_pos lag;                 /**< Speed-mode drag distance. */
	enum foc_seq_mode mode;      /**< What RUN follows. */
	foc_pos pos_target;          /**< Position mode: target. */
	foc_q w_move;                /**< Position mode: speed limit of the move. */
	foc_q iq_target;             /**< Current mode: i_q. */
	unsigned char origin_set;    /**< RUN has seen the controller in RUN: origin valid. */
	foc_pos origin;              /**< Electrical angle at position 0. */
	foc_pos ref;                 /**< Position reference, electrical. */
	foc_pos fb_prev;             /**< Measured angle at the previous step. */
	foc_q w_meas;                /**< Angle difference over the last step, as a speed. */
	foc_q a_wfb;                 /**< Speed-feedback low-pass weight, (0, 1]; 1: off. */
	foc_q w_fb;                  /**< Low-passed w_meas: the speed-PI feedback. */
	struct foc_q_gain obs_g[3];  /**< Observer gains (position, speed, disturbance). */
	struct foc_q_gain obs_gl[3]; /**< ... while the speed PI runs on it. */
	unsigned char obs_on;        /**< obs_g set. */
	unsigned char obs_fb;        /**< The speed PI runs on w_obs (obs_gl set). */
	int64_t obs_e;   /**< Observer: its position minus pos, speed x steps (Q3.28). */
	foc_q w_obs;     /**< Observer: speed (w_fb when off). */
	foc_q d_obs;     /**< Observer: disturbance, current. */
	foc_q i_acc;     /**< Observer input: i_q - i_det of the last step. */
	foc_pos pos;     /**< Measured position at the last step. */
	foc_pos pos_ref; /**< Position reference at the last step. */
	foc_q i_ff;      /**< Acceleration feedforward of the last step. */
	struct foc_harm detent[FOC_HARM_MAX];       /**< Detent feedforward. */
	foc_q i_det;                                /**< Detent feedforward of the last step. */
	struct foc_harm_fit fit;                    /**< Detent identification. */
	struct foc_harm detent_m[FOC_SEQ_MECH_MAX]; /**< Mechanical orders. */
	struct foc_harm_fit fit_m;                  /**< Their identification. */
	unsigned char fit_m_on;                     /**< fit_m collects samples. */
	unsigned char mech_ok;     /**< The mechanical frame is set (a RUN has begun). */
	unsigned char mech_placed; /**< detent_m is in this frame: applied. */
	/** pos + mech_off = electrical position in the mechanical frame. */
	foc_pos mech_off;
	foc_pos mech_last;                         /**< pos + mech_off at the last RUN step. */
	foc_ang th_last;                           /**< Electrical angle at the last RUN step. */
	foc_q i_det_m;                             /**< Mechanical-order part of i_det. */
	struct foc_harm align_h[FOC_SEQ_MECH_MAX]; /**< Alignment: the terms to place. */
	int64_t align_c[FOC_SEQ_ALIGN_MAX];        /**< Per candidate: sum of x p_k. */
	int64_t align_p[FOC_SEQ_ALIGN_MAX];        /**< Per candidate: sum of p_k^2. */
	int64_t align_ps[FOC_SEQ_ALIGN_MAX];       /**< Per candidate: sum of p_k. */
	int64_t align_x;                           /**< Sum of x^2. */
	int64_t align_xs;                          /**< Sum of x. */
	uint32_t align_n;                          /**< Number of samples. */
	foc_q align_xf;                            /**< x low-passed. */
	uint32_t align_wait;                       /**< Steps the filters have settled. */
	foc_q align_pf[FOC_SEQ_ALIGN_MAX];         /**< Per candidate: p_k low-passed. */
	struct foc_q_sincos align_rot[FOC_SEQ_ALIGN_MAX]; /**< Rotation by j / count turns. */
	unsigned char align_on; /**< Alignment: 1 filters settle, 2 collects. */
	unsigned char fit_on;   /**< The fit collects samples. */
	foc_q w_cmd;            /**< Speed setpoint to the speed PI at the last step. */
};

/**
 * \brief Speed-PI gains for a crossover \p bw (per unit) with the rotor model
 *        \p k_acc and step \p ts: kp = bw ts / k_acc, ki_ts = kp bw ts / 4
 *        (the PI zero at a quarter of the crossover, as pmsm/foc.h).
 *        Zero gains when \p k_acc or \p bw is not positive.
 */
void foc_gains_speed(struct foc_q_gain k_acc, struct foc_q_gain ts, foc_q bw, struct foc_q_gain *kp,
		     struct foc_q_gain *ki_ts);

/** \brief Compute gains, clamp the settings (negative values count as 0); start in STOP. */
void foc_seq_init(struct foc_seq *s, const struct foc_seq_cfg *cfg);
/** \brief Request a start towards \p w (sign = direction); ignored unless in STOP. */
void foc_seq_start(struct foc_seq *s, foc_q w);
/** \brief Change the target speed (clamped as pmsm/foc.h); speed mode. */
void foc_seq_set_speed(struct foc_seq *s, foc_q w);
/**
 * \brief Position mode: move to \p pos (clamped to +-#FOC_SEQ_POS_MAX) at up
 *        to \p w (<= 0: w_max; at most w_max). Position loop only.
 * \return true if accepted.
 */
bool foc_seq_set_position(struct foc_seq *s, foc_pos pos, foc_q w);
/**
 * \brief Replace the detent table: coefficients clamped to +-i_max, orders 0 or above
 *        #FOC_HARM_ORDER_MAX dropped.
 */
void foc_seq_set_detent(struct foc_seq *s, const struct foc_harm *h);
/** \brief Start identifying the detent feedforward (see pmsm/foc.h). */
void foc_seq_fit_start(struct foc_seq *s, const unsigned int *n);
/** \brief Stop and return the fit; \p count (if not NULL) gets the samples. */
void foc_seq_fit_stop(struct foc_seq *s, struct foc_harm *h, unsigned int *count);
/** \brief Replace the mechanical-order detent feedforward (see pmsm/foc.h). */
void foc_seq_set_detent_mech(struct foc_seq *s, const struct foc_harm *h);
/** \brief Start identifying the mechanical-order detent. */
void foc_seq_fit_start_mech(struct foc_seq *s, const unsigned int *n);
/** \brief Stop it and return the fit. */
void foc_seq_fit_stop_mech(struct foc_seq *s, struct foc_harm *h, unsigned int *count);
/** \brief Start placing the mechanical-order terms \p h in the present frame. */
void foc_seq_mech_align_start(struct foc_seq *s, const struct foc_harm *h);
/**
 * \brief Pick the best candidate, shift the frame by it, switch the terms on.
 * \param corr If not NULL: normalised correlation of the best one, Q3.28.
 * \return The candidate (0..pole_pairs-1), or -1 without samples.
 */
int foc_seq_mech_align_stop(struct foc_seq *s, foc_q *corr);
/** \brief Speed-feedback low-pass of the position loop; \p bw <= 0: off. */
void foc_seq_set_speed_filter(struct foc_seq *s, foc_q bw);
/** \brief Speed observer poles; \p bw <= 0 or above a fifth of the step rate: off. */
void foc_seq_set_observer(struct foc_seq *s, foc_q bw);
/** \brief The speed PI on the observer's speed with its poles at \p bw; off: back. */
void foc_seq_set_observer_feedback(struct foc_seq *s, foc_q bw);
/** \brief Change the speed-PI crossover (integrator kept) and, with the position loop, its gain. */
void foc_seq_set_gains(struct foc_seq *s, foc_q bw_speed, foc_q bw_pos);
/** \brief Current mode: i_q = \p iq (clamped to +-i_max). Position loop only. */
bool foc_seq_set_current(struct foc_seq *s, foc_q iq);
/** \brief Scale the q-current limit by \p k, 0 .. #FOC_Q_ONE (clamped), as pmsm/foc.h. */
void foc_seq_derate(struct foc_seq *s, foc_q k);

/** \brief Whether foc_seq_set_position() is available. */
FOC_INLINE bool foc_seq_has_position(const struct foc_seq *s)
{
	return s->hfi != 0U && s->k_pos.m > 0;
}

/** \brief Request a stop; also clears a FAULT. Takes effect at the next step. */
FOC_INLINE void foc_seq_stop(struct foc_seq *s)
{
	s->run = 0U;
}

/** \brief Run one sequencer step on the latest status and write the command. */
const struct foc_cmd *foc_seq_step(struct foc_seq *s, const struct foc_status *st);

/** \} */

/**
 * \name Bridge model (v5, W3.1; thread only)
 *
 * As in pmsm/foc.h (struct foc_bridge there documents the model), per
 * unit: times, resistances and inductances of the derived bases, board
 * temperatures in milli-degrees C, the temperature coefficient in ppm/K.
 * Inside, times are fractions of the PWM period and the flux enters
 * through ts / L, so nothing leaves +-8 per unit for any motor that
 * foc_bridge_init() accepts. Uses 64-bit division: thread, not the
 * per-cycle path.
 * \{
 */

/** \brief Model state; set by foc_bridge_init(). */
struct foc_bridge {
	foc_q k[3];        /**< t_dead / ts per leg. */
	foc_q i_dead;      /**< Soft-sign width, per unit; 0 = hard sign. */
	foc_q r_hs[3];     /**< High-side on-resistance per leg at t_ref. */
	foc_q r_ls[3];     /**< Low-side on-resistance per leg at t_ref. */
	foc_q r_sh[3];     /**< Shunt per leg. */
	int32_t alpha_ppm; /**< Temperature coefficient of r_hs, r_ls, ppm/K. */
	int32_t t_ref_mc;  /**< Board temperature of r_hs, r_ls, milli-deg C. */
	foc_q g_d;         /**< ts / L_d: current per voltage and period; 0 = ideal bridge. */
	foc_q g_q;         /**< ts / L_q. */
	foc_q rho_d;       /**< rs ts / L_d (< 1/2). */
	foc_q rho_q;       /**< rs ts / L_q. */
};

/** \brief Parameters of foc_bridge_init(), per unit. */
struct foc_bridge_params {
	foc_q t_dead[3];   /**< Effective dead time per edge, legs a, b, c; 0 .. ts / 10. */
	foc_q i_dead;      /**< Soft-sign width (node capacitance); 0 = hard sign. */
	foc_q r_hs[3];     /**< High-side on-resistance per leg at t_ref. */
	foc_q r_ls[3];     /**< Low-side on-resistance per leg at t_ref. */
	foc_q r_shunt[3];  /**< Low-side shunt per leg (no temperature coefficient). */
	int32_t alpha_ppm; /**< Temperature coefficient of r_hs and r_ls, ppm/K; |.| <= 100000. */
	int32_t t_ref_mc;  /**< Board temperature at which r_hs and r_ls hold, milli-deg C. */
	foc_q ld;          /**< Incremental d inductance for the ripple. */
	foc_q lq;          /**< Incremental q inductance for the ripple. */
	foc_q rs;          /**< Phase resistance for the ripple (0 = ignore); rs ts < min(L) / 2. */
	foc_q ts;          /**< PWM period, > 0; ts / L <= 4 on both axes. */
};

/** \brief Board temperature range of foc_bridge_drop(), milli-deg C; outside saturates. */
#define FOC_BRIDGE_T_MIN_MC (-60000)
/** \brief See #FOC_BRIDGE_T_MIN_MC. */
#define FOC_BRIDGE_T_MAX_MC 200000

/**
 * \brief Set the bridge model from its parameters.
 *
 * \return true if every parameter is in range; otherwise the model is an
 *         ideal bridge (both functions return 0) and false is returned.
 */
bool foc_bridge_init(struct foc_bridge *b, const struct foc_bridge_params *p);

/** \brief One PWM period, the input of foc_bridge_dead_time(). */
struct foc_bridge_period {
	struct foc_duty_q16 duty; /**< Duties applied during the period. */
	struct foc_ab i0;         /**< Current at the start of the period (its sample). */
	struct foc_ab i1;         /**< Current at the end of the period (the next sample). */
	struct foc_q_sincos sc;   /**< sin/cos of the rotor d axis (for L_d, L_q). */
	foc_q vbus;               /**< Bus voltage; negative counts as 0. */
};

/**
 * \brief Mean voltage the dead time adds during one period, alpha/beta.
 *
 * sin/cos outside [-1, 1] count as the axis at 0. Each leg contributes at
 * most vbus t_dead / ts, or its pulse.
 */
struct foc_ab foc_bridge_dead_time(const struct foc_bridge *b, const struct foc_bridge_period *in);

/**
 * \brief Mean voltage the on-resistances and shunts add, alpha/beta; as in
 *        pmsm/foc.h, \p t_pcb_mc saturating to the board range.
 */
struct foc_ab foc_bridge_drop(const struct foc_bridge *b, struct foc_ab i, struct foc_duty_q16 duty,
			      int32_t t_pcb_mc);

/** \} */

/**
 * \name Resistance estimator (v5, W3.2; thread only)
 *
 * As in pmsm/foc.h (struct foc_resist_params there documents the method),
 * per unit: states Q3.28, variances int64 with #FOC_VAR_FRAC fractional
 * bits (per unit squared), block sums int64. Uses foc_i64_muldiv() and
 * 64-bit division: thread, not the per-cycle path.
 * \{
 */

/** \brief Fractional bits of the estimator variances (int64, per unit squared). */
#define FOC_VAR_FRAC 56
/** \brief 1.0 per unit squared as a variance. */
#define FOC_VAR_ONE  ((int64_t)1 << FOC_VAR_FRAC)

/** \brief Parameters of foc_resist_init(), per unit. */
struct foc_resist_params {
	foc_q r0;             /**< Prior winding resistance, (0, 4). */
	foc_q psi0;           /**< Prior flux linkage, (0, 5). */
	foc_q r_sigma0;       /**< Prior standard deviation of R, (0, r0]; also its cap. */
	foc_q psi_sigma0;     /**< Prior standard deviation of psi, (0, psi0]. */
	foc_q r_rate;         /**< Random walk of R per sqrt(s), [0, r0]. */
	foc_q psi_rate;       /**< Random walk of psi per sqrt(s), [0, psi0]. */
	foc_q v_floor;        /**< Model error of a block mean, voltage. */
	foc_q i_min;          /**< Smallest mean |i| of a block. */
	foc_q di_max;         /**< Largest range of |i| within a block. */
	foc_q dw_max;         /**< Largest range of omega within a block. */
	uint32_t t_block_us;  /**< Time one block spans, microseconds. */
	unsigned int n_block; /**< Periods per block, 2 .. #FOC_RESIST_N_MAX. */
	foc_q ld;             /**< d inductance for the flux, > 0. */
	foc_q lq;             /**< q inductance for the flux, > 0. */
	foc_q ts;             /**< PWM period. */
};

/** \brief Largest foc_resist_params.n_block. */
#define FOC_RESIST_N_MAX 100000U

/** \brief foc_resist_period.use: the q equation holds (closed loop, RUN). */
#define FOC_RESIST_Q 1U
/** \brief foc_resist_period.use: the d equation too (the angle does not depend on R). */
#define FOC_RESIST_D 2U

/** \brief One PWM period, the input of foc_resist_period(). */
struct foc_resist_period {
	struct foc_bridge_period b; /**< Duties, samples at both ends, sin/cos at i0, vbus. */
	foc_q omega;                /**< Smoothed electrical speed. */
	int32_t t_pcb_mc;           /**< Board temperature, milli-deg C (bridge drop). */
	unsigned char use;          /**< #FOC_RESIST_Q, #FOC_RESIST_D; 0: counts as time only. */
};

/** \brief What the last closed block did; as in pmsm/foc.h. */
enum foc_resist_gate {
	FOC_RESIST_OPEN = 0,
	FOC_RESIST_UPDATED,
	FOC_RESIST_FEW,
	FOC_RESIST_LOW_I,
	FOC_RESIST_UNSTEADY,
};

/** \brief State of the estimator; read r, psi, p_rr, p_pp, updates, r_meas, r_meas_var. */
struct foc_resist {
	foc_q r;                   /**< Winding resistance estimate. */
	foc_q psi;                 /**< Flux linkage estimate. */
	int64_t p_rr;              /**< Variance of r, #FOC_VAR_FRAC. */
	int64_t p_rp;              /**< Covariance. */
	int64_t p_pp;              /**< Variance of psi. */
	uint32_t updates;          /**< Blocks taken. */
	enum foc_resist_gate gate; /**< Result of the last closed block. */
	foc_q r_meas;              /**< The last block's own R measurement; as in pmsm/foc.h. */
	int64_t r_meas_var;        /**< Its variance, #FOC_VAR_FRAC; 0 = none. */
	struct foc_bridge br;
	struct foc_resist_params p;
	int64_t q_rr, q_pp;     /**< Random-walk variance per block. */
	int64_t var_r0, var_p0; /**< Prior variances (caps). */
	/* Block sums: z relative to its first value, squares >> 10. */
	unsigned int n, nq, nd;
	foc_q zq_ref, zd_ref;
	int64_t zq, zq2, iq, w, id_q, zd, zd2, id;
	foc_q i_lo, i_hi, w_lo, w_hi;
};

/**
 * \brief Set the estimator to its prior; \p br is the bridge model (copied).
 *
 * \return true if every parameter is in range; otherwise the estimator
 *         holds r = psi = 0, never updates, and false is returned.
 */
bool foc_resist_init(struct foc_resist *e, const struct foc_resist_params *p,
		     const struct foc_bridge *br);

/**
 * \brief Add one period; every n_block periods the block closes and, if it
 *        passes the gates, updates the estimate. The estimate stays within
 *        [r0 / 2, 2 r0] and [psi0 / 1.5, 1.5 psi0].
 *
 * \return #FOC_RESIST_OPEN, or the gate result of the block it closed.
 */
enum foc_resist_gate foc_resist_period(struct foc_resist *e, const struct foc_resist_period *in);

/** \} */

/**
 * \name Thermal model (v5, W3.3; thread only)
 *
 * As in pmsm/foc.h (struct foc_thermal_params there documents the model).
 * Temperatures int64 in micro-degrees C, their variances in micro-K
 * squared, the loss per unit of power (voltage base x current base).
 * \{
 */

/** \brief Parameters of foc_thermal_init(). */
struct foc_thermal_params {
	foc_q r_ref;         /**< Winding resistance at t_ref, per unit (calibration, R_0). */
	int32_t t_ref_mc;    /**< Temperature of r_ref, milli-deg C. */
	int32_t alpha_ppm;   /**< Temperature coefficient of the winding, ppm/K, 1 .. 20000. */
	uint32_t tau_ms;     /**< c_th r_th, milliseconds, > 0. */
	int32_t r_th_mk;     /**< Node to ambient, milli-K per unit of power, > 0. */
	foc_q p_w1;          /**< Loss per unit of |omega|, power; 0 = none. */
	foc_q p_w2;          /**< Loss per unit of omega^2, power; 0 = none. */
	int32_t t0_mc;       /**< Start temperature of winding and ambient (soaked), milli-deg C. */
	int32_t t_sigma0_mk; /**< Its standard deviation, milli-K, > 0. */
	int32_t w_rate_mk;   /**< Random walk of T_w, milli-K per sqrt(s), >= 0. */
	int32_t amb_rate_mk; /**< Random walk of T_amb, milli-K per sqrt(s), >= 0. */
};

/** \brief Temperature range of the estimates, micro-deg C; they saturate there. */
#define FOC_THERMAL_T_MIN_UC (-60000000LL)
/** \brief Upper end of the estimates' range, micro-deg C. */
#define FOC_THERMAL_T_MAX_UC 250000000LL
/** \brief Cap of the temperature variances, micro-K^2 (100 K standard deviation). */
#define FOC_THERMAL_VAR_MAX  10000000000000000LL

/** \brief State of the thermal model; read tw_uc, tamb_uc, p_ww, p_aa, updates. */
struct foc_thermal {
	int64_t tw_uc;    /**< Winding temperature estimate, micro-deg C. */
	int64_t tamb_uc;  /**< Ambient temperature estimate, micro-deg C. */
	int64_t p_ww;     /**< Variance of tw, micro-K^2. */
	int64_t p_wa;     /**< Covariance. */
	int64_t p_aa;     /**< Variance of tamb. */
	foc_q p_loss;     /**< Loss of the last prediction step, per unit power. */
	uint32_t updates; /**< Measurements taken. */
	struct foc_thermal_params p;
};

/**
 * \brief Set the model to its soaked start.
 *
 * \return true if every parameter is in range; otherwise the model holds
 *         tw = tamb = 0 with the variance cap, never changes, and false is
 *         returned.
 */
bool foc_thermal_init(struct foc_thermal *t, const struct foc_thermal_params *p);

/**
 * \brief Advance the model by \p dt_us microseconds; \p i2 is the mean
 *        |i|^2 over the step (per unit squared, negative counts as 0),
 *        \p omega the mean electrical speed.
 */
void foc_thermal_predict(struct foc_thermal *t, uint32_t dt_us, foc_q i2, foc_q omega);

/**
 * \brief Take a winding resistance \p r (per unit) with variance \p r_var
 *        (#FOC_VAR_FRAC), e.g. foc_resist.r_meas / r_meas_var.
 *
 * \return true if taken; false for r <= 0, r_var <= 0 or an uninitialised model.
 */
bool foc_thermal_update(struct foc_thermal *t, foc_q r, int64_t r_var);

/** \} */

/**
 * \name Winding temperature while the drive runs (v5, W4.2; thread only)
 *
 * As in pmsm/foc.h (struct foc_temp_params there documents it); board and
 * winding temperatures in milli-degrees C, the derating factor per unit.
 * \{
 */

/** \brief Parameters of foc_temp_init(). */
struct foc_temp_params {
	struct foc_bridge_params bridge;
	struct foc_resist_params resist;
	struct foc_thermal_params thermal;
	int32_t t_pcb_mc;   /**< Board temperature, milli-deg C. */
	int32_t t_limit_mc; /**< Winding limit of the derating, milli-deg C. */
	int32_t t_band_mk;  /**< Width of the derating ramp below it, milli-K; 0: no derating. */
};

/** \brief State; read resist, thermal (tw_uc, tamb_uc), derate. */
struct foc_temp {
	struct foc_resist resist;
	struct foc_thermal thermal;
	int32_t t_pcb_mc;
	int64_t t_limit_uc; /**< Limit, micro-deg C. */
	int64_t t_band_uc;  /**< Band, micro-K; 0: no derating. */
	foc_q derate;       /**< Current-limit factor, 0 .. #FOC_Q_ONE. */
	uint32_t recs;      /**< Records taken. */
	bool ok;            /**< Every part accepted its parameters. */
};

/** \brief Set the parts from their parameters (as pmsm/foc.h). */
bool foc_temp_init(struct foc_temp *t, const struct foc_temp_params *p);

/**
 * \brief One thread step of \p dt_us microseconds (as pmsm/foc.h); \p i2
 *        per unit squared, used without a record.
 */
void foc_temp_step(struct foc_temp *t, const struct foc_rec *r, foc_q omega, foc_q i2,
		   uint32_t dt_us);

/** \brief Range of the factor foc_temp_reset() applies to r0, per unit. */
#define FOC_TEMP_R_FACTOR_MIN (FOC_Q_ONE / 2)
/** \brief See #FOC_TEMP_R_FACTOR_MIN. */
#define FOC_TEMP_R_FACTOR_MAX (2 * FOC_Q_ONE)

/**
 * \brief Start over soaked at \p ambient_mc milli-deg C (as pmsm/foc.h);
 *        false and nothing changed outside #FOC_THERMAL_T_MIN_UC ..
 *        #FOC_THERMAL_T_MAX_UC, if \p t did not initialise or the scaled
 *        prior is out of range.
 */
bool foc_temp_reset(struct foc_temp *t, int32_t ambient_mc);

/** \} */

#ifdef __cplusplus
}
#endif

#endif /* PMSM_FOC_FIXED_H_ */
