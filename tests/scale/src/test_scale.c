/*
 * SPDX-License-Identifier: MIT
 *
 * Fixed-point per-unit bases from the devicetree (pmsm/scale.h): each base
 * against a double-precision reference from the app.overlay numbers, the
 * maximum over the motors, and the conversions.
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/power_stage_scale.h>
#include <pmsm/scale.h>
#include <pmsm/motors/fit1036.h>

#define PI_D 3.14159265358979323846

#define M0 DT_NODELABEL(motor0)
#define M1 DT_NODELABEL(motor1)

/* Integer \p got equals \p want up to rounding (here and in the rounded bases, 1e-6). */
#define assert_round(got, want)                                                                    \
	zassert_true(fabs((double)(got) - (want)) <= 1.0 + 1e-6 * fabs(want), "%s: %f vs %f",      \
		     #got, (double)(got), (double)(want))

/* Hand-checked reference values of app.overlay. */
#define I_BASE (2048.0 * 2000.0)                                 /* uA: motor1, 2000 uA per count */
#define V_BASE 30000.0                                           /* mV: motor0 */
#define W_BASE (3000.0 * 4.0 * 2.0 * 2.0 * PI_D / 60.0 * 1000.0) /* mrad/s: motor1 */

ZTEST(scale, test_adc12_lsb)
{
	/* IHM16M1: 3.3 V, gain 1.528, 0.33 Ohm, divider 16. */
	double i = 3.3 / 4096.0 / (1.528 * 0.33) * 1e6;
	double v = 3.3 / 4096.0 * 16.0 * 1e6;

	zassert_equal(PMSM_ADC12_CURRENT_LSB_UA(3300, 1528, 330000), (uint32_t)lround(i));
	zassert_equal(PMSM_ADC12_CURRENT_LSB_UA(3300, 1528, 330000), IHM16M1_CURRENT_LSB_MICROAMPS);
	zassert_equal(PMSM_ADC12_VBUS_LSB_UV(3300, 16000), (uint32_t)lround(v));
}

/* The count values of any power-stage compatible, by its properties. */
ZTEST(scale, test_ps_lsb_any_driver)
{
	zassert_equal(PMSM_PS_CURRENT_LSB_UA(DT_NODELABEL(ext_lsb)), 1234U);
	zassert_equal(PMSM_PS_VBUS_LSB_UV(DT_NODELABEL(ext_lsb)), 5678U);
	zassert_equal(PMSM_PS_CURRENT_LSB_UA(DT_NODELABEL(ext_shunt)),
		      PMSM_ADC12_CURRENT_LSB_UA(3300, 1528, 330000));
	zassert_equal(PMSM_PS_VBUS_LSB_UV(DT_NODELABEL(ext_shunt)),
		      PMSM_ADC12_VBUS_LSB_UV(3300, 16000));
	/* The sim stage: its own properties. */
	zassert_equal(PMSM_PS_CURRENT_LSB_UA(DT_NODELABEL(ps1)), 2000U);
	zassert_equal(PMSM_PS_VBUS_LSB_UV(DT_NODELABEL(ps1)), 1000U);
}

ZTEST(scale, test_per_motor_bases)
{
	zassert_equal(PMSM_MOTOR_BASE_CURRENT_UA(M0), 2048U * 1598U);
	zassert_equal(PMSM_MOTOR_BASE_CURRENT_UA(M1), 2048U * 2000U);
	zassert_equal(PMSM_MOTOR_BASE_VOLTAGE_MV(M0), 30000U);
	zassert_equal(PMSM_MOTOR_BASE_VOLTAGE_MV(M1), 24000U);
	assert_round(PMSM_MOTOR_BASE_SPEED_MRAD_S(M0), 950.0 * 11.0 * 4.0 * PI_D / 60.0 * 1000.0);
	assert_round(PMSM_MOTOR_BASE_SPEED_MRAD_S(M1), W_BASE);
}

ZTEST(scale, test_global_bases_are_maxima)
{
	zassert_equal(PMSM_BASE_CURRENT_UA, (uint64_t)I_BASE);
	zassert_equal(PMSM_BASE_VOLTAGE_MV, (uint64_t)V_BASE);
	zassert_equal(PMSM_BASE_SPEED_MRAD_S, PMSM_MOTOR_BASE_SPEED_MRAD_S(M1));
	assert_round(PMSM_BASE_SPEED_MRAD_S, W_BASE);
}

ZTEST(scale, test_derived_bases)
{
	double w = W_BASE * 1e-3;                     /* rad/s */
	double r = (V_BASE * 1e-3) / (I_BASE * 1e-6); /* Ohm */

	assert_round(PMSM_BASE_TIME_NS, 1e9 / w);
	assert_round(PMSM_BASE_RESISTANCE_UOHM, r * 1e6);
	assert_round(PMSM_BASE_INDUCTANCE_NH, r / w * 1e9);
	assert_round(PMSM_BASE_FLUX_NWB, V_BASE * 1e-3 / w * 1e9);
}

ZTEST(scale, test_conversions)
{
	double one = 268435456.0;
	double w = W_BASE * 1e-3;
	double r = (V_BASE * 1e-3) / (I_BASE * 1e-6);

	zassert_equal(PMSM_PU_CURRENT(PMSM_BASE_CURRENT_UA), 1 << 28);
	zassert_equal(PMSM_PU_VOLTAGE(15000), 1 << 27);
	/* motor1's count is exactly 2^-11 of the base: a shift. */
	zassert_equal(PMSM_PU_CURRENT_LSB(M1), 1 << 17);
	assert_round(PMSM_PU_CURRENT_LSB(M0), 1598.0 / I_BASE * one);
	assert_round(PMSM_PU_VBUS_LSB(M0), 1.0 / V_BASE * one); /* 1 mV per count */
	assert_round(PMSM_PU_RESISTANCE(FIT1036_RESISTANCE_MICRO_OHMS),
		     FIT1036_RESISTANCE_MICRO_OHMS * 1e-6 / r * one);
	assert_round(PMSM_PU_INDUCTANCE(FIT1036_INDUCTANCE_NANO_HENRIES),
		     FIT1036_INDUCTANCE_NANO_HENRIES * 1e-9 * w / r * one);
	assert_round(PMSM_PU_FLUX(FIT1036_FLUX_LINKAGE_MICRO_WEBERS),
		     FIT1036_FLUX_LINKAGE_MICRO_WEBERS * 1e-6 * w / (V_BASE * 1e-3) * one);
	assert_round(PMSM_PU_CYCLE_TIME(M0), w / 20000.0 * one);
	assert_round(PMSM_PU_CYCLE_TIME(M1), w / 36000.0 * one);
	assert_round(PMSM_PU_SPEED(1000000), 1000.0 / w * one);
	/* Largest value the format holds is just below 8 bases. */
	zassert_true(PMSM_PU_FITS(7 * PMSM_BASE_VOLTAGE_MV, PMSM_BASE_VOLTAGE_MV));
	zassert_false(PMSM_PU_FITS(8 * PMSM_BASE_VOLTAGE_MV, PMSM_BASE_VOLTAGE_MV));
}

ZTEST_SUITE(scale, NULL, NULL, NULL, NULL, NULL);
