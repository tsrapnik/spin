/*
 * SPDX-License-Identifier: MIT
 *
 * Value of one sample count of a power stage, from its devicetree node, as
 * integer constant expressions (the drivers report the same numbers in
 * power_stage_info). Used by the drivers and by the fixed-point scales
 * (pmsm/scale.h).
 */

#ifndef PMSM_POWER_STAGE_SCALE_H_
#define PMSM_POWER_STAGE_SCALE_H_

#include <stdint.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief Power-stage scales
 * \defgroup pmsm_power_stage_scale Power-stage scales
 * \ingroup pmsm_power_stage
 * \{
 */

/** \brief Counts of a 12-bit ADC. */
#define PMSM_ADC12_COUNTS 4096U

/**
 * \brief Current per count of a 12-bit ADC behind a shunt amplifier, uA, rounded.
 *
 * vref / 4096 / (gain * shunt).
 *
 * \param vref_mv ADC reference, mV.
 * \param gain_pm Amplifier gain, V/V times 1000.
 * \param shunt_uohm Shunt, uOhm.
 */
#define PMSM_ADC12_CURRENT_LSB_UA(vref_mv, gain_pm, shunt_uohm)                                    \
	((uint32_t)(((uint64_t)(vref_mv) * 1000000000000ULL +                                      \
		     (uint64_t)PMSM_ADC12_COUNTS * (gain_pm) * (shunt_uohm) / 2U) /                \
		    ((uint64_t)PMSM_ADC12_COUNTS * (gain_pm) * (shunt_uohm))))

/**
 * \brief Bus voltage per count of a 12-bit ADC behind a divider, uV, rounded.
 *
 * \param vref_mv ADC reference, mV.
 * \param div_pm Bus voltage over ADC input voltage, times 1000.
 */
#define PMSM_ADC12_VBUS_LSB_UV(vref_mv, div_pm)                                                    \
	((uint32_t)(((uint64_t)(vref_mv) * (div_pm) + PMSM_ADC12_COUNTS / 2U) / PMSM_ADC12_COUNTS))

/** \cond INTERNAL_HIDDEN */
#define Z_PMSM_PS_SHUNT_I_LSB_UA(node)                                                             \
	PMSM_ADC12_CURRENT_LSB_UA(DT_PROP(node, adc_vref_millivolts),                              \
				  DT_PROP(node, current_amp_gain_permille),                        \
				  DT_PROP(node, current_sense_micro_ohms))
#define Z_PMSM_PS_SHUNT_VBUS_LSB_UV(node)                                                          \
	PMSM_ADC12_VBUS_LSB_UV(DT_PROP(node, adc_vref_millivolts),                                 \
			       DT_PROP(node, vbus_gain_permille))
#define Z_PMSM_PS_HAS_SHUNT_I(node)                                                                \
	UTIL_AND(DT_NODE_HAS_PROP(node, adc_vref_millivolts),                                      \
		 UTIL_AND(DT_NODE_HAS_PROP(node, current_amp_gain_permille),                       \
			  DT_NODE_HAS_PROP(node, current_sense_micro_ohms)))
#define Z_PMSM_PS_HAS_SHUNT_VBUS(node)                                                             \
	UTIL_AND(DT_NODE_HAS_PROP(node, adc_vref_millivolts),                                      \
		 DT_NODE_HAS_PROP(node, vbus_gain_permille))
/*
 * Neither form: an undeclared identifier, so the build stops here with the
 * properties to add in its name.
 */
#define Z_PMSM_PS_NO_SCALE(node)                                                                   \
	pmsm_power_stage_needs_current_lsb_microamps_vbus_lsb_microvolts_or_shunt_properties
/** \endcond */

/**
 * \brief Current per count of power-stage node \p node, uA
 *        (power_stage_info.current_lsb_ua).
 *
 * Works for any power-stage compatible, in-tree or not, by its properties:
 * - `current-lsb-microamps`, if the node has it (the sim stage; a driver
 *   whose count value is not a 12-bit shunt amplifier states it this way);
 * - else `adc-vref-millivolts`, `current-amp-gain-permille` and
 *   `current-sense-micro-ohms`: a 12-bit ADC behind a shunt amplifier
 *   (#PMSM_ADC12_CURRENT_LSB_UA; the STM32 stage);
 * - else the build fails.
 *
 * A driver should report the same value in power_stage_info.current_lsb_ua,
 * best by using this macro, or check it with a BUILD_ASSERT.
 */
#define PMSM_PS_CURRENT_LSB_UA(node)                                                               \
	COND_CODE_1(DT_NODE_HAS_PROP(node, current_lsb_microamps),                                 \
		    (DT_PROP(node, current_lsb_microamps)),                                        \
		    (COND_CODE_1(Z_PMSM_PS_HAS_SHUNT_I(node), (Z_PMSM_PS_SHUNT_I_LSB_UA(node)),    \
				 (Z_PMSM_PS_NO_SCALE(node)))))

/**
 * \brief Bus voltage per count of power-stage node \p node, uV
 *        (power_stage_info.vbus_lsb_uv).
 *
 * As #PMSM_PS_CURRENT_LSB_UA: `vbus-lsb-microvolts`, else
 * `adc-vref-millivolts` and `vbus-gain-permille` (12-bit ADC behind a
 * divider, #PMSM_ADC12_VBUS_LSB_UV), else the build fails.
 */
#define PMSM_PS_VBUS_LSB_UV(node)                                                                  \
	COND_CODE_1(DT_NODE_HAS_PROP(node, vbus_lsb_microvolts),                                   \
		    (DT_PROP(node, vbus_lsb_microvolts)),                                          \
		    (COND_CODE_1(Z_PMSM_PS_HAS_SHUNT_VBUS(node),                                   \
				 (Z_PMSM_PS_SHUNT_VBUS_LSB_UV(node)), (Z_PMSM_PS_NO_SCALE(node)))))

/** \} */

#ifdef __cplusplus
}
#endif

#endif /* PMSM_POWER_STAGE_SCALE_H_ */
