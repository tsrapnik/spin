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
#define Z_PMSM_PS_STM32_I_LSB_UA(node)                                                             \
	PMSM_ADC12_CURRENT_LSB_UA(DT_PROP(node, adc_vref_millivolts),                              \
				  DT_PROP(node, current_amp_gain_permille),                        \
				  DT_PROP(node, current_sense_micro_ohms))
#define Z_PMSM_PS_STM32_VBUS_LSB_UV(node)                                                          \
	PMSM_ADC12_VBUS_LSB_UV(DT_PROP(node, adc_vref_millivolts),                                 \
			       DT_PROP(node, vbus_gain_permille))
/** \endcond */

/**
 * \brief Current per count of power-stage node \p node, uA
 *        (power_stage_info.current_lsb_ua).
 */
#define PMSM_PS_CURRENT_LSB_UA(node)                                                               \
	COND_CODE_1(DT_NODE_HAS_COMPAT(node, pmsm_sim_power_stage),                                \
		    (DT_PROP(node, current_lsb_microamps)), (Z_PMSM_PS_STM32_I_LSB_UA(node)))

/**
 * \brief Bus voltage per count of power-stage node \p node, uV
 *        (power_stage_info.vbus_lsb_uv).
 */
#define PMSM_PS_VBUS_LSB_UV(node)                                                                  \
	COND_CODE_1(DT_NODE_HAS_COMPAT(node, pmsm_sim_power_stage),                                \
		    (DT_PROP(node, vbus_lsb_microvolts)), (Z_PMSM_PS_STM32_VBUS_LSB_UV(node)))

/** \} */

#ifdef __cplusplus
}
#endif

#endif /* PMSM_POWER_STAGE_SCALE_H_ */
