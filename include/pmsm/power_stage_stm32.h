/*
 * SPDX-License-Identifier: MIT
 *
 * Extras of the STM32 power stage (compatible "pmsm,stm32-power-stage"):
 * interrupt timing, with CONFIG_PMSM_POWER_STAGE_STM32_TIMING, the
 * auxiliary ADC inputs (aux-adc-channels), and masking the callback.
 */

#ifndef PMSM_POWER_STAGE_STM32_H_
#define PMSM_POWER_STAGE_STM32_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief Timing of the per-period ADC interrupt, which runs the callback.
 *
 * Times are in seconds. "After the peak" is measured from the timer
 * counter peak, where the low-side window is centred and the update event
 * latches the next duty.
 */
struct power_stage_stm32_timing {
	uint32_t n;      /**< Interrupts measured. */
	float entry_min; /**< Earliest interrupt entry after the peak. */
	float entry_max; /**< Latest interrupt entry after the peak. */
	float run_mean;  /**< Mean run time, entry to exit (callback included). */
	float run_max;   /**< Longest run time. */
	float end_max;   /**< Latest exit after the peak. */
	/**
	 * Interrupts that ended after the next peak: the duty they wrote was
	 * latched one period late. Must stay 0.
	 */
	uint32_t late;
};

/**
 * \brief Read the interrupt timing since the previous reset.
 *
 * \param reset Start a new measurement afterwards.
 *
 * \retval 0 \p t is filled in.
 * \retval -ENOTSUP Built without CONFIG_PMSM_POWER_STAGE_STM32_TIMING.
 * \retval -ENODATA No interrupt measured yet.
 */
int power_stage_stm32_timing(const struct device *dev, struct power_stage_stm32_timing *t,
			     bool reset);

/**
 * \brief Convert auxiliary ADC input \p idx (index into aux-adc-channels).
 *
 * Thread context; blocks for a few microseconds. The injected current
 * sampling has priority and keeps its timing.
 *
 * \param ratio Set to the reading as a fraction of the ADC reference, 0..1.
 *
 * \retval 0 \p ratio is set.
 * \retval -EINVAL No such input.
 * \retval -EIO The conversion did not finish.
 */
int power_stage_stm32_read_aux(const struct device *dev, unsigned int idx, float *ratio);

/**
 * \brief Keep the callback from running: masks the ADC interrupt.
 *
 * With CONFIG_PMSM_POWER_STAGE_STM32_ZLI the interrupt is zero-latency and
 * irq_lock() does not hold it off; use this around data shared with the
 * callback. A conversion that ends meanwhile runs the callback at
 * power_stage_stm32_cb_unmask(). Keep the section short (well below one PWM
 * period). Callable from any context, also from the callback.
 *
 * \return Whether the interrupt was unmasked; pass it to
 *         power_stage_stm32_cb_unmask().
 */
bool power_stage_stm32_cb_mask(const struct device *dev);

/**
 * \brief End a power_stage_stm32_cb_mask() section.
 *
 * \param was The value power_stage_stm32_cb_mask() returned.
 */
void power_stage_stm32_cb_unmask(const struct device *dev, bool was);

#ifdef __cplusplus
}
#endif

#endif /* PMSM_POWER_STAGE_STM32_H_ */
