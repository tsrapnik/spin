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
 * Times are in ns. "After the peak" is measured from the timer
 * counter peak, where the low-side window is centred and the update event
 * latches the next duty.
 */
struct power_stage_stm32_timing {
	uint32_t n;            /**< Interrupts measured. */
	uint32_t entry_min_ns; /**< Earliest interrupt entry after the peak. */
	uint32_t entry_max_ns; /**< Latest interrupt entry after the peak. */
	uint32_t run_mean_ns;  /**< Mean run time, entry to exit (callback included). */
	uint32_t run_max_ns;   /**< Longest run time. */
	uint32_t end_max_ns;   /**< Latest exit after the peak. */
	/**
	 * Interrupts that ended after the next peak: the duty they wrote was
	 * latched one period late. Must stay 0 unsplit; with the inline split
	 * cycle (control-divider > 1) the controller step may do so once per
	 * window, see \p late2.
	 */
	uint32_t late;
	/**
	 * Interrupts that ended after the next peak right after one that did:
	 * with the split cycle the one after the controller step missed its
	 * peak. Must stay 0.
	 */
	uint32_t late2;
	/** Interrupts that ended after the second peak: samples lost. Must stay 0. */
	uint32_t lost;
	uint32_t def_n;       /**< Deferred callbacks measured (split cycle). */
	uint32_t def_mean_ns; /**< Mean deferred run time, preemptions included. */
	uint32_t def_max_ns;  /**< Longest deferred run time, likewise. */
	/** Latest deferred exit after its pend (latency and run). */
	uint32_t def_end_max_ns;
	/**
	 * Pends while the deferred callback was still pending or running: the
	 * slow path did not finish within its control-divider periods.
	 */
	uint32_t def_over;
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
 * \param raw Set to the reading in 12-bit ADC counts, 0..4095 (fraction
 *            of the ADC reference times 4096).
 *
 * \retval 0 \p raw is set.
 * \retval -EINVAL No such input.
 * \retval -EIO The conversion did not finish.
 */
int power_stage_stm32_read_aux(const struct device *dev, unsigned int idx, uint16_t *raw);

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
