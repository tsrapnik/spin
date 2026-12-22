/*
 * SPDX-License-Identifier: MIT
 *
 * Power-stage driver class: a three-phase bridge with synchronised PWM and
 * current/bus-voltage sampling. This is the only per-MCU part of the motor
 * stack (see docs/DESIGN.md, "Abstraction boundary").
 *
 * Timing contract, per PWM period k:
 *
 *   1. The driver samples the phase currents and the bus voltage at a fixed
 *      point of the period (centre of the low-side on-time for low-side
 *      shunts) and calls the registered callback with them, in interrupt
 *      context.
 *   2. The callback computes the next duties and calls
 *      power_stage_set_duty(). The duties are latched at the next update
 *      event, so a duty written in cycle k is applied
 *      power_stage_info.duty_delay periods later (1 on hardware that
 *      latches at every update). The callback must return well before the
 *      update event.
 *
 * Split cycle (power_stage_info.control_div = N > 1): the per-cycle
 * callback does the little that must happen every period (sample, fault
 * checks, the next duty of a prepared set) and, every N periods, pends the
 * deferred callback with power_stage_pend_deferred(). The deferred callback
 * runs in interrupt context at one priority below the per-cycle one, as
 * soon as that returns, and may take up to N periods: the per-cycle
 * callback preempts it. The driver owns the interrupt vector and its
 * priority.
 *
 * The callback runs every PWM period whether the outputs are on or off,
 * so the controller sees every sample and can react to state changes.
 * power_stage_enable() and power_stage_disable() switch the bridge outputs
 * only.
 *
 * Fault path: a hardware break (over-current comparator) switches the
 * outputs off without software. The driver reports it with
 * #POWER_STAGE_FLAG_BREAK in the next sample; the outputs stay off until
 * power_stage_enable().
 *
 * Units are the hardware's, so drivers need no floating point: duties are
 * Q16 per phase (duty = value / 65536, 32768 = zero phase voltage), samples
 * are ADC counts. Currents are positive into the motor, with the offsets
 * removed; power_stage_info gives the value of one count. The controller
 * converts (one multiply per value).
 */

#ifndef PMSM_POWER_STAGE_H_
#define PMSM_POWER_STAGE_H_

#include <errno.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief Power-stage driver class
 * \defgroup pmsm_power_stage Power stage
 * \{
 */

/** \brief The hardware break fired since the previous sample; the outputs are off. */
#define POWER_STAGE_FLAG_BREAK BIT(0)

/** \brief Q16 duty of zero phase voltage (0.5). */
#define POWER_STAGE_DUTY_HALF 32768U

/** \brief A duty in per mille (500..1000) as Q16, rounded, at most 65535; for drivers. */
#define POWER_STAGE_Q16_PERMILLE(pm) MIN(((pm) * 65536U + 500U) / 1000U, 65535U)

/** \brief One sample, delivered once per PWM period. */
struct power_stage_sample {
	/**
	 * Phase currents in counts of power_stage_info.current_lsb_ua,
	 * positive into the motor, offsets removed.
	 */
	int16_t ia, ib, ic;
	uint16_t vbus;  /**< Bus voltage in counts of power_stage_info.vbus_lsb_uv. */
	uint32_t flags; /**< POWER_STAGE_FLAG_* bits. */
};

/** \brief Fixed properties of a power stage. */
struct power_stage_info {
	uint32_t ts_ns;          /**< PWM period, ns (rounded). */
	uint32_t dead_time_ns;   /**< Dead time per switching edge, ns. */
	uint32_t current_lsb_ua; /**< Value of one current count, uA. */
	uint32_t vbus_lsb_uv;    /**< Value of one bus-voltage count, uV. */
	/**
	 * Highest duty the driver applies, Q16; the lowest is 65536 - max_duty.
	 * Leaves room for the current sampling window.
	 */
	uint16_t max_duty;
	uint8_t duty_delay; /**< PWM periods from set_duty() to the applied duty. */
	/**
	 * PWM periods per controller step (devicetree control-divider,
	 * 1..#POWER_STAGE_CONTROL_DIV_MAX). 1: the controller runs in the
	 * per-cycle callback; above: split cycle, see the file comment.
	 */
	uint8_t control_div;
};

/** \brief Largest power_stage_info.control_div. */
#define POWER_STAGE_CONTROL_DIV_MAX 8U

/**
 * \brief Per-cycle callback, called in interrupt context.
 *
 * \param dev The power stage.
 * \param s The sample of this period; valid during the call only.
 * \param user As passed to power_stage_register_cb().
 */
typedef void (*power_stage_cb_t)(const struct device *dev, const struct power_stage_sample *s,
				 void *user);

/**
 * \brief Deferred callback, called in interrupt context one priority below
 *        the per-cycle callback, after power_stage_pend_deferred().
 *
 * \param dev The power stage.
 * \param user As passed to power_stage_register_deferred().
 */
typedef void (*power_stage_deferred_cb_t)(const struct device *dev, void *user);

/** \cond INTERNAL_HIDDEN */
__subsystem struct power_stage_driver_api {
	int (*calibrate_offsets)(const struct device *dev);
	int (*enable)(const struct device *dev);
	void (*disable)(const struct device *dev);
	void (*set_duty)(const struct device *dev, uint16_t da, uint16_t db, uint16_t dc);
	int (*register_cb)(const struct device *dev, power_stage_cb_t cb, void *user);
	const struct power_stage_info *(*get_info)(const struct device *dev);
	int (*register_deferred)(const struct device *dev, power_stage_deferred_cb_t cb,
				 void *user);
	void (*pend_deferred)(const struct device *dev);
};
/** \endcond */

/**
 * \brief Measure the current-sense offsets and remove them from later samples.
 *
 * Blocks until done (a few ms on hardware). Call from a thread with the
 * outputs off and the phase currents decayed to zero.
 *
 * \retval 0 Done.
 * \retval -EBUSY The outputs are on.
 * \retval -ERANGE An offset is beyond what the current sensing can have.
 */
static inline int power_stage_calibrate_offsets(const struct device *dev)
{
	return DEVICE_API_GET(power_stage, dev)->calibrate_offsets(dev);
}

/**
 * \brief Switch the bridge outputs on, at the duty last set.
 *
 * Also re-arms the hardware break. ISR-safe.
 *
 * \retval 0 The outputs are on.
 * \retval -EIO The break input is still active; the outputs stay off.
 */
static inline int power_stage_enable(const struct device *dev)
{
	return DEVICE_API_GET(power_stage, dev)->enable(dev);
}

/**
 * \brief Switch the bridge outputs off (all switches open) at once.
 *
 * The duty is reset to #POWER_STAGE_DUTY_HALF on all phases. ISR-safe.
 */
static inline void power_stage_disable(const struct device *dev)
{
	DEVICE_API_GET(power_stage, dev)->disable(dev);
}

/**
 * \brief Set the duties for the next period.
 *
 * Duties are Q16 (value / 65536). Drivers clamp each to
 * [65536 - max_duty, max_duty]. Called from the per-cycle callback.
 */
static inline void power_stage_set_duty(const struct device *dev, uint16_t da, uint16_t db,
					uint16_t dc)
{
	DEVICE_API_GET(power_stage, dev)->set_duty(dev, da, db, dc);
}

/**
 * \brief Register the per-cycle callback, replacing any previous one.
 *
 * Call with the outputs off. NULL unregisters.
 *
 * \retval 0 Done.
 * \retval -EBUSY The outputs are on.
 */
static inline int power_stage_register_cb(const struct device *dev, power_stage_cb_t cb, void *user)
{
	return DEVICE_API_GET(power_stage, dev)->register_cb(dev, cb, user);
}

/**
 * \brief Register the deferred callback, replacing any previous one.
 *
 * Call with the outputs off. NULL unregisters.
 *
 * \retval 0 Done.
 * \retval -EBUSY The outputs are on.
 * \retval -ENOTSUP The driver has no deferred interrupt (no vector in the
 *         devicetree, or none at all).
 */
static inline int power_stage_register_deferred(const struct device *dev,
						power_stage_deferred_cb_t cb, void *user)
{
	const struct power_stage_driver_api *api = DEVICE_API_GET(power_stage, dev);

	if (api->register_deferred == NULL) {
		return -ENOTSUP;
	}
	return api->register_deferred(dev, cb, user);
}

/**
 * \brief Run the deferred callback once the per-cycle callback has returned.
 *
 * Called from the per-cycle callback. A request while the previous one has
 * not started yet is merged with it. Does nothing without a registered
 * deferred callback.
 */
static inline void power_stage_pend_deferred(const struct device *dev)
{
	DEVICE_API_GET(power_stage, dev)->pend_deferred(dev);
}

/** \brief Fixed properties of \p dev; valid for the device's lifetime. */
static inline const struct power_stage_info *power_stage_get_info(const struct device *dev)
{
	return DEVICE_API_GET(power_stage, dev)->get_info(dev);
}

/**
 * \brief Clamp a duty as power_stage_set_duty() promises, for drivers.
 *
 * \param x Q16 duty.
 * \param max_duty power_stage_info.max_duty, in 32768..65535.
 * \return \p x limited to [65536 - \p max_duty, \p max_duty].
 */
static inline uint16_t power_stage_clamp_duty(uint16_t x, uint16_t max_duty)
{
	uint16_t lo = (uint16_t)(65536U - max_duty);

	if (x < lo) {
		return lo;
	}
	return (x <= max_duty) ? x : max_duty;
}

/** \} */

#ifdef __cplusplus
}
#endif

#endif /* PMSM_POWER_STAGE_H_ */
