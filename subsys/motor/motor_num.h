/*
 * SPDX-License-Identifier: MIT
 *
 * Internal interface between the motor device's kernel glue (motor.c) and
 * its numeric part, one per FOC core: motor_float.c (float SI, foc.h) or
 * motor_fixed.c (fixed point, foc_fixed.h). Only one is linked.
 *
 * motor.c owns the device, the motor thread and its timer, the lock, the
 * cmd/status double buffers, the excitation on/off switching and the trace
 * buffer. It never computes with a number type: it copies foc_cmd and
 * foc_status and checks states and fault bits.
 *
 * The numeric part owns everything with numbers: the devicetree values and
 * gains, the controller (foc_cycle, foc_seq), the per-cycle sample
 * conversion and step, the excitation current loop, the rotor-still check,
 * and the motor.h functions that take or return numbers.
 */

#ifndef PMSM_MOTOR_NUM_H_
#define PMSM_MOTOR_NUM_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <pmsm/motor.h>
#include <pmsm/power_stage.h>
#if defined(CONFIG_PMSM_FOC_FIXED)
#include <pmsm/foc_fixed.h>
#else
#include <pmsm/foc.h>
#endif

/* The per-PWM-cycle functions run from SRAM with CONFIG_PMSM_RAM_TEXT. */
#if defined(CONFIG_PMSM_RAM_TEXT)
#define MOTOR_HOT __ramfunc
#else
#define MOTOR_HOT
#endif

/** \brief 1 with the split cycle built (CONFIG_PMSM_FOC_SPLIT). */
#define MOTOR_SPLIT IS_ENABLED(CONFIG_PMSM_FOC_SPLIT)

/*
 * PWM periods per excitation step for control divider \p div: the split
 * cycle's window callback runs it once per window, the per-cycle and the
 * deferred schemes every period.
 */
#define MOTOR_EX_DIV(div)                                                                          \
	((MOTOR_SPLIT && !IS_ENABLED(CONFIG_PMSM_MOTOR_SPLIT_DEFERRED)) ? (unsigned int)(div) : 1U)

/** \brief Per-device numeric state and devicetree values; defined by the numeric part. */
struct motor_num;
struct motor_num_cfg;

/**
 * \brief Names of the numeric state and of the devicetree values of
 *        instance \p n: the numeric part defines both for every pmsm,motor
 *        instance, motor.c links to them.
 */
#define MOTOR_NUM_INST(n) z_motor_num_##n
#define MOTOR_NUM_CFG(n)  z_motor_num_cfg_##n

/** \brief Duties for power_stage_set_duty(), Q16. */
struct motor_duty {
	uint16_t a, b, c;
};

/** \brief True in the states with the outputs on. */
static inline bool motor_state_on(enum foc_state s)
{
	return s == FOC_STATE_ALIGN || s == FOC_STATE_IF || s == FOC_STATE_RUN ||
	       s == FOC_STATE_HF_LOCK || s == FOC_STATE_POLARITY;
}

/*
 * Glue services (motor.c), for the numeric part.
 */

/** \brief Numeric state of motor \p dev. */
struct motor_num *motor_num_of(const struct device *dev);

/** \brief Devicetree values of motor \p dev. */
const struct motor_num_cfg *motor_num_cfg_of(const struct device *dev);

/** \brief Power stage of motor \p dev. */
const struct device *motor_ps(const struct device *dev);

/** \brief Take and release the device lock (API callers and the motor thread). */
void motor_lock(const struct device *dev);
void motor_unlock(const struct device *dev);

/**
 * \brief Status as the motor thread read it at its last step.
 * \pre The lock is held.
 */
const struct foc_status *motor_status_latest(const struct device *dev);

/** \brief Newest status the interrupt wrote. */
void motor_status_now(const struct device *dev, struct foc_status *st);

/** \brief Motor thread periods missed so far. */
uint32_t motor_late(const struct device *dev);

/** \brief An excitation is running. */
bool motor_excite_on(const struct device *dev);

/** \brief Fault bits that ended the last excitation (0: none). */
unsigned int motor_excite_faults(const struct device *dev);

/**
 * \brief Start the excitation: the interrupt calls motor_num_excite() from
 *        the next cycle on.
 * \pre The lock is held, the numeric excitation state is set.
 */
void motor_excite_arm(const struct device *dev);

/*
 * Numeric part (motor_float.c / motor_fixed.c).
 */

/**
 * \brief Set up the controller of \p dev from its devicetree values and the
 *        power stage.
 *
 * \param cmd0 Set to the sequencer's first command.
 */
void motor_num_init(const struct device *dev, struct foc_cmd *cmd0);

/**
 * \brief Per PWM cycle, in interrupt context: sample conversion, break and
 *        controller step.
 *
 * \param st Written with this cycle's status.
 * \param duty Set to the next duties when the result is true.
 * \return True if the outputs are to be on.
 */
bool motor_num_cycle(struct motor_num *num, const struct power_stage_sample *s,
		     const struct foc_cmd *cmd, struct foc_status *st, struct motor_duty *duty);

/**
 * \brief Split cycle (power_stage_info.control_div > 1), per PWM cycle in
 *        the per-cycle callback: sample conversion, break, foc_cycle_fast().
 *        Only with CONFIG_PMSM_MOTOR_SPLIT_DEFERRED.
 *
 * \param p The newest pair the slow path published.
 * \return The output; done set at a window's end, then
 *         motor_num_window() holds the window for the slow path.
 */
struct foc_fast_out motor_num_fast(struct motor_num *num, const struct power_stage_sample *s,
				   const struct foc_pair *p);

/**
 * \brief Window callback: one controller step on the window's \p n samples
 *        (foc_cycle_win()); a break flag in any of them trips.
 *
 * \param st Written with this step's status.
 * \param p Written with the pair for the driver.
 */
void motor_num_win(struct motor_num *num, const struct foc_cmd *cmd,
		   const struct power_stage_sample *s, unsigned int n, struct foc_status *st,
		   struct foc_pair *p);

/**
 * \brief The window of the fast path (valid at its end, until the next sample).
 *        Only with CONFIG_PMSM_MOTOR_SPLIT_DEFERRED.
 */
const struct foc_win *motor_num_window(const struct motor_num *num);

/**
 * \brief Split cycle, in the deferred callback: foc_cycle_slow(). Only with
 *        CONFIG_PMSM_MOTOR_SPLIT_DEFERRED.
 *
 * \param st Written with this step's status.
 * \param p Written with the next pair.
 */
void motor_num_slow(struct motor_num *num, const struct foc_cmd *cmd, const struct foc_win *w,
		    struct foc_status *st, struct foc_pair *p);

/** \brief The outputs could not be switched on: fault the controller (interrupt). */
void motor_num_trip(struct motor_num *num);

/** \brief Trace sample of \p st (interrupt). */
void motor_num_trace(const struct foc_status *st, struct motor_trace_sample *t);

/**
 * \brief Per PWM cycle while an excitation runs: its current loop (interrupt).
 *
 * \param duty Set to the next duties when the result is 0.
 * \return Fault bits (FOC_FAULT_*) that end the excitation, 0 to go on.
 */
unsigned int motor_num_excite(struct motor_num *num, const struct power_stage_sample *s,
			      struct motor_duty *duty);

/**
 * \brief The motor thread's step: \p n sequencer steps (n > 1 when periods
 *        were missed), rotor-still tracking.
 * \pre The lock is held.
 *
 * \param st Status of the interrupt, read now.
 * \param faults Set to the fault bits of a fault entered in this step, else 0.
 * \return The command for the interrupt.
 */
const struct foc_cmd *motor_num_step(struct motor_num *num, const struct foc_status *st, uint32_t n,
				     unsigned int *faults);

/**
 * \brief Stop (coast) and clear a fault.
 * \pre The lock is held.
 */
void motor_num_stop(struct motor_num *num);

#endif /* PMSM_MOTOR_NUM_H_ */
