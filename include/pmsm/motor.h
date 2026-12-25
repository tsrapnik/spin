/*
 * SPDX-License-Identifier: MIT
 *
 * Motor device (compatible "pmsm,motor"): sensorless FOC of one PMSM on a
 * power stage (pmsm/power_stage.h).
 *
 * Runtime structure:
 * - Per PWM cycle, in the power stage's interrupt: foc_cycle_step() (fault
 *   checks, observer + PLL, current loop) and the bridge on/off switching.
 *   No kernel calls.
 * - Every CONFIG_PMSM_MOTOR_PERIOD_US, in the motor thread:
 *   foc_seq_step() (startup, speed and position loops, profile,
 *   feedforwards) and fault reporting.
 * - The two exchange struct foc_cmd and struct foc_status, each with a
 *   single writer, through double buffers switched by an atomic counter
 *   (no locks in the interrupt).
 *
 * The functions here are called from threads (not from interrupts) and
 * take the device's mutex. Speeds are mechanical rad/s, the sign is the
 * direction.
 *
 * Number type: every quantity is a motor_value. The float build
 * (CONFIG_PMSM_FOC_FLOAT) uses float in the SI units written in this
 * header. The fixed-point build (CONFIG_PMSM_FOC_FIXED, no FPU needed)
 * uses int32_t in milli-SI units: the same quantity times 1000, so rad/s
 * becomes mrad/s, rad mrad, A mA, V mV, Hz mHz and a ratio 0..1 per mille
 * (0..1000). Two exceptions where a milli unit is too coarse: torque in
 * uNm (micro-Nm), and motor_cycle_period() in ns. Positions span
 * +-2.1e6 rad (mrad in int32_t). Where the float build rejects a NaN or
 * Inf, the fixed build has no such value: out-of-range numbers saturate.
 * Functions, states, commands and return codes are the same in both.
 */

#ifndef PMSM_MOTOR_H_
#define PMSM_MOTOR_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#if defined(CONFIG_PMSM_FOC_FIXED)
#include <pmsm/foc_fixed.h>
#else
#include <pmsm/foc.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief Motor device
 * \defgroup pmsm_motor Motor
 * \{
 */

#if defined(CONFIG_PMSM_FOC_FIXED)
/** \brief A quantity in milli-SI units (see the top of this header). */
typedef int32_t motor_value;
#else
/** \brief A quantity in SI units (see the top of this header). */
typedef float motor_value;
#endif

/** \brief A vector in the control frame (d at the rotor flux, q leading by 90 degrees). */
struct motor_dq {
	motor_value d;
	motor_value q;
};

/** \brief Snapshot of a motor, see motor_get_status(). */
struct motor_status {
	/**
	 * Drive state. FAULT latches until motor_stop(); the outputs are off
	 * in STOP and FAULT.
	 */
	enum foc_state state;
	unsigned int faults; /**< FOC_FAULT_* bits that caused FAULT, else 0. */
	/** Estimated speed (PLL averaged over speed-average-degrees), rad/s; 0 when off. */
	motor_value speed;
	/** Unfiltered PLL speed at the last motor-thread step, rad/s (diagnostics). */
	motor_value speed_pll;
	motor_value speed_ref;    /**< Ramped speed reference (RUN), rad/s. */
	motor_value speed_target; /**< Target after clamping, rad/s. */
	struct motor_dq i;        /**< Measured current in the control frame, A. */
	struct motor_dq v;        /**< Voltage command in the control frame, V. */
	motor_value vbus;         /**< Measured bus voltage, V. */
	motor_value emf;          /**< Back-EMF estimate magnitude, V. */
	/** Motor-thread periods missed since init (the thread ran late). */
	uint32_t late;
	/** zero-speed = "hfi": the fields below are valid. */
	bool hfi;
	/** Injection level 0..1 (amplitude = level * hfi-voltage). */
	motor_value hfi_level;
	/** Weight of the HF angle in the PLL, 0..1 (1 - observer weight). */
	motor_value hfi_weight;
	/**
	 * Last polarity test: HF response with the bias / without; > 1 kept,
	 * < 1 flipped; 0 before the first test.
	 */
	motor_value pol_ratio;
	bool pol_flipped; /**< The last polarity test turned the angle by pi. */
	/**
	 * The position loop runs (zero-speed = "hfi"): the fields below are
	 * valid. Positions are mechanical rad, 0 where the closed loop began
	 * after the start; the sign is the direction of positive speed.
	 */
	bool position_loop;
	bool position_mode;          /**< Following motor_set_position(). */
	bool torque_mode;            /**< Following motor_set_torque(). Neither: a speed. */
	motor_value position;        /**< Estimated rotor position, rad. */
	motor_value position_ref;    /**< Position reference (profile), rad. */
	motor_value position_target; /**< Target of the last motor_set_position(), rad. */
	/**
	 * Speed of the position feedback: the angle difference over the last
	 * motor-thread step, rad/s. Not averaged (noisy at standstill), but
	 * without the lag of \p speed: for fast outer loops such as haptics.
	 */
	motor_value position_speed;
	/**
	 * Speed from the observer (speed-observer-hz), rad/s: the rotor model
	 * driven by the current it is given, corrected by the angle. Low noise
	 * and no lag for what the drive does itself; position_speed low-passed
	 * by position-speed-filter-hz when the observer is off.
	 */
	motor_value observer_speed;
	/** An excitation runs (motor_excite_start()). */
	bool excite;
	/**
	 * FOC_FAULT_* bits that ended the last excitation (OC, OV, UV, EXT),
	 * else 0; cleared by motor_excite_start().
	 */
	unsigned int excite_faults;
	/**
	 * Electrical angle of the excitation axis, rad: the estimated d axis plus
	 * the offset (see motor_excite_start_at()).
	 */
	motor_value excite_axis;
	/**
	 * Winding resistance and temperature are estimated
	 * (CONFIG_PMSM_MOTOR_TEMP): the fields below are valid.
	 */
	bool temp;
	/** Winding resistance estimate (without the bridge), ohm. */
	motor_value winding_resistance;
	/** Winding temperature estimate (thermal model with the resistance updates), deg C. */
	motor_value winding_temp;
	/** Standard deviation of winding_temp, K. */
	motor_value winding_temp_sigma;
	/** Ambient temperature estimate, deg C. */
	motor_value ambient_temp;
	/** Estimated flux linkage over flux-linkage-micro-webers (magnet temperature). */
	motor_value flux_ratio;
	/** Current-limit factor of the over-temperature derating, 0..1 (1: none). */
	motor_value derate;
	/** Estimator blocks taken since the start (each corrects the temperature). */
	uint32_t temp_updates;
};

/**
 * \brief Start towards \p speed (rad/s, sign = direction).
 *
 * Calibrates the current-sense offsets first (the outputs are off in
 * STOP), then starts as set by the zero-speed property:
 *
 * - "align-if": align -> I/f -> closed loop. The target is clamped to
 *   between handover-speed-rpm and max-speed-rpm in the start direction.
 * - "hfi": HF lock -> polarity test (states HF_LOCK, POLARITY; no motion)
 *   -> closed loop from 0. The target is clamped to +-max-speed-rpm; 0 is
 *   valid (hold).
 *
 * \retval 0 Started.
 * \retval -EINVAL \p speed is not finite.
 * \retval -EALREADY Already running.
 * \retval -EIO In FAULT; call motor_stop() first.
 * \retval -EBUSY A stop is still in progress (within one thread period).
 * \retval -ERANGE The offset calibration failed (sensing fault).
 */
int motor_start(const struct device *dev, motor_value speed);

/**
 * \brief Stop: the outputs go off and the motor coasts. Also clears FAULT.
 *
 * Takes effect at the next motor-thread period.
 *
 * \retval 0 Always.
 */
int motor_stop(const struct device *dev);

/**
 * \brief Change the target speed while running (rad/s).
 *
 * Clamped as in motor_start(). With "align-if" the direction cannot
 * change (stop, then start); with "hfi" the target may cross zero, and
 * this also leaves position mode (see motor_set_position()). With "hfi"
 * the speed runs as a position ramp: a target of 0 holds position.
 * motor_start() sets the target anew.
 *
 * \retval 0 Done.
 * \retval -EINVAL \p speed is not finite.
 */
int motor_set_speed(const struct device *dev, motor_value speed);

/**
 * \brief Move to \p position (mechanical rad) at up to \p speed (rad/s).
 *
 * zero-speed = "hfi" only. The position is relative to where the closed
 * loop began after motor_start() (sensorless: no absolute position across
 * starts). The move follows a trapezoid limited by \p speed (<= 0 or +Inf:
 * max-speed-rpm) and acceleration-rpm-per-s, starting from the present
 * reference position and speed. The position then holds; a rotor pushed
 * away, by any distance, returns at up to \p speed. motor_set_speed()
 * switches back to speed mode.
 *
 * \retval 0 Accepted (before the closed loop began: applies from then on).
 * \retval -EINVAL \p position is not finite or \p speed is NaN.
 * \retval -ENOTSUP No position loop (zero-speed = "align-if").
 * \retval -EAGAIN Not started, or in FAULT.
 */
int motor_set_position(const struct device *dev, motor_value position, motor_value speed);

/**
 * \brief Torque mode: a fixed torque \p torque (Nm, sign = direction of
 *        positive speed), no speed or position loop.
 *
 * zero-speed = "hfi" only. The torque becomes i_q = torque / K_t, clamped
 * to +-max-current-milliamps; the rotor turns freely under it (and under
 * any load), e.g. for haptics or friction compensation computed by the
 * caller. Above max-speed-rpm a torque in the direction of motion is cut
 * to 0. Position and speed estimates keep running. motor_set_speed() or
 * motor_set_position() switch back without a jump: they continue from the
 * present position, speed and current.
 *
 * \retval 0 Accepted.
 * \retval -EINVAL \p torque is not finite.
 * \retval -ENOTSUP No position loop (zero-speed = "align-if").
 * \retval -EAGAIN Not started, or in FAULT.
 */
int motor_set_torque(const struct device *dev, motor_value torque);

/**
 * \brief Change the loop bandwidths at any time, for tuning (as
 *        speed-bandwidth-hz and position-bandwidth-hz; the gains follow
 *        from the configured inertia). The speed loop's integrator is kept.
 *
 * \param speed_hz Speed-loop bandwidth, 0 < speed_hz <= 1000.
 * \param position_hz Position-loop bandwidth, at most \p speed_hz; 0: 0.8 *
 *        \p speed_hz. Ignored without the position loop.
 *
 * \retval 0 Accepted; kept until the next call or reset.
 * \retval -EINVAL Out of range or not finite.
 */
int motor_set_gains(const struct device *dev, motor_value speed_hz, motor_value position_hz);

/**
 * \brief Place the per-turn detent feedforward (detent-feedforward-mech)
 *        in this power-up's frame.
 *
 * The per-turn terms are tied to the electrical angle, so after power-up
 * they are off by a whole number of electrical periods and stay off until
 * placed (foc_seq_mech_align_start()). This turns the rotor \p sweep
 * forward and back at \p speed, correlates what it needs with the terms
 * at each candidate and switches them on at the best one; then it moves
 * back to the start and holds there (position mode). Kept across stops
 * and starts. Blocks for about 2 \p sweep / \p speed + 1 s. FIT1036:
 * 90 deg at 3 rpm (LOG.md P4.4).
 *
 * \param sweep Each way, mechanical rad (0, 2 pi].
 * \param speed Mechanical rad/s, (0, 3.2] (30 rpm): slow, below the fade
 *        of the terms.
 * \param corr NULL or the normalised correlation of the pick (1: all of
 *        the residual is the terms).
 * \retval >=0 The k picked (electrical periods).
 * \retval -EINVAL Bad \p sweep or \p speed.
 * \retval -ENOTSUP No position loop (zero-speed = "align-if").
 * \retval -ENODATA No detent-feedforward-mech.
 * \retval -EAGAIN Not running, or in FAULT.
 * \retval -EIO No samples (the loop did not run in position or speed mode).
 */
int motor_align_detent(const struct device *dev, motor_value sweep, motor_value speed,
		       motor_value *corr);

/**
 * \brief Change the low-pass on the position loop's speed feedback
 *        (position-speed-filter-hz) at any time, for tuning.
 *
 * \param hz Corner frequency in Hz; 0 turns the filter off.
 *
 * \retval 0 Accepted; kept until the next call or reset.
 * \retval -EINVAL \p hz is negative or not finite.
 * \retval -ENOTSUP No position loop (zero-speed = "align-if").
 */
int motor_set_speed_filter(const struct device *dev, motor_value hz);

/**
 * \brief Change the speed observer (speed-observer-hz) at any time, for
 *        tuning; its state is kept.
 *
 * \param hz Pole frequency in Hz (all three); 0 turns it off. Above a fifth
 *        of the motor-thread rate it is off too.
 *
 * \retval 0 Accepted; kept until the next call or reset.
 * \retval -EINVAL \p hz is negative or not finite.
 * \retval -ENOTSUP No position loop (zero-speed = "align-if").
 */
int motor_set_observer(const struct device *dev, motor_value hz);

/**
 * \brief Run the speed loop on the observer (speed-loop-observer-hz) or
 *        back on the angle difference, at any time, for tuning.
 *
 * \param hz The observer's poles while the speed loop runs on it, Hz; 0:
 *        off (as motor_set_observer()).
 *
 * \retval 0 Accepted; kept until the next call or reset.
 * \retval -EINVAL \p hz is negative or not finite.
 * \retval -ENOTSUP No position loop (zero-speed = "align-if").
 */
int motor_set_observer_loop(const struct device *dev, motor_value hz);

/**
 * \brief Read a consistent snapshot, at most one motor-thread period old.
 *
 * \retval 0 Done.
 */
int motor_get_status(const struct device *dev, struct motor_status *st);

/**
 * \brief Restart the temperature estimate soaked: winding and ambient at
 *        \p ambient (deg C), e.g. after a long rest at a known room
 *        temperature. The resistance estimate restarts at its prior for
 *        that temperature, the flux linkage at its nominal value
 *        (foc_temp_reset()).
 *
 * \retval 0 Done.
 * \retval -EINVAL \p ambient is not a temperature (-60 .. 250 deg C).
 * \retval -ENOTSUP Built without CONFIG_PMSM_MOTOR_TEMP.
 */
int motor_temp_reset(const struct device *dev, motor_value ambient);

/**
 * \brief Excitation source: the d-current reference for the next PWM cycle.
 *
 * Called once per PWM cycle in the power stage's interrupt while an
 * excitation runs: keep it short, no kernel calls. The result is clamped
 * to +-max-current; NaN counts as 0.
 *
 * \param user The pointer given to motor_excite_start().
 * \return d-current reference, A.
 */
typedef motor_value (*motor_excite_fn)(void *user);

/**
 * \brief Drive a current along a fixed axis with the motor stopped.
 *
 * For sound or vibration: an alternating d current makes the motor hum
 * without turning it. Runs only in STOP and with the rotor still; the
 * excitation has its own current loop (bandwidth excite-bandwidth-hz,
 * i_q = 0) on a fixed axis and leaves the startup, speed and position
 * control untouched.
 *
 * The axis is the rotor d axis last estimated when the motor ran (with
 * "hfi" stopped at a hold, the real d axis: no torque), else electrical
 * angle 0. Off that axis a current makes torque, so keep the reference
 * free of DC and ramp its amplitude up and down over a few periods: an
 * alternating current then only shakes the rotor (an abrupt start leaves
 * a frictionless rotor with a mean speed). The shaking itself gives a
 * small mean torque towards the axis, growing as i^2 / f^2; the detent
 * torque holds against it (FIT1036: 0.3 A at 1 kHz moves the rotor less
 * than 0.1 degree, 1.4 A at 400 Hz leans it by about 2 degrees).
 *
 * The rotor counts as still when its mean speed before the stop (PLL angle
 * change over the last 50..100 ms in the last controller state; a single
 * estimate is too noisy at standstill under HFI) was below
 * CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM, or
 * CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS have passed since the stop, or the
 * motor never ran.
 *
 * Over-current, bus voltage out of range and the break input end the
 * excitation (outputs off, see motor_status.excite_faults). motor_start()
 * returns -EBUSY while it runs; motor_stop() also ends it.
 *
 * \param fn Source, called in the interrupt from the next cycle on.
 * \param user Passed to \p fn; must stay valid until motor_excite_stop().
 *
 * \retval 0 Started.
 * \retval -EINVAL \p fn is NULL.
 * \retval -EALREADY An excitation runs already.
 * \retval -EBUSY Not in STOP (running, or a stop in progress).
 * \retval -EIO In FAULT; call motor_stop() first.
 * \retval -EAGAIN The rotor may still be coasting; try again later.
 * \retval -ERANGE The offset calibration failed (sensing fault).
 * \retval -ENOTSUP Built without CONFIG_PMSM_MOTOR_EXCITE.
 */
int motor_excite_start(const struct device *dev, motor_excite_fn fn, void *user);

/**
 * \brief motor_excite_start() on an axis turned by \p offset from the estimated d axis.
 *
 * \p offset is in electrical radians, positive in the direction of rotation
 * (q leads d by pi/2). At pi/2 the current is all torque: the rotor and
 * housing shake (loud); at 0 it only changes the radial pull (a quiet hum).
 * Everything else is as for motor_excite_start(), which is this with
 * \p offset 0.
 *
 * \retval -EINVAL \p fn is NULL or \p offset is not finite.
 * \return Otherwise as motor_excite_start().
 */
int motor_excite_start_at(const struct device *dev, motor_excite_fn fn, void *user,
			  motor_value offset);

/**
 * \brief End the excitation; returns once the outputs are off.
 *
 * Sleeps until the interrupt has switched the outputs off (the next PWM
 * cycle, at most 10 ms), so motor_start() may follow at once. \p fn is
 * not called after this returns.
 *
 * \retval 0 Done, or no excitation ran.
 * \retval -ENOTSUP Built without CONFIG_PMSM_MOTOR_EXCITE.
 */
int motor_excite_stop(const struct device *dev);

/**
 * \brief PWM period of the motor's power stage, s (fixed build: ns): the
 *        excitation's sample period.
 */
motor_value motor_cycle_period(const struct device *dev);

/** \brief One trace sample, taken in the motor interrupt (CONFIG_PMSM_MOTOR_TRACE). */
struct motor_trace_sample {
	motor_value omega;   /**< PLL speed, rad/s electrical. */
	motor_value omega_f; /**< Low-passed PLL speed, rad/s electrical. */
	motor_value e_mag;   /**< Back-EMF estimate magnitude, V. */
	motor_value id, iq;  /**< Measured current in the control frame, A. */
	motor_value hf_eps;  /**< HF angle error of the last valid sample (~ rad); hfi only. */
	motor_value hf_w;    /**< Weight of the HF angle in the PLL, 0..1; hfi only. */
};

/**
 * \brief Record CONFIG_PMSM_MOTOR_TRACE_SAMPLES samples, one every \p div
 *        controller steps, from the next step on.
 *
 * A controller step is one PWM cycle, or control-divider cycles with a
 * split cycle (power-stage property control-divider > 1).
 *
 * \retval 0 Armed.
 * \retval -EINVAL \p div is 0.
 * \retval -ENOTSUP Built without CONFIG_PMSM_MOTOR_TRACE.
 */
int motor_trace_start(const struct device *dev, unsigned int div);

/**
 * \brief The recorded trace, once complete.
 *
 * \param s Set to the buffer (valid until the next motor_trace_start()).
 * \param n Set to the number of samples.
 *
 * \retval 0 Complete.
 * \retval -EBUSY Still recording.
 * \retval -ENODATA Never started.
 * \retval -ENOTSUP Built without CONFIG_PMSM_MOTOR_TRACE.
 */
int motor_trace_read(const struct device *dev, const struct motor_trace_sample **s, size_t *n);

/** \} */

#ifdef __cplusplus
}
#endif

#endif /* PMSM_MOTOR_H_ */
