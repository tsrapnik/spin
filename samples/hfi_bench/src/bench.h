/*
 * SPDX-License-Identifier: MIT
 *
 * HFI bench sample: interfaces between the encoder part (enc.c) and the
 * fixed-angle current hold (drive.c).
 */

#ifndef HFI_BENCH_H_
#define HFI_BENCH_H_

#include <stdbool.h>
#include <stdint.h>

/** \brief AS5600 counts per mechanical turn. */
#define ENC_COUNTS 4096U

/** \brief One encoder reading. */
struct enc_sample {
	uint16_t raw;    /**< RAW ANGLE, 0..4095 counts. */
	uint32_t cycles; /**< k_cycle_get_32() at the end of the read. */
};

/**
 * \brief Read the RAW ANGLE register (one 2-byte I2C transaction).
 *
 * Thread context only (I2C). \p s is unchanged on error.
 *
 * \retval 0 Done.
 * \retval -EIO I2C error.
 */
int enc_read(struct enc_sample *s);

/**
 * \brief Electrical angle of a (possibly averaged) raw reading, with the
 *        offset and correction from enc_cal.h or the last "enc align" /
 *        "enc map".
 *
 * \return Angle in rad, in [-pi, pi].
 */
float enc_theta_el(float raw);

/**
 * \brief Electrical rotor angle: the calibrated encoder on the hardware,
 *        the plant angle in the simulation.
 *
 * \retval 0 Done.
 * \retval -EIO Read error.
 */
int bench_rotor_theta(float *theta);

/** \brief Averages of the current loop, low-pass filtered over about 10 ms. */
struct drive_stat {
	bool on;       /**< Hold requested and no fault. */
	uint32_t trip; /**< DRIVE_TRIP_* of the last fault, 0 if none. */
	float id, iq;  /**< Measured current on the commanded axis, A. */
	float vd, vq;  /**< Voltage command, V. */
	float vbus;    /**< Bus voltage, V. */
};

#define DRIVE_TRIP_BREAK   1U /**< Break input (STSPIN830 EN/FAULT). */
#define DRIVE_TRIP_CURRENT 2U /**< Phase current above the trip level or not finite. */
#define DRIVE_TRIP_ENABLE  3U /**< The bridge did not enable. */

/** \brief Command of the fixed-angle current loop. */
struct drive_cmd {
	float theta;   /**< Current-loop angle (d axis), rad el. */
	float id, iq;  /**< Current references, A, limited to the hold limit. */
	float theta_h; /**< Injection axis, rad el (stationary frame). */
	float vh;      /**< Injection amplitude, V; 0 = no injection. */
};

/**
 * \brief HF response sums over the measured periods, stationary frame.
 *
 * Per period: da, db = sign * (i[k] - i[k-1]) (alpha, beta), with the
 * sign of the injection voltage applied between the two samples.
 */
struct drive_hf {
	uint32_t n;          /**< Periods summed. */
	float sa, sb;        /**< Sums of da, db, A. */
	float saa, sbb, sab; /**< Sums of da^2, db^2, da*db, A^2. */
	float id, iq;        /**< Sums of the fundamental current on theta, A. */
};

/**
 * \brief Set the current loop and the injection.
 *
 * Calibrates the current offsets first if the bridge is off.
 *
 * \retval 0 Running (the bridge switches on within one PWM period).
 * \retval -EINVAL A value is not finite.
 * \retval -EIO Offset calibration failed.
 */
int drive_set(const struct drive_cmd *c);

/**
 * \brief Sum the HF response over the next \p periods PWM periods.
 *
 * \retval 0 Done.
 * \retval -EIO The drive is off or tripped.
 * \retval -ETIMEDOUT Too few samples in twice the nominal time.
 */
int drive_hf_measure(unsigned int periods, struct drive_hf *hf);

/** \brief PWM period, s. */
float drive_ts(void);

/**
 * \brief Hold a d current on a fixed electrical angle, no injection.
 *
 * Calibrates the current offsets first if the bridge is off. Can be called
 * again while holding to move the angle or change the current.
 *
 * \param theta Electrical angle of the current vector, rad.
 * \param id Current, A, limited to the hold limit.
 *
 * \retval 0 Holding (the bridge switches on within one PWM period).
 * \retval -EINVAL \p theta or \p id is not finite.
 * \retval -EIO Offset calibration failed.
 */
int drive_hold(float theta, float id);

/**
 * \brief Move a held d current from \p *theta to \p to in steps of at most
 *        3 degrees electrical every 2 ms, so the rotor follows.
 *
 * \param theta Start angle, rad el (unwrapped); set to \p to.
 *
 * \retval 0 Done.
 * \retval -EINVAL, -EIO As drive_hold().
 */
int drive_ramp(float *theta, float to, float id);

/** \brief Switch the bridge off and clear a fault. */
void drive_off(void);

/** \brief Read the current-loop averages. */
void drive_get(struct drive_stat *st);

/** \brief Register the power-stage callback. Called once from main(). */
int drive_init(void);

/** \brief "hfi sweep" settings. */
struct hfi_sweep_cfg {
	float vh;           /**< Injection amplitude, V. */
	float id, iq;       /**< Current references on the encoder's d axis, A. */
	unsigned int ms;    /**< Measuring time per injection axis. */
	unsigned int steps; /**< Axes per electrical turn. */
	bool off_after;     /**< Switch the bridge off at the end. */
	bool quiet;         /**< Print only the fit, not every point. */
};

/** \brief Result of "hfi sweep". Angles rad el, currents A, inductances H. */
struct hfi_fit {
	float ld, lq;     /**< Incremental inductances. */
	float ks;         /**< Saliency ratio (L_q - L_d) / (L_q + L_d). */
	float delta;      /**< Low-inductance axis from the encoder's d axis. */
	float step;       /**< Mean HF step along the injection axis. */
	float pol, pol_q; /**< cos(phi) / sin(phi) term of the step: polarity signal. */
	float h6;         /**< 6th-harmonic amplitude of the step. */
	float sd_perp;    /**< Per-period noise across the injection axis. */
	float ang_sd_1ms; /**< Angle noise from 1 ms of averaging. */
	float th_r;       /**< Rotor angle at the start. */
	float th_r_dev;   /**< Largest rotor movement during the sweep. */
};

struct shell;

/**
 * \brief Step the injection axis through one electrical turn, fit the
 *        model (hfi.c) and print the points and the fit.
 *
 * \param sh Shell to print to, or NULL for printk.
 *
 * \retval 0 Done.
 * \retval -EIO Drive tripped or encoder error.
 */
int hfi_sweep(const struct hfi_sweep_cfg *cfg, const struct shell *sh, struct hfi_fit *fit);

#endif /* HFI_BENCH_H_ */
