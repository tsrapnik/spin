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

#include <pmsm/foc.h>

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
/**
 * \brief Mechanical rotor angle from one read (~0.14 ms), raw encoder counts
 *        in the motor's positive direction (no offset or correction: for
 *        differences and returns to the same place), rad in [-pi, pi]. The
 *        plant's angle in the simulation.
 */
int bench_rotor_mech(float *theta);
/** \brief As bench_rotor_theta() from one read (~0.14 ms), for logging while turning. */
int bench_rotor_theta_fast(float *theta);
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

/**
 * \name Zero-speed drive with the library (zs.c, v2 Z5)
 * \{
 */

struct device;
struct power_stage_sample;
struct shell;

/** \brief Snapshot of the zero-speed drive. */
struct zs_status {
	enum foc_state state; /**< Sequencer state. */
	unsigned int faults;  /**< Fault bits that caused FAULT. */
	float theta;          /**< PLL angle, rad el. */
	float omega_f;        /**< Averaged PLL speed, rad/s el. */
	struct foc_dq i;      /**< Measured current in the PLL frame, A. */
	float vbus;           /**< Bus voltage, V. */
	float hf_level;       /**< Injection level 0..1. */
	float hf_w;           /**< Weight of the HF angle in the PLL. */
	float pol_ratio;      /**< Last polarity test: response with / without bias. */
	bool pol_flipped;     /**< The last polarity test flipped the angle. */
	float pos;            /**< Estimated position, rad mech, 0 where RUN began. */
	float pos_ref;        /**< Position reference, rad mech. */
	bool pos_mode;        /**< Following zs_set_position(). */
};

/** \brief Result of zs_pol(). */
struct zs_pol_result {
	unsigned int n, ok, flipped;
	float err_max;   /**< Largest |PLL - encoder| of the correct starts, deg el. */
	float err_sum;   /**< Sum of the signed errors of the correct starts, deg el. */
	float moved_max; /**< Largest rotor motion from release to RUN, deg mech. */
	float ratio_min; /**< Smallest polarity contrast |ratio - 1|. */
};

/** \brief The zero-speed drive owns the power-stage callback (drive.c forwards). */
bool zs_active(void);
/** \brief Per PWM cycle while zs_active(), from drive.c's callback. */
void zs_isr(const struct device *dev, const struct power_stage_sample *s);
/** \brief Offsets, then HF lock, polarity, RUN towards \p rpm. Switches the hold off. */
int zs_start(float rpm);
/** \brief Injection amplitude for the next zs_start(), V; -EINVAL outside (0, vbus-min / 4]. */
int zs_set_vh(float vh);
/** \brief Polarity-test settings for the next zs_start() (A, s, s). */
void zs_set_polarity(float i_pol, float t_ramp, float t_window);
/** \brief Target speed, rpm; may cross 0. */
int zs_set_speed(float rpm);
/** \brief Move to \p deg (mechanical, 0 where RUN began) at up to \p rpm (0: max). */
int zs_set_position(float deg, float rpm);
/**
 * \brief Position test v3, P4.1: \p cycles of 0 -> +turns -> 0 -> -turns -> 0
 *        at \p rpm from a running drive at 0; the encoder at every return
 *        to 0 against the one at the start. Prints CSV to \p sh if set.
 * \param err_max Largest |return - start|, deg mech.
 * \param trend Last return - first return, deg mech.
 */
int zs_rep(const struct shell *sh, unsigned int cycles, float turns, float rpm, float *err_max,
	   float *trend);
/** \brief Stop and hand the callback back to drive.c (bridge off). */
void zs_stop(void);
/** \brief Sequencer state (STOP while inactive); fills \p out if not NULL. */
enum foc_state zs_get(struct zs_status *out);
/**
 * \brief Z5.1: \p n HFI starts at positions spread over one mechanical
 *        turn, each compared with the encoder. Prints CSV to \p sh if set.
 */
int zs_pol(const struct shell *sh, unsigned int n, float i_hold, struct zs_pol_result *res);

/** \} */

/**
 * \name Common-mode current, touch feasibility (cm.c)
 * \{
 */

/** \brief The common-mode probe owns the power-stage callback (drive.c forwards). */
bool cm_active(void);
/** \brief Per PWM cycle while cm_active(), from drive.c's callback. */
void cm_isr(const struct device *dev, const struct power_stage_sample *s);
/** \brief Per PWM cycle, always, from drive.c's callback: adds \p s to armed i0 sums. */
void cm_tap(const struct power_stage_sample *s);
/**
 * \brief The period written in this callback should be a probe period
 *        ("cm every"); call after cm_tap() in the same callback.
 */
bool cm_probe_due(void);
/** \brief Probe every \p n-th period of zs at standstill; 0: off ("cm every"). */
void cm_set_every(unsigned int n);

/** \} */

#endif /* HFI_BENCH_H_ */
