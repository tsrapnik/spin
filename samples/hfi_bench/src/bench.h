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
 * \brief Electrical angle of a reading, from the offset of the last
 *        "enc align".
 *
 * \return Angle in rad, in [-pi, pi]; NaN before the first align.
 */
float enc_theta_el(uint16_t raw);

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

/**
 * \brief Hold a d current on a fixed electrical angle.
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

/** \brief Switch the bridge off and clear a fault. */
void drive_off(void);

/** \brief Read the current-loop averages. */
void drive_get(struct drive_stat *st);

/** \brief Register the power-stage callback. Called once from main(). */
int drive_init(void);

#endif /* HFI_BENCH_H_ */
