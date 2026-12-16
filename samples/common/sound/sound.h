/*
 * SPDX-License-Identifier: MIT
 *
 * Arcade-style sounds through a stopped pmsm,motor (motor_excite_start()),
 * shared by the samples. Shell (with CONFIG_SHELL): "sound list",
 * "sound play <name> [mA] [deg]", "sound axis [deg]", "sound stop" on the
 * motor0 node.
 */

#ifndef SAMPLES_COMMON_SOUND_H_
#define SAMPLES_COMMON_SOUND_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

/** \brief Default amplitude, mA: clearly audible on the FIT1036, far below the trip. */
#define SOUND_AMP_MA_DEFAULT 300

/**
 * \brief Default excitation axis, degrees electrical from the estimated d axis
 *        (motor_excite_start_at()); sound_axis_set() changes it at run time.
 */
#define SOUND_AXIS_DEG_DEFAULT 30

/**
 * \brief Start the sound \p name on \p motor at \p amp_ma mA (at most 2000);
 *        returns at once.
 *
 * Plays on the axis set by sound_axis_set() (SOUND_AXIS_DEG_DEFAULT at boot).
 * The sound ends on its own after sound_duration_ms(); sound_playing()
 * tells when.
 *
 * \retval 0 Started.
 * \retval -ENOENT No sound of that name.
 * \retval -EALREADY A sound is playing.
 * \retval -EBUSY, -EAGAIN, -EIO, -ERANGE From motor_excite_start(): not
 *         stopped, maybe coasting, in FAULT, sensing fault.
 */
int sound_play(const struct device *motor, const char *name, uint32_t amp_ma);

/**
 * \brief sound_play() on the axis \p offset_deg degrees electrical from the
 *        estimated d axis.
 *
 * \retval -EINVAL \p offset_deg is outside -360..360.
 * \return Otherwise as sound_play().
 */
int sound_play_at(const struct device *motor, const char *name, uint32_t amp_ma,
		  int32_t offset_deg);

/**
 * \brief Set the axis sound_play() uses, degrees electrical from the estimated
 *        d axis (clamped to -360..360).
 */
void sound_axis_set(int32_t deg);

/** \brief The axis sound_play() uses, degrees electrical from the estimated d axis. */
int32_t sound_axis_get(void);

/** \brief A sound started by sound_play() has not ended yet. */
bool sound_playing(void);

/** \brief End the sound now (no-op if none plays). */
void sound_stop(void);

/** \brief Length of the sound \p name, ms; 0 if there is none. */
uint32_t sound_duration_ms(const char *name);

#endif /* SAMPLES_COMMON_SOUND_H_ */
