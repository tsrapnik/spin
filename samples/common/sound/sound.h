/*
 * SPDX-License-Identifier: MIT
 *
 * Arcade-style sounds through a stopped pmsm,motor (motor_excite_start()),
 * shared by the samples. Shell (with CONFIG_SHELL): "sound list",
 * "sound play <name> [mA]", "sound stop" on the motor0 node.
 */

#ifndef SAMPLES_COMMON_SOUND_H_
#define SAMPLES_COMMON_SOUND_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

/** \brief Default amplitude, A: clearly audible on the FIT1036, far below the trip. */
#define SOUND_AMP_DEFAULT 0.3f

/**
 * \brief Start the sound \p name on \p motor at \p amp amps; returns at once.
 *
 * The sound ends on its own after sound_duration_ms(); sound_playing()
 * tells when.
 *
 * \retval 0 Started.
 * \retval -ENOENT No sound of that name.
 * \retval -EALREADY A sound is playing.
 * \retval -EBUSY, -EAGAIN, -EIO, -ERANGE From motor_excite_start(): not
 *         stopped, maybe coasting, in FAULT, sensing fault.
 */
int sound_play(const struct device *motor, const char *name, float amp);

/** \brief A sound started by sound_play() has not ended yet. */
bool sound_playing(void);

/** \brief End the sound now (no-op if none plays). */
void sound_stop(void);

/** \brief Length of the sound \p name, ms; 0 if there is none. */
uint32_t sound_duration_ms(const char *name);

#endif /* SAMPLES_COMMON_SOUND_H_ */
