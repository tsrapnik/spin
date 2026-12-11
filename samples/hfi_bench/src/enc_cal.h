/*
 * SPDX-License-Identifier: MIT
 *
 * AS5600 calibration of this motor, from "enc map" at 1 A (2026-12-11, sensor remounted;
 * docs/LOG.md, Z1.1 AS5600 reference). "enc map" prints these lines; paste
 * them here after the sensor board or the magnet has been moved.
 *
 * Electrical angle = dir * 11 * mechanical - offset - correction, the
 * correction being sum over n = 1..4 of a[n] cos(n phi) + b[n] sin(n phi),
 * phi the mechanical angle of the raw reading. Degrees electrical.
 */

#ifndef HFI_BENCH_ENC_CAL_H_
#define HFI_BENCH_ENC_CAL_H_

#define ENC_CAL_DIR        1
#define ENC_CAL_OFFSET_DEG 32.409f
#define ENC_CAL_A_DEG      {0.395f, -0.353f, 0.015f, -0.152f}
#define ENC_CAL_B_DEG      {-0.628f, -0.553f, 0.011f, -0.060f}

#endif /* HFI_BENCH_ENC_CAL_H_ */
