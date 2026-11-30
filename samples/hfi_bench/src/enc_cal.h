/*
 * SPDX-License-Identifier: MIT
 *
 * AS5600 calibration of this motor, from "enc map" at 1 A (2026-11-30,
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
#define ENC_CAL_OFFSET_DEG 29.186f
#define ENC_CAL_A_DEG      {-0.093f, 3.844f, 0.009f, -0.071f}
#define ENC_CAL_B_DEG      {-0.452f, 0.481f, -0.010f, 0.181f}

#endif /* HFI_BENCH_ENC_CAL_H_ */
