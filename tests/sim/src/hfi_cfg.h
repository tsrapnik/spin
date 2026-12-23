/*
 * SPDX-License-Identifier: MIT
 *
 * Shared settings of the HF-injection sim tests: the salient FIT1036 plant
 * and the controller and sequencer settings for the zero-speed start.
 */

#ifndef PMSM_SIM_HFI_CFG_H_
#define PMSM_SIM_HFI_CFG_H_

#include <pmsm/motors/fit1036.h>

#include "drive.h"

#define HFI_DEG (PLANT_PI / 180.0)

/* sim_motor with the measured saliency, d saturation and cross-saturation. */
static inline struct plant_params hfi_salient(void)
{
	struct plant_params p = sim_motor;

	p.ld = FIT1036_LD;
	p.lq = FIT1036_LQ;
	p.dsat = FIT1036_DSAT;
	p.cross = FIT1036_CROSS;
	return p;
}

/* hfi_salient() with the measured detent torque (Z1.1 map; phases 0, not measured). */
static inline struct plant_params hfi_detent(void)
{
	struct plant_params p = hfi_salient();

	p.detent[0] = (struct plant_detent){.n = 2U, .t = FIT1036_DETENT2};
	p.detent[1] = (struct plant_detent){.n = 4U, .t = FIT1036_DETENT4};
	p.detent[2] = (struct plant_detent){.n = 24U, .t = FIT1036_COGGING24};
	return p;
}

/*
 * 1.5 V injection (binding default) per 20 kHz, blend 100..200 rad/s el, off above 300, 20 ms
 * fade. Split cycle: N times the voltage, so the HF current step (v_h T_PWM / L) is the 20 kHz
 * one; at 1.5 V the HF angle noise is sqrt(2) higher at low frequency and the hold sticks and slips
 * (LOG.md, S4 Split angle bias: HF noise).
 */
static inline drive_cc_t hfi_cycle_cfg(void)
{
	drive_cc_t c = drive_cycle_cfg;

	c.hfi_vh = 1.5f * (float)DRIVE_SPLIT;
	c.hfi_ks = (FIT1036_LQ - FIT1036_LD) / (FIT1036_LQ + FIT1036_LD);
	c.hfi_w_lo = 100.0f;
	c.hfi_w_hi = 200.0f;
	c.hfi_w_off = 300.0f;
	c.hfi_t_fade = 0.02f;
	c.hfi_psi = FIT1036_PSI;
	return c;
}

/* Lock 50 ms, polarity 0.5 A with 5 ms windows and 3 ms ramps (binding defaults): RUN after 66 ms.
 */
static inline drive_sc_t hfi_seq_cfg(void)
{
	drive_sc_t s = drive_seq_cfg;

	s.hfi = 1U;
	s.t_lock = 0.05f;
	s.i_pol = 0.5f;
	s.t_pol_ramp = 0.003f;
	s.t_pol_meas = 0.005f;
	return s;
}

#endif /* PMSM_SIM_HFI_CFG_H_ */
