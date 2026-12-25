/*
 * SPDX-License-Identifier: MIT
 */

/**
 * \file
 * \brief DFRobot FIT1036 on the X-NUCLEO-IHM16M1: one parameter set for the
 * devicetree (integers with unit suffixes) and for C (floats, SI units).
 *
 * Measured values, docs/HARDWARE.md and docs/LOG.md (M5.1, M5.2):
 * - Resistance: 1.93 ohm winding plus about 0.6 ohm per bridge leg
 *   (STSPIN830 on-resistance and shunt). The controller computes voltages
 *   from duties, so it sees the sum. The sim lumps the bridge into the
 *   winding by default; the non-ideal inverter tests split them
 *   (FIT1036_RW, FIT1036_R_BRIDGE).
 * - Dead time: 160 ns effective per edge (pulse length with the current
 *   into the leg against no load, LOG.md, M5.2 dead time; +-30 ns).
 * - Inductance 0.63 mH (LCR, one rotor position), flux linkage 9.6 mWb,
 *   11 pole pairs.
 * - Incremental inductances at 10 kHz and i = 0 (HF injection, LOG.md,
 *   Z1.2 HF response): L_d 0.47 mH, L_q 0.81 mH, saliency ratio 26 % at
 *   one position, 22-36 % over a turn. Saturation saliency: L_d falls
 *   with +i_d (polarity), the axis moves about 9 degrees el per A of i_q.
 * - Inertia: measured with a torque step on the bench (LOG.md, P4.2 inertia):
 *   2.4e-5 kg m^2, 4x the first estimate from the rotor ring.
 *
 * Devicetree: include <pmsm/fit1036.dtsi> and expand FIT1036_DT_MOTOR in a
 * pmsm,motor or pmsm,sim-power-stage node.
 */

#ifndef PMSM_MOTORS_FIT1036_H_
#define PMSM_MOTORS_FIT1036_H_

/** \brief Winding resistance per phase, micro-ohm (measured). */
#define FIT1036_WINDING_MICRO_OHMS 1930000
/** \brief IHM16M1 bridge leg resistance in series with each phase, micro-ohm (measured). */
#define FIT1036_BRIDGE_MICRO_OHMS  600000

/** \brief Effective dead time per edge of the STSPIN830, ns (measured at 0.13 A). */
#define FIT1036_DEAD_TIME_NS                160
/** \brief Temperature coefficient of copper, ppm/K (3930 = 0.393 %/K). */
#define FIT1036_ALPHA_PPM_PER_K             3930
/** \brief Temperature of FIT1036_WINDING_MICRO_OHMS, milli-deg C (room; ⚠ not recorded, W1C.1). */
#define FIT1036_WINDING_REF_MILLICELSIUS    25000
/**
 * \brief Heat capacity of the winding node, mJ/K. ⚠ Estimate until W1.3:
 * the plan's 1-4 K in 30 s at 0.5 A (0.95 W) gives 7-28 J/K adiabatic.
 */
#define FIT1036_THERMAL_CAPACITY_MJ_PER_K   15000
/** \brief Winding node to ambient, mK/W. ⚠ Estimate until W1.3 (tau = C R_th = 225 s). */
#define FIT1036_THERMAL_RESISTANCE_MK_PER_W 15000

/** \brief Effective phase resistance (winding + bridge), micro-ohm. */
#define FIT1036_RESISTANCE_MICRO_OHMS      2530000
/** \brief Phase inductance, nano-henry. */
#define FIT1036_INDUCTANCE_NANO_HENRIES    630000
/** \brief Incremental d inductance at i = 0 and 10 kHz, nano-henry (HF injection). */
#define FIT1036_LD_NANO_HENRIES            472000
/** \brief Incremental q inductance at i = 0 and 10 kHz, nano-henry (HF injection). */
#define FIT1036_LQ_NANO_HENRIES            807000
/**
 * \brief d-axis saturation, 1/kA: incremental L_d = L_d0 exp(-c i_d), fitted
 *        to L_d at +-0.25/0.5/0.8 A (within 4 uH; LOG.md, Z2.1 plant).
 */
#define FIT1036_DSAT_MILLI_PER_AMP         179
/** \brief Cross-saturation k, nano-henry per amp: low-L axis moves with i_q. */
#define FIT1036_CROSS_NANO_HENRIES_PER_AMP 53200
/** \brief Permanent-magnet flux linkage, micro-weber. */
#define FIT1036_FLUX_LINKAGE_MICRO_WEBERS  9600
/** \brief Pole pairs. */
#define FIT1036_POLE_PAIRS                 11
/** \brief Rotor inertia, nano-kg-m^2 (measured, LOG.md, P4.2 inertia). */
#define FIT1036_INERTIA_NANO_KG_M2         24000

/*
 * Torques with zero current, from the 120-point encoder map at 0.5 and 1 A
 * (LOG.md, Z1.1 map: lines that scale as 1/I). Sim only; the phases were
 * not recorded, the sim uses 0.
 */
/** \brief Bearing (Coulomb) friction, micro-newton-metre. */
#define FIT1036_FRICTION_MICRO_NM  2100
/** \brief Detent torque at 2 periods per electrical period, micro-newton-metre. */
#define FIT1036_DETENT2_MICRO_NM   8000
/** \brief Detent torque at 4 periods per electrical period, micro-newton-metre. */
#define FIT1036_DETENT4_MICRO_NM   1800
/**
 * \brief Slot cogging, 264 periods per turn (24 per electrical period),
 *        micro-newton-metre: the map's bin 24, read as the 264 line aliased
 *        by 120 points (could also be 24 per turn; not resolved).
 */
#define FIT1036_COGGING24_MICRO_NM 5000

/**
 * \brief HF angle correction of this FIT1036 + IHM16M1 (bench against the
 *        AS5600, docs/LOG.md P4.4): offset, electrical millidegrees.
 *
 * The HF axis error is mostly a 6th electrical harmonic of 6 deg el, the same
 * at 1.5 and 4.5 V injection and in both directions (a saliency harmonic of
 * the motor, not dead time). Per unit: measure with samples/hfi_bench.
 */
#define FIT1036_HFI_OFFSET_MILLIDEGREES 370
/* clang-format off */
/** \brief HF angle map, <order a b> triplets in electrical millidegrees (DT array cells). */
#define FIT1036_HFI_MAP_MDEG 6 220 6360 12 220 120 2 (-920) (-110) 4 (-340) (-560)
/**
 * \brief Detent feedforward of this FIT1036, <order a b> triplets in
 *        microamps (DT array cells): identified at 5 rpm with the HF map
 *        applied, refined from the residual at 1 rpm over whole turns
 *        (P4.4; three sessions within 0.7 mA). 6.8, 2.8, 0.3 and 0.3 mNm;
 *        0.1..0.2 mNm left.
 */
#define FIT1036_DETENT_FF_UA 2 (-27200) (-32900) 4 15400 8600 8 (-800) 1700 12 1600 (-1500)
/**
 * \brief Detent feedforward per mechanical turn of this FIT1036, <order a b>
 *        triplets in microamps (DT array cells): the 24-slot line and its
 *        harmonics, the 25 and 23 sidebands of the magnet spread (P4.4,
 *        samples/hfi_bench "zs mech", 3 rpm plus a 1 rpm refine, two
 *        sessions within 0.2 mA). 0.2..2.5 mNm each, 0.04..0.12 mNm left.
 *        In a frame tied to the electrical angle: placed after power-up by
 *        motor_align_detent().
 */
#define FIT1036_DETENT_FF_MECH_UA                                                                  \
	24 3700 15400 25 (-8200) (-3800) 23 1000 3900 48 (-500) 14600 72 (-7400) 13600 96 1600   \
		(-10900) 46 1600 (-400) 26 900 (-1300)
/* clang-format on */

/**
 * \brief IHM16M1 current-sense LSB, micro-amp: 3.3 V / 4096 over
 *        0.33 ohm x 1.528 (12-bit ADC).
 */
#define IHM16M1_CURRENT_LSB_MICROAMPS   1598
/**
 * \brief IHM16M1 current-sense noise per phase sample, micro-amp (sigma):
 *        2.4 mA per alpha/beta sample difference measured (Z1.2) is
 *        1.7 mA per alpha/beta sample, 2.1 mA per phase, of which the
 *        quantisation is 0.46 mA.
 */
#define IHM16M1_CURRENT_NOISE_MICROAMPS 2000

/** \brief Effective phase resistance, ohm. */
#define FIT1036_RS        (FIT1036_RESISTANCE_MICRO_OHMS * 1e-6f)
/** \brief Winding resistance without the bridge, ohm. */
#define FIT1036_RW        (FIT1036_WINDING_MICRO_OHMS * 1e-6f)
/** \brief Bridge leg resistance, ohm. */
#define FIT1036_R_BRIDGE  (FIT1036_BRIDGE_MICRO_OHMS * 1e-6f)
/** \brief Effective dead time per edge, s. */
#define FIT1036_T_DEAD    (FIT1036_DEAD_TIME_NS * 1e-9f)
/** \brief Temperature coefficient of the winding resistance, 1/K. */
#define FIT1036_ALPHA     (FIT1036_ALPHA_PPM_PER_K * 1e-6f)
/** \brief Phase inductance, H. */
#define FIT1036_LS        (FIT1036_INDUCTANCE_NANO_HENRIES * 1e-9f)
/** \brief Incremental d inductance, H. */
#define FIT1036_LD        (FIT1036_LD_NANO_HENRIES * 1e-9f)
/** \brief Incremental q inductance, H. */
#define FIT1036_LQ        (FIT1036_LQ_NANO_HENRIES * 1e-9f)
/** \brief d-axis saturation, 1/A. */
#define FIT1036_DSAT      (FIT1036_DSAT_MILLI_PER_AMP * 1e-3f)
/** \brief Cross-saturation, H/A. */
#define FIT1036_CROSS     (FIT1036_CROSS_NANO_HENRIES_PER_AMP * 1e-9f)
/** \brief Flux linkage, Wb. */
#define FIT1036_PSI       (FIT1036_FLUX_LINKAGE_MICRO_WEBERS * 1e-6f)
/** \brief Pole pairs. */
#define FIT1036_PP        ((unsigned int)FIT1036_POLE_PAIRS)
/** \brief Rotor inertia, kg-m^2. */
#define FIT1036_J         (FIT1036_INERTIA_NANO_KG_M2 * 1e-9f)
/** \brief Bearing friction, Nm. */
#define FIT1036_FRICTION  (FIT1036_FRICTION_MICRO_NM * 1e-6f)
/** \brief Detent torque, 2 per electrical period, Nm. */
#define FIT1036_DETENT2   (FIT1036_DETENT2_MICRO_NM * 1e-6f)
/** \brief Detent torque, 4 per electrical period, Nm. */
#define FIT1036_DETENT4   (FIT1036_DETENT4_MICRO_NM * 1e-6f)
/** \brief Slot cogging, 24 per electrical period, Nm. */
#define FIT1036_COGGING24 (FIT1036_COGGING24_MICRO_NM * 1e-6f)

#endif /* PMSM_MOTORS_FIT1036_H_ */
