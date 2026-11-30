# Feature backlog (not in v1)

Candidates that would improve the library. Move an item into `docs/PLAN.md` when scheduled.

## Deferred from v1 scope
- Auto-restart after fault (configurable retries/back-off)
- Stall / observer-loss detection (inputs exist: `foc_pll.err`, `foc_pll.f_err`, `|ê|` vs ψ·ω̂)
- Sensorless reversal through zero speed for motors **without** saliency (HFI motors: PLAN v2): I/f through zero with a
  stabilising loop (torque without position; recorded as not chosen for v2 in PLAN.md)
- Smooth angle-error blend from forced angle to observer (v1: hard switch)
- Lower handover speed: reduce i_d before the switch, or compensate the Rs error in I/f (v1 switches at 30 rad/s
  because ΔR·i_d reads as EMF, see LOG.md, M3.2–M3.4)
- Report voltage saturation in `motor_status` (and `motor status`): at the voltage limit the speed silently
  settles below the target (sample at 24 V with 1 mNm·s/rad friction tops out at ≈ 980 rpm); SPMSM field weakening
  to go beyond it
- Active damping of the align/I/f swing (q current from the EMF in the forced frame), if the hardware needs it
- Minimum running speed below the handover speed on the v1 (I/f) path (the observer tracks down to ≈ 5 rad/s once
  locked); HFI motors get it from PLAN v2
- Runtime parameter override (API + shell `motor params`)
- Gain/parameter persistence via Zephyr settings
- Fault callback in the public API
- Multi-motor validation (two instances on one MCU, ISR budget)

## Control & estimation
- Angle wobble from back-EMF harmonics (≈ 1.35° at 6·f_e, LOG.md, speed noise): the speed feedback is
  averaged, but the current loop still runs in the wobbling frame (≈ 22 mA of 6·f_e in i_q). Harmonic-aware observer
  (EMF model with 5th/7th terms) or angle correction from a measured EMF shape
- Residual speed-estimate ripple (≈ 9 rpm sd at 400 rpm, LOG.md, 2·f_e ripple): the 24-slot line at
  24·f_m (≈ 2 % EMF ripple, constant with speed) needs a slot-harmonic term in the observer or a slower speed loop;
  the exact-2·f_e line (falls with speed, cause open) needs a per-phase current-gain calibration and a d-current
  step at constant speed to tell sensing from motor asymmetry
- Measure the rotor inertia (HARDWARE.md) and retune the speed loop
- ADC interrupt as zero-latency / `IRQ_DIRECT_CONNECT`: entry jitter 1.9–13.5 µs after the peak (kernel
  `irq_lock` sections and other interrupts), worst end 29 µs of 50 µs (M5.5). Needed before running two motors or a
  higher PWM frequency; the motor callback makes no kernel calls already
- Faster per-cycle code: 14 µs mean / 18–20 µs max in the ADC interrupt while running (≈ 2000 cycles at 144 MHz,
  28 % CPU); profile `foc_cycle_step` (observer, PLL, sincos) with the DWT counter
- Measure phase voltages (resistor dividers) → better observer at low speed, dead-time-free voltage
- Current-loop decoupling feed-forward (−ωL·iq on d, +ω(L·id + ψ) on q): faster disturbance rejection at
  high speed; v1 relies on the PI integrators
- Half-period duty latch: TIM1 update at both peak and valley (RCR = 0), duty from ISR k latched at the
  next valley → loop delay 1.0·Ts instead of 1.5·Ts (~1.5× current bandwidth at equal phase margin).
  Needs: ISR + ADC done within Ts/2 every cycle (top-priority direct IRQ, overrun detection; a late
  ISR latches at the peak, moves the window off the sample and makes the delay jitter); observer duty
  history pairing each sample with ½ d_k−1 + ½ d_k; plant with half-period steps; delay reported by the
  power-stage driver (`get_info`) instead of the fixed `FOC_ADVANCE_PERIODS`. See `docs/img/timing-half.svg`.
  Decide after M5.2/M5.5
- Dead-time & switch voltage-drop compensation
- Flying start / catch spinning motor (observer pre-sync with PWM off)
- Motor parameter identification (Rs, Ls, Ld/Lq, flux, inertia) + auto-tuning
- IPMSM: MTPA, Ld≠Lq observer, field weakening
- Overmodulation, 6-step at high speed
- Adaptive observer gains / online Rs estimation (temperature)
- Torque mode, position control layer, Zephyr `sensor`-based encoder/Hall fallback
- Regenerative braking / DC-bus over-voltage chopper control

## Hardware
- Single-shunt / 2-shunt topologies (mind patents)
- Dual-ADC simultaneous sampling of 2 phase currents (C562+): no skew, shorter window → higher max duty
- 3rd ADC (C5A3) for 3rd-current sum check / offset diagnostics or phase-voltage sampling
- Further power-stage drivers (other STM32 families, nRF, NXP, …)
- Fixed-point core for MCUs without FPU
- CORDIC sin/cos hook (STM32G4/H7/U5/C5). On a float core it saves maybe ~20–30 cycles per call
  (q1.31 conversion via `vcvt #31`, AHB write/read) against ~50 for `foc_sincos`, i.e. < 1 % of the
  20 kHz budget. It is also a shared peripheral (ISR-exclusive or locked) and not portable. Worth
  it for a fixed-point core or an MCU without FPU

## Tooling
- More static checks: CodeChecker/clang-tidy and sparse (`ZEPHYR_SCA_VARIANT`), MISRA C:2012 checking
  of the Zephyr guideline subset (ECLAIR/Coverity, commercial). Only if safety-style compliance is wanted
- Real-time data logging (ring buffer → RTT/shell), scope/tuning host tool
- Non-ideal inverter in sim (dead-time, switch drops); the sim power stage reports `dead-time-ns` but does not model
  it. ADC quantisation/noise: PLAN v2, Z2.2
- Userspace access to the power-stage API (syscalls); v1 calls it from the kernel only (ISR + motor thread)

## Documentation
- Short README as a signpost: only what the library is, what it runs on and its status, then one line per reader
  pointing to a dedicated doc: API (Doxygen / headers overview), physics and maths behind the library (the current
  README sections: frames, motor model, gains, observer, timing, diagrams), setting up your own motor (integration
  guide + BRINGUP.md), playing with the example board (NUCLEO-C542RC + IHM16M1 + FIT1036 guide: HARDWARE.md and
  the samples), design decisions (DESIGN.md), contributing/tests (build, lint, twister)
