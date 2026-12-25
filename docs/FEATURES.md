# Feature backlog

Candidates that would improve the library. Move an item into `docs/PLAN.md` when scheduled.

## Deferred from v1 scope
- Auto-restart after fault (configurable retries/back-off)
- Stall / observer-loss detection (inputs exist: `foc_pll.err`, `foc_pll.f_err`, `|ê|` vs ψ·ω̂)
- Sensorless reversal through zero speed for motors **without** saliency (motors with saliency: done in v2, HF
  injection): I/f through zero with a stabilising loop (torque without position; not chosen for v2, DESIGN.md)
- Smooth angle-error blend from forced angle to observer (v1: hard switch)
- Lower handover speed: reduce i_d before the switch, or compensate the Rs error in I/f (v1 switches at 30 rad/s
  because ΔR·i_d reads as EMF, see LOG.md, M3.2–M3.4)
- Report voltage saturation in `motor_status` (and `motor status`): at the voltage limit the speed silently
  settles below the target (sample at 24 V with 1 mNm·s/rad friction tops out at ≈ 980 rpm); SPMSM field weakening
  to go beyond it
- Active damping of the align/I/f swing (q current from the EMF in the forced frame). Needed with the measured
  inertia (2.4e-5 kg·m², LOG.md P4.2): the align/I-f current is an undamped ≈ 43 Hz spring on the FIT1036, 60–80 rad/s
  p-p speed swing in I/f in the sim, up to 19 % overshoot into RUN from the dead point; only friction damps it
- Minimum running speed below the handover speed on the v1 (I/f) path (the observer tracks down to ≈ 5 rad/s once
  locked); HFI motors run down to 0 since v2
- Runtime parameter override (API + shell `motor params`)
- Gain/parameter persistence via Zephyr settings
- Fault callback in the public API
- Multi-motor validation (two instances on one MCU, ISR budget)

- Sounds while running or holding: add an excitation to the d reference in RUN (e.g. at an HFI hold) instead of only
  in STOP; needs a look at the HF split (tones near the injection frequency) and the speed loop (LOG.md, S1)
- Sound on hardware: loudness against amplitude and frequency, resonances of the FIT1036, a tuned
  `excite-bandwidth-hz`; reference feed-forward (L·di_ref/dt) for tones above the excitation loop bandwidth

## Control & estimation
- Angle wobble from back-EMF harmonics (≈ 1.35° at 6·f_e, LOG.md, speed noise): the speed feedback is
  averaged, but the current loop still runs in the wobbling frame (≈ 22 mA of 6·f_e in i_q). Harmonic-aware observer
  (EMF model with 5th/7th terms) or angle correction from a measured EMF shape
- Residual speed-estimate ripple (≈ 9 rpm sd at 400 rpm, LOG.md, 2·f_e ripple): the 24-slot line at
  24·f_m (≈ 2 % EMF ripple, constant with speed) needs a slot-harmonic term in the observer or a slower speed loop;
  the exact-2·f_e line (falls with speed) is probably a detent torque of ≈ 8 mNm at 2 per electrical period, found at
  standstill by `enc map` (LOG.md, Z1.1 AS5600 reference); confirm by its speed ripple ∝ 1/ω, then feed-forward it
  in i_q (θ-indexed) if it matters
- Faster per-cycle code: with HFI the ADC interrupt takes 20–21 µs (41 %) from SRAM, of which `foc_cycle_step` is
  ≈ 2350 cycles (16.3 µs) of plain arithmetic (LOG.md, Z5.3). Measured per call: PLL mix 479, current step 396,
  observer 277, SVPWM 101, sincos 93 cycles; ≈ 1000 more in `foc_cycle_step` itself (split, measure, schedule,
  `omega_avg` with three `%` and two divisions, `fill_status` with a sqrt and a division every cycle). Candidates:
  status fields computed only when read, power-of-two history index, one sincos per angle, the EMF error skipped at
  w = 1, `atomic_get` inlined (3 out-of-line calls into flash per cycle). Needed for 40 kHz PWM (budget 12.5 µs at
  50 %, ≈ 20 µs at 80 %: the run has to drop from ≈ 21 µs to ≤ 18 µs for a safe margin to the latch) or a second
  motor; at 36 kHz it runs at ≈ 75 % (LOG.md, PWM 36 kHz)
- Start cycle at 36 kHz: the first cycle after `motor start` runs 24 µs (86 %, 2.1 µs before the latch) against
  21 µs steady, probably `power_stage_enable()` from flash in the callback (LOG.md, PWM 36 kHz). Enable the bridge
  one cycle ahead or run the enable path from SRAM (GPIO BSRR writes directly)
- Offset calibration at `motor start` holds the motor lock ≈ 7 ms: the 1 ms thread misses ≈ 6 periods (motor
  status `late`). Calibrate before taking the lock, or at init
- Measure phase voltages (resistor dividers) → better observer at low speed, dead-time-free voltage
- Dead-time compensation in the drive (duty feedforward or the observer's voltage input) with the v5 bridge model
  (`foc_bridge_dead_time()`): would remove part of the observer's 5th/7th error and the dead-time share of the I/f
  handover error (LOG.md, W2.2). v5 uses the model for the R estimator only (PLAN.md v5, "Where the compensation
  acts"); in the ISR it costs two pattern walks per cycle, so a cheaper per-cycle form first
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
- Motor parameter identification + auto-tuning (`motor identify`; reuses `foc_hfi`). The
  gains are pole cancellation (Kp = L·ωc, Ki = R·ωc), so standstill tests cover the current loop:
  - L_d, L_q from the square-wave HF response, L = V_h·T_s/Δi along d̂ and q̂ (as Z1.2); also gives k_s, so
    `d-`/`q-inductance-nano-henries` need not be set in DT. Measure with a DC bias so the current does not cross zero (dead time
    eats into V_h there), use the measured Vbus. Incremental L at 10 kHz (eddy currents lower it slightly): fine for
    PI gains
  - R not from the HF signal (ωL ≫ R at 10 kHz; R is a T_s/τ correction and the HF resistance ≠ DC): from the
    d-axis PI output at standstill with a DC d-bias, v_d = R·i_d (POLARITY applies the bias already). Two currents
    of the **same sign**, R = Δv/Δi: the dead-time error flips with the current sign, so ±I_p does not cancel it.
    Measures Rs + ≈ 0.6 Ω bridge (LOG.md, M5.2 dead time): right for PI/observer, not for temperature
  - Flux linkage ψ = |ê|/ω during a short spin (HFI or I/f); inertia and friction from a torque step (dω/dt) for
    the speed loop; pole pairs need the encoder or counting
  - IP: HF inductance identification for commissioning is old prior art, but check active patents before scheduling
- IPMSM: MTPA, Ld≠Lq observer, field weakening
- Overmodulation, 6-step at high speed
- Adaptive observer gains / online Rs estimation
- Winding temperature from resistance: copper +0.39 %/K, so 1 °C needs R to ≈ 0.4 %. Limits: ≈ 24 % of the
  measured R is the bridge (RDS(on) has its own +0.4…0.7 %/K; subtract with a model or the driver temperature),
  dead-time error and ADC resolution at small currents. Expect ±5–10 °C per measurement, at standstill or with a
  short d-current injection while running (extra loss; keep the observer's Rs consistent)
- Thermal state estimator: Kalman filter fusing a thermal model with the intermittent R measurement. Model
  C·dT/dt = P − (T − T_amb)/R_th, P = 3/2·R(T̂)·|i|² (amplitude-invariant) + speed-dependent iron/friction loss;
  measurement z = R_bridge + R_0·(1 + α·(T − T_0)), linear in T. State [T_w, T_amb] (T_amb as random walk absorbs
  the model bias); optionally a second node (rotor/magnet) observed through ψ̂ at speed (NdFeB ≈ −0.1 %/K). Predict
  only when no measurement is available. Runs in the motor thread at ≤ 1 kHz, a few flops. C and R_th from a
  commissioning heat-up/cool-down with a DC current (same R measurement). The filter averages noise, **not** the
  systematic error of z (bridge, dead time): that bias sets the accuracy floor. Gives the average winding
  temperature, not the hot spot. Use: derating, overtemperature fault, Rs feed to the observer
  - v5 W4.2 (2026-12-25): R̂/ψ̂ estimator, one-node thermal Kalman and a linear current derating are wired into
    `pmsm,motor` (`CONFIG_PMSM_MOTOR_TEMP`). Still open:
    - Board NTC (PC4 / ADC1_IN2, needs the in2 remap; shares the pin with the user-USB VBUS sense): T_pcb is a
      DT constant (`board-temperature-millicelsius`) for the bridge drop
    - Dead-time residual grows with the PWM frequency: split sim at 72 kHz reads +1.9…2.1 K high at 300 rpm
      (LOG.md, "W4.2 integration"); the sims run 36 kHz
    - Heat of the excitation (sounds) in STOP is not fed to the thermal model
    - Speed-dependent iron/friction loss terms (p_w1, p_w2) not in the DT yet (0)
    - Rs feed to the observer, overtemperature fault (derating only reaches 0 A)
- Torque mode, Zephyr `sensor`-based encoder/Hall fallback (position control: done in v3, DESIGN.md)
- Regenerative braking / DC-bus over-voltage chopper control. Seen on the bench (2026-12-11, LOG.md, v4, "T4.2
  false events"): a hand swinging the rotor against the speed loop at its current limit pumped the bus to 27.3 V,
  then it fell below 20 V: under-voltage fault, demo stopped.

## Position control: beyond v3

- **Low-speed residual on the bench**: with the HF angle map and the detent feedforward 1 / 5 / 30 rpm give
  0.41 / 1.36 / 1.90° mech lag spread (was 1.97 / 3.07 / 3.41°; LOG.md, P4.4); with the whole-turn refined and the
  per-turn detent feedforward 0.41 / 0.70° at 1 / 5 rpm (2026-12-06; 30 rpm not re-measured). The estimate floor is ≈ 0.4–0.5°;
  the rest at 5–30 rpm is broadband loop error (periodic content ≈ 0.3°), most likely HF angle noise through the
  loop: see the next item
- **Why the bench tolerates far less speed-loop gain than the sim** (LOG.md, P4.2 inertia): the sim stays stable up to
  ≈ 150 Hz, the bench gets loud from ≈ 30 Hz with the measured inertia. Find the missing delay or noise in the sim
  (HF angle noise through the 1 ms speed difference, PLL dynamics, the current limit, the real current loop) so the
  sim predicts the bench before tuning further; then reconsider the default gains (now 25 / 20 Hz). Since
  2026-12-04 the speed feedback is low-passed (70 Hz) and the injection is 4.5 V, which cut the i_q noise at hold
  5× (LOG.md, hold hiss): retry higher speed bandwidths with them. Open: the 60–95 Hz hold oscillation seen with
  zero mean torque (frequency moves with the filter, so loop phase, not a fixed resonance; LOG.md, hold
  oscillation and notch). Since 2026-12-06 the bench board runs the speed loop on the
  speed observer (60 Hz poles, speed 28 Hz; LOG.md, speed loop on the observer). 30 Hz lags less (5 rpm 1.4 →
  1.1°) but hisses more in the position demo; hfi_bench and the demo disagree there, so the demo is the reference
- **Detent and HF angle correction commissioning in the device**: the values are DT properties now (LOG.md, P4.4),
  measured per unit on `samples/hfi_bench` with the encoder. Missing: identify on the device itself
  (`motor_identify_detent()` / shell, the library fits `foc_seq_fit_*` and `foc_seq_fit_*_mech` are there; the
  per-turn terms are placed on the device already, `motor_align_detent()`), persistence (settings), and the
  HF map without an encoder (it is a motor property: per type, not per unit? check on a second FIT1036).
  Re-identify after mechanical changes. Mind the IP rules (PLAN/DESIGN, v3)
- **Cross-saturation correction on the bench**: `hfi-cross-saturation-millidegrees-per-amp` (sim 9.25° el/A) is not
  validated on the bench (needs a load: errmap under constant torque)
- **Absolute position** (homing to an index, end stop or a sensor) and keeping the position across a stop (the rotor
  coasts while the PWM is off; a short HF hold instead of coasting, or flying restart)
- **Stall / lock-loss detection for the position loop**: a slip of the estimate by an electrical turn moves the
  position silently (LOG.md, P2.3); detect it from the EMF magnitude against ψ·|ω̂| or the HF response level

## Zero speed: beyond v2

- **Micro-motion estimation for motors without saliency** (extends backup B1, DESIGN.md v2): a deliberate
  small rotor oscillation, angle from the correlated motional EMF in the observer. Works on ironless/slotless motors
  where HFI cannot. Limits: stiction, stiff or clamped loads, buzz. IP: US10992245 (DESIGN.md, IP)
- **d-bias saturation boost for HFI**: add a constant +i_d while injecting to deepen the stator saturation, for motors
  where |k_s| is marginal (not needed on the FIT1036: k_s 22–36 %). FIT1036: L·i_max ≈ 0.63 mH · 2 A ≈ 1.3 mWb against ψ = 9.6 mWb (≈ 13 %), so expect a modest gain
  for extra copper loss; measure k_s vs i_d in Z1.2 before scheduling
- **Commissioning of the cross-saturation map**: identify θ_c(i_q) automatically (clamped rotor, encoder or
  HF-lock-vs-load sweep). v2 does not compensate: ≈ 9° el per A on the FIT1036, < 1 % torque at the current limit
- **Research: less audible HF injection at low speed** (Z5.3: the 10 kHz tone of the square wave was annoying at
  2 V and still a little at 1–1.5 V; above hfi-off the motor is silent). Options to evaluate:
  - **Higher PWM frequency**: first step done (LOG.md, PWM 36 kHz): 36 kHz → f_h = 18 kHz with the zero-latency ADC
    interrupt and an 80 % CPU budget, no code optimisation. Open: the bench (tone by ear, angle noise, `ps timing`
    `late` = 0, V_h ≈ 1.5–2 V, HF sweep for L_d/L_q at 18 kHz, STSPIN830 temperature). Proper fix to 40 kHz
    (f_h = 20 kHz, edge of hearing): the faster per-cycle code above, then max duty 900 ‰ and V_h × √2 against
    20 kHz for the same angle noise (Δi = V_h·T_s/L halves, twice the samples). More switching loss and dead-time
    distortion (≈ 250 ns per edge, 1 % of the period) either way
  - **Rejected: PWM at 2× with each FOC duty applied twice** (repetition counter): the tone is the injection sign
    flipping once per FOC cycle, not the carrier, so it stays at f_FOC/2; it only adds switching loss, dead-time
    distortion and a shorter sampling window. Injecting ±V_h in the two PWM periods of one FOC period does move the
    tone to f_PWM/2, but the HF response then needs a sample at every PWM peak (a light interrupt on the odd periods
    that stores the sample and writes the second duty): that is the decoupled design in the next item
  - **Injection every other period at higher PWM** or a sample-rate decoupled design, so the control ISR need not run
    at the injection rate
  - **Spread spectrum**: randomise the injection sign sequence (pseudo-random ±V_h, e.g. a PRBS, instead of strict
    alternation) or dither the PWM frequency, so the energy spreads over a band instead of one tone. The demodulation
    already uses s·Δi per period, so a known random sign sequence still works (the fundamental split by the
    two-sample mean needs care: pairs of equal sign do not cancel). Check IP (randomised HFI patents) first
  - **Lower V_h with more averaging** (lower PLL bandwidth at standstill), or adapting V_h to the need: full only
    during HF_LOCK/POLARITY and under load, less while holding at light load
  - Measure: sound level (phone app or microphone) and angle noise against the encoder per option, as in the Z5.3
    V_h table
- **Detent feedforward for the v1 (align-if) path**: v3 feeds the 2- and 4-per-period detent forward in the position
  loop (HFI motors). The v1 speed loop and its 2·f_e speed ripple would profit too, indexed by the observer angle
  above the handover speed; the per-turn lines (24, 48, …) need the mechanical frame, which v1 has no
  sweep for
- **Research (optional): self-calibration of the HFI angle error from the back-EMF angle** (v3: this error is
  ≈ 1.6° mech of the low-speed lag spread on the bench, the floor the position loop cannot remove). The HF saliency axis is
  not exactly on the magnet d axis: −5…+8° el against the encoder, repeatable per rotor position (LOG.md, Z1.2 HF
  response and Z5.1), k_s 22–36 % by position, and the polarity contrast varies too. Idea: above ω_2 the back-EMF
  observer gives the better angle; while running there (ideally in the blend region, where the injection is still on,
  or with the injection kept on for a calibration run), log ε_HF against the EMF angle and build a correction map
  θ_c(θ_e) (per electrical period, or per mechanical position if the error follows the slots/rotor, e.g. 24N22P
  harmonics) to subtract from the HFI angle at low speed. Questions: is the error a function of the electrical angle
  only, or of the mechanical position (then a mechanical index is needed, which sensorless does not have); does it
  depend on i_q (cross-saturation, the θ_c(i_q) item above) and on speed (eddy currents); how accurate is the EMF
  angle itself (observer lag, 6·f_e ripple, see BRINGUP stage 10); is it covered by any patent (search "saliency
  error compensation" / "HFI position error map"). Check against the AS5600 before trusting it
- **PWM-ripple impedance tracking** (US6552509, expired per Google Patents 2021; check legal status): angle from
  the winding impedance seen in the switching ripple, no injection, no noise. Needs ≥ 2 current samples per period
  (peak and valley), which the IHM16M1 low-side shunts and the C542's single ADC cannot give; a 2-ADC MCU (C562+) and
  in-line shunts or phase-voltage sensing would be required
- **Pulsed-off EMF measurement near zero speed** (also US6552509): briefly stop the PWM, read the induced voltage on the
  IHM16M1 BEMF dividers (PC0/PC3/PC5). Lowers the observer's minimum speed but gives nothing at true standstill
- **CPU note** for all of the above: the ISR with square-wave HFI is ≈ 2950 cycles (41 % at 20 kHz, ≈ 75 % at 36 kHz, 144 MHz), HFI
  itself ≈ 330 of them; EMF correlation would add a few hundred cycles; sinusoidal injection with heterodyne filters adds ~300–1500
  (5–15 %); the binding limits are current-sense resolution, ADC timing and audible noise, not the core
- **FTO candidates not yet in the IP table** (DESIGN.md): US11456687 and US11722082 (sensorless control by one-to-one
  assignment of admittance / flux linkage to rotor position; assignee not checked)

## Sounds
- **Equal loudness for every sound.** Done (2026-12-06, LOG.md, "Follow-up: sound axis"): sounds play 30° el off the
  estimated d axis (`motor_excite_start_at()`, `SOUND_AXIS_DEG_DEFAULT`, picked by ear), and motor_demo runs the motor
  briefly (start, hold, stop, ≈ 170 ms) at power-up and after a fault so that axis is known. Left: a bench check
  that the first sound after a reset is as loud as the ones after a switch.

## Fixed point: beyond v6

- **Cortex-M0/M0+ (no 64-bit multiply, no `SMULL`):** a Q15 data variant of the fixed core (16 × 16 → 32
  products), maybe back-EMF only (no HFI: its sample differences need more than 15 bits). v6 targets the
  Cortex-M33 without FPU (PLAN v6, "Target").
- **Board timing of the fixed core per function** (observer ≈ 530, three PIs ≈ 360 instructions per cycle,
  qemu): 64-bit variable shifts in `foc_q_gmul` dominate; a fixed shift per gain (chosen at init) would remove
  them.

## Split cycle: beyond v7

- Excitation (`motor_excite_*`) in the split cycle: with the window callback its current loop runs once per window
  and its duty applies a window later (more peaking at 2 kHz); gains and delay for T_c, if sounds need it
  (REVIEW_GUIDE R-29)
- Fixed core at odd N: N = 3 misses the speed target in `test_reversal_and_blend` (tests/sim); not a reference
  configuration, no scenario (LOG.md, v7 "S3 Sim and motor glue")
- The split scenarios fail in `sim_hot_motor` (v5 W2.2, `tests/sim/src/test_hot_motor.c`): `test_if_handover` and
  `test_schedule_under_load` at N = 2 (`pmsm.sim.split`, `.split.sanitize`), plus `test_emf_angle` at N = 3
  (`pmsm.sim.split3`). Found 2026-12-24 with W3.1; `split3` fails the same on the commit before it, so from the
  rebase of v5 onto v7: the W2.2 tests never ran split. Check whether the limits or the split cycle are at fault. The
  split scenarios also run close to their 900 s timeout (≈ 800 s each at `-j 8`; killed when the machine is loaded)
- Lower the HF noise of the split: v_h scaled with N, or a demodulation that weighs the window's differences by
  their noise (√3 at N = 2 today)
- Slow path in the ADC interrupt's place on MCUs where a spare vector is scarce (e.g. a PendSV-like scheme or the
  timer's own interrupt), and a deferred callback for the sim's timer mode at a lower priority than the cycles
- Make the split (36 / 18 kHz, `nucleo_c542rc_fixed_split.overlay`) the default fixed nucleo overlay in place of the
  unsplit 20 kHz `nucleo_c542rc_fixed.overlay` (bench confirmed, v7; user's call)

## Hardware
- **Housing touch, real implementation** (PLAN.md v4, user 2026-12-08): the demo prototype has R_m 22 kΩ since
  2026-12-08 (it removed the dependence of the pump output on the motor current and the rotor angle, LOG.md v4,
  "R_m 22 kΩ fitted"); a product needs it pulse-rated, the tap capacitor rated ≥ 2 kV, a ≤ 15 pF ≈ 6 V
  bidirectional ESD diode at the pump input and no TVS on the housing. The ESD diode's capacitance changes the
  level: record the thresholds again.
- **Housing touch with a loaded housing: four wires through one core** (user 2026-12-08; **the only valid
  alternative to circuit B**, estimates, nothing built; LOG.md, v4, "Loaded housing: four wires through one core";
  PLAN.md T6). For when the housing's common-mode voltage must come down (EMC). The housing is loaded with a C0G
  capacitor C_g to board GND through a return wire that runs with the three motor leads, and all four wires pass
  through one small core with a ≈ 20-turn sense winding. The load current goes out on the leads and back on the
  return wire and cancels in the core; left is what returns outside the cable: the touch (body → earth → board GND)
  and the housing's stray capacitance. Loading costs signal amplitude (the touch charge is housing swing × body
  capacitance) but no longer contrast: a tap adds 36 pF to a baseline of ≤ ≈ 26 pF instead of changing a large
  reading by a few percent. Estimates at 24 V per V_bus swing: C_g 1 nF (housing 7.3 Vpp) tap ≈ 260 pC, grip
  ≈ 840 pC; 4.7 nF (2.1 Vpp) tap ≈ 75 pC, grip ≈ 255 pC. Needs: an amplifier on the sense winding (too little
  charge for the diode pump), cancellation of the ≈ 10.8 nC load charge to well below 1 % (wire position in the
  core), the same AC earth path as B, every other GND lead from the motor through the core too (bench: the AS5600
  board), and a patent check for this variant. A solid bond (no C_g) leaves no housing voltage and no touch.
- **Not ideal: housing touch with a resistor from the housing to GND** (idea, user 2026-12-08; estimates, not measured):
  modelled in LOG.md, v4, "Grounding the housing" (a capacitor to GND is the cleaner trade).
  ≥ ≈ 1 MΩ changes nothing (R·C ≫ PWM period; 220 kΩ already moves the reading 2.7 % with the motor voltage), defines the DC level and replaces the 10 MΩ bleeder: a sensible
  default footprint. Lowering it for EMC works only in part: at 1–50 kΩ the housing decays between the three leg
  edges, so the pump output depends on their spacing, i.e. on the motor voltage (≈ 5 % estimated, the size of a
  touch); below a few hundred ohms the spike height is set by R and the edge rate and a touch is invisible. Every
  edge moves the same charge (C_wh · V_bus / 3 ≈ 3.6 nC) through R touched or not: only the spike height carries the
  touch. If the housing must be grounded solidly: a separate insulated electrode, or own excitation. Also not ideal
  (same reason: the touch is in parallel with the load, so every dB off the housing voltage is a dB off the touch):
  a capacitor to GND read at the housing, an op amp holding the housing at virtual ground (transimpedance), and a
  current transformer around the three motor leads only. Use the four-wire core above instead.
- **Housing touch with a second hand on a pad (circuit A)** (PLAN.md v4, "Not chosen"): the body closes the loop
  from the housing to a pad on the board, so the reading starts at zero and needs no earth; costs a second hand and
  leaks through the feet once the board is earthed (which B needs). For a device used on a battery without earth.
- **Housing touch with own excitation** (PLAN.md v4, "Not chosen"): a timer pin drives the housing or an electrode
  and the read-out locks in at that frequency. Independent of V_bus, the duty and whether the bridge switches (B is
  blind with the bridge off), but competes with ≈ 20 V edges through 450 pF. Patent search first (IP rule).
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
- Non-ideal inverter in sim: dead time and a constant bridge resistance are modelled since v5; still missing: different
  high-side and low-side resistance (shunt only in the low side)
- Userspace access to the power-stage API (syscalls); v1 calls it from the kernel only (ISR + motor thread)
