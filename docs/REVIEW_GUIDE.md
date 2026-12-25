# Review guide

A guided walk through the whole code base for a human reviewer who has not seen it before. Almost none of the code
has had a human review yet; the goal is to confirm that it does what the product needs, to find bugs, and to
decide what to change, drop or make optional (for example for smaller MCUs).

The guide goes **bottom-up**: conventions first, then the maths building blocks, then the per-cycle controller and
the sequencer that combine them, then the Zephyr layers, the drivers, the tests and the samples. Each step builds
on the one before. Every step lists what to read, what the code must do, the questions to answer, and the review
points already found (**R-nn**, collected in [the table at the end](#review-points)).

Plan about 3–4 working days for a careful pass of the library (steps 0–10) and 1–2 more for the samples and tests.

## How to use it

1. Read [Orientation](#step-0-orientation) once, even if you skip ahead.
2. Before each step, open the files it names side by side with this guide. Read the header (`include/pmsm/*.h`)
   first: the Doxygen comment states the contract, the `.c` file must keep it.
3. For each "Check" question, write down your answer. "I don't know" is a valid answer and a finding: the code or
   its docs should make it obvious.
4. Record decisions in the [review points table](#review-points) (Status: accept / fix / backlog / drop) and add
   your own points as R-24, R-25, … Fixes go into code; deferred items into [FEATURES.md](FEATURES.md).
5. The [requirements check](#requirements-check) at the end asks whether the features match what you need. Fill it
   in first if you already know your product; it tells you which steps deserve the most time.

Severity tags used below: **safety** (could damage hardware or hurt someone), **bug** (wrong behaviour),
**timing** (real-time budget), **design** (a decision to confirm), **api** (interface consistency), **test**
(coverage gap), **footprint** (RAM, flash, CPU), **doc**.

## Step 0: Orientation

Read: [README.md](../README.md), the diagrams in [THEORY.md](THEORY.md) (Control loop, Signal flow, Startup and
faults), and the decision tables in [DESIGN.md](DESIGN.md) (v1, v2, v3 and "After v3").

### What the system does

It spins a three-phase permanent-magnet motor smoothly and quietly by controlling the current vector, without a
position sensor. Three nested loops run in two contexts:

```
                 motor thread, 1 kHz                         PWM interrupt, 20–36 kHz
position ref ─► position loop ─► speed PI ─► i_q ref ─► current PIs (d, q) ─► SVPWM ─► bridge ─► motor
                       ▲               ▲                     ▲                                   │
                       └── angle, speed estimates ◄── observer + PLL / HF injection ◄── phase currents
```

- **Interrupt (every PWM period)**: sample three phase currents and the bus voltage, check faults, estimate the
  rotor angle, run the current loop, write the next duties. `lib/foc/cycle.c`.
- **Thread (every 1 ms)**: the start sequence, speed and position loops, motion profile, feedforwards.
  `lib/foc/seq.c`.
- The two exchange one command struct and one status struct through lock-free double buffers.
  `subsys/motor/motor.c`.
- Only the power-stage driver (PWM timer + ADC) is MCU-specific. `drivers/power_stage/`.

### Glossary

| Term | Meaning |
|---|---|
| PMSM | Permanent-magnet synchronous motor (here: the FIT1036 gimbal motor, 11 pole pairs) |
| FOC | Field-oriented control: control the current in a frame that turns with the rotor |
| α/β, d/q | Stationary two-axis frame (Clarke transform of the three phases); rotor frame (Park transform): d along the magnet, q across it (q current makes torque) |
| Electrical angle θ | Rotor angle × pole pairs; all core angles are electrical radians |
| SVPWM | Space-vector PWM: three duties from a voltage vector, with a common-mode offset for more voltage |
| PI, anti-windup | Proportional-integral controller; the integrator stops at the output limit |
| Back-EMF | Voltage the turning magnet induces (∝ speed); the observer estimates it, the PLL extracts angle and speed from it |
| Luenberger observer | A model of the motor run in parallel, corrected by the measured current |
| PLL | Phase-locked loop: a virtual rotor steered until it matches the estimated angle |
| Align + I/f | Start without an angle estimate: pull the rotor to a known angle, then drive a current vector open loop up to the speed where the back-EMF is usable (`zero-speed = "align-if"`) |
| HFI | High-frequency injection: a small ±V square wave along the estimated d axis; the current response reveals the angle at any speed, also 0 (`zero-speed = "hfi"`) |
| Saliency k_s | Difference of the d and q inductances that HFI needs: (L_q − L_d)/(L_q + L_d) |
| Polarity test | HFI finds the magnet axis up to 180°; a d-current bias tells north from south |
| Detent / cogging | Torque with zero current from the magnets and the slots; repeats with the angle; compensated by a feedforward |
| Duty delay | A duty written in period k acts in period k+1; the controller compensates for it |
| ZLI | Zero-latency interrupt (Cortex-M BASEPRI): the ADC interrupt pre-empts the kernel; it must not use kernel services |
| native_sim | Zephyr's host build; the tests run the real controller against a simulated motor |

### Map of the code

| Area | Files | Lines | Review priority |
|---|---|---|---|
| Math core API | `include/pmsm/foc.h` | 1700 | High: the contracts |
| Math core | `lib/foc/*.c` | 1950 | **Highest**: runs the motor |
| Motor device | `include/pmsm/motor.h`, `subsys/motor/motor.c`, `motor_shell.c` | 1930 | **Highest**: concurrency, API |
| Power-stage class | `include/pmsm/power_stage*.h`, `drivers/power_stage/*.c` | 1810 | High (STM32 driver: hardware safety) |
| Devicetree, Kconfig, build | `dts/`, `Kconfig`, `*/Kconfig`, `CMakeLists.txt`, `zephyr/module.yml` | 900 | Medium |
| Motor parameters | `include/pmsm/motors/fit1036.h`, `dts/common/pmsm/fit1036.dtsi` | 220 | Medium |
| Plant model (sim only) | `include/pmsm/plant.h`, `lib/plant/plant.c` | 540 | Medium: the tests trust it |
| Tests | `tests/` | ≈ 9000 | Medium: what they prove |
| Samples | `samples/` | ≈ 6000 | Low–medium (demo and bench code) |
| Scripts | `scripts/` | ≈ 1200 | Low |

## Step 1: Conventions and numerics

Read: the top comment of [foc.h](../include/pmsm/foc.h) ("Conventions", "Non-finite values"), the helpers
`foc_clampf`, `foc_sanitizef`, `foc_wrap_pi`, `foc_pos_*`, `foc_sincos`; [lib/foc/transforms.c](../lib/foc/transforms.c);
skim [tests/lib/foc/src/test_nonfinite.c](../tests/lib/foc/src/test_nonfinite.c) and
[CONTRIBUTING.md](CONTRIBUTING.md#code-conventions).

It must: use amplitude-invariant Clarke, d at θ, q leading by 90°, SI units, electrical radians; never return NaN
or Inf from anything that keeps state, sets limits or produces duties; let the linear transforms propagate NaN so
the fault checks trip on a broken measurement.

Check:
- Is the non-finite policy what you want? (A NaN current trips over-current; a NaN in a setting turns a feature off
  rather than failing loudly.)
- `foc_sincos`: range reduction plus Taylor polynomials, error < 1e-6 up to |x| ≤ 3000; beyond that it returns
  sin 0 / cos 1. Callers only pass wrapped angles — confirm for each call site in steps 2–6.
- `struct foc_pos` (turns + angle) keeps large positions out of a single float. Check `foc_pos_add`'s clamp
  (`FOC_POS_ADD_MAX`) against the largest step anybody passes.
- `FOC_INLINE` forces inlining in the hot path; that is a code-size trade (step 11).

## Step 2: Modulation, PI, gains, current loop

Read: `foc_svpwm*`, `foc_pi_*`, `foc_gains_*`, `struct foc_current` in foc.h; [svpwm.c](../lib/foc/svpwm.c),
[pi.c](../lib/foc/pi.c), [gains.c](../lib/foc/gains.c), [foc.c](../lib/foc/foc.c); THEORY.md "Gains", "Timing".

It must: limit the voltage vector to the circle SVPWM can produce linearly, with d priority; clamp duties to
[1 − max_duty, max_duty] so the low-side shunts always get a sampling window; give each PI clamping anti-windup that
sees the real (shrinking) limit; place the current-loop zero on the motor's R/L pole; advance the inverse-Park angle
by 1.5 periods for the duty delay.

Check:
- Anti-windup in `foc_pi_step`: the two `fminf`/`fmaxf` lines are the whole algorithm — convince yourself the
  integrator never moves away from a limit it already exceeds, and that a limit that shrank is applied at once.
- No decoupling feedforward (ωL·i cross terms, back-EMF) in the current loop: the PI treats them as disturbances.
  At high speed this costs current-loop accuracy; acceptable for your speed range?
- Gains: current Kp = L·ω_c, Ki = R·ω_c; speed Kp = J·ω_c/K_t, zero at ω_c/4; PLL critically damped. Rule of thumb
  checks are in THEORY.md "Gains" — they are not enforced in code or at build time.

## Step 3: Estimation at speed: observer and PLL

Read: `struct foc_duty_hist`, `struct foc_obs`, `struct foc_pll` and their functions in foc.h;
[observer.c](../lib/foc/observer.c), [pll.c](../lib/foc/pll.c); THEORY.md "Observer".

It must: predict the current over one period with the exact zero-order-hold model using the voltage actually
applied (duty history), correct current and back-EMF with the prediction error, place both error poles at the
configured bandwidth; turn the back-EMF into angle and speed with a normalised PLL plus a frequency aid; stay finite.

Check:
- The pole placement formulas in `foc_obs_init` (g_i, g_e) against the characteristic polynomial in the header.
- `emf_error()` takes the direction from the PI integrator, not from ω̂ (to avoid a period-2 lock). Agree?
- `foc_pll_step_err` and `_mix` take the external (HF) error modulo π. Is the wrap `0.5·wrap(2·wrap(Δ))` right at
  the ±π/2 boundary?
- The observer uses one inductance (`ls`) and treats the motor as round; with a strongly salient motor at speed this
  biases the angle (THEORY.md: ±30 % L error ≈ 11 mrad). Matters for your motor?

## Step 4: Zero speed: square-wave HF injection

Read: `struct foc_hfi` and the inline `foc_hfi_split/error/inject/applied/axis` in foc.h, [hfi.c](../lib/foc/hfi.c);
THEORY.md "Zero speed: HF injection"; DESIGN.md v2 decisions and the IP table.

It must: alternate ±V_h every period along the injection axis; split each sample pair into fundamental (mean) and
HF response (sign-weighted difference) using the injection that was really applied (history, same delay as the
duties); demodulate in the axis of that period; return ε ≈ angle error with slope 1, independent of V_h and V_bus;
reject weak responses.

Check:
- The pairing of samples with injection signs over the one-period delay (draw two periods, see
  `docs/img/hfi-timing.svg`).
- IP: pulsating along d̂ only, no rotating or stepped stationary-frame vectors, one-sided polarity test. These rules
  are binding (DESIGN.md, "IP / patents") — confirm nothing in the code violates them.
- R-11.

## Step 5: The per-cycle controller

Read: `enum foc_state`, fault bits, `struct foc_cmd`, `struct foc_status`, `struct foc_cycle_cfg` and the
`struct foc_cycle` comment in foc.h; [cycle.c](../lib/foc/cycle.c) top to bottom (550 lines). THEORY.md "Startup
and faults", "Start, blend and fade".

It must: follow the commanded state with the rules in the header (leaving STOP resets everything; faults latch
until STOP; handover rotates the integrators); check over-current, over/under-voltage and the external trip every
active cycle on the raw samples, NaN-aware, and return zero voltage in the same cycle; run observer, PLL (forced,
EMF, HF or a blend), speed average, turn counter, injection schedule and current loop; never block.

Check:
- `transition()` and `foc_cycle_step()`: every path from every state, especially FAULT ↔ STOP and a STOP command
  while a fault is pending. A fault while off is dropped ("nothing to protect") — agree?
- `check()`: only the three phase currents and V_bus. No over-temperature, no current derivative, no stall check
  (R-02).
- `push_angle()` and `foc_speed_step()` (`speed.c`, thread): the ISR writes θ̂ − th_rot into a 256-entry ring and
  publishes the count with a release store; the thread reads lock-free and retries if the writer came within 14
  entries of what it read. Check the margin (`FOC_SPEED_RING` − `FOC_OMEGA_AVG_MAX` − 2) against the longest
  thread delay: 14 cycles at 20 kHz is 0.7 ms, after 4 failed tries the step keeps the last value. The window is
  capped at 240 cycles (6.4 ms at 36 kHz).
- `foc_q_gmul_sh_()` (`foc_fixed.h`): the sh 31..62 path drops saturation (|m| < 2³¹ bounds the result) and
  rounds on the high word; other shifts call the general path out of line. Per-cycle sites with gains ≥ 1/8 use
  `foc_q_gmul_big()`. `test_gmul_exact` compares all shifts 1..63 with the reference.
- `hfi_schedule()`: injection and weight rise at once, fall at the fade rate; schedule speed min(|ω_f|, |e|/ψ).
- `count_turns()`: valid while |ω|·T_s < π. With w_max = 2 × max speed (motor.c, `W_MAX_ELEC`) that holds by a
  wide margin — check for your top speed and PWM.
- `hfi_corr()`: table interpolation of the HF angle map; the correction is limited to ±30° el.

Split cycle (v7, the end of cycle.c, built with `CONFIG_PMSM_FOC_SPLIT`; THEORY.md "Split cycle"). Window callback
(the default): `foc_cycle_win()` must keep `foc_cycle_step()` bit for bit (N = 1), trip `FOC_FAULT_CFG` when `n` is
not the configured divider, check the currents of all N samples (NaN-aware) and the bus of the last, and run the
same helpers as `foc_cycle_step()` (`enter()`, `window()`, `slow_body()`). Check `tag_win()`: the driver writes
pair Q_(w−2) in periods 0..n−2 of window w and Q_(w−1) in its last; sample k shows the write `delay` + 1 periods
before it; with N odd the set parity runs across windows (`set0`). Deferred scheme (`FOC_NO_DEFERRED` unset, only
with `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` or without a `pmsm,motor`): in `foc_cycle_fast()` switch off in the period of a fault, write A and B in
turn, take a pair only at a window's end, count it late when it does not answer the previous window, latch faults
until a pair has seen them; in `foc_cycle_slow()` run the same helpers as `foc_cycle_step()` (`enter()`,
`measure()`, `track_hfi()`, `track_emf()`) on the window. Check:
- The tags: each sample carries the pair/set/on of the write that drove its period (`wr[]`, `delay` + 1 back).
  `window()` looks pairs up in `pm[]` (`FOC_PAIR_HIST` = 4): a tag older than that is treated as outputs off.
- `window()`: per-period HF difference with the sign of its own pair, demodulated in that pair's axis; sums, not
  means. The fundamental (last sample, or the mean of the last two while injecting) and the observer voltage
  (mean duty minus mean injection). R-27.
- Ack: `trip_win` and `pair.win`. A fault in the last period of a window: is it reported in that window and
  acknowledged only by its answer? (`tests/lib/foc/src/test_split.c`, `test_fault_latch`.)
- Fixed core: the same in integers; `duty_mean()` (gain 1/N), negation with `foc_q_sub(0, x)`.

## Step 6: The sequencer (start, speed, position, feedforwards)

Read: `struct foc_seq_cfg` (all its groups), `enum foc_seq_mode`, `struct foc_seq` and the `foc_seq_*` functions in
foc.h; [seq.c](../lib/foc/seq.c) (850 lines). THEORY.md "Startup and faults", "Position control"; DESIGN.md v3 and
"After v3".

This is the largest and newest part; split it:

1. **Start sequences**: `foc_seq_step()` STOP → ALIGN → IF → RUN (align-if) and STOP → HF_LOCK → POLARITY → RUN
   (hfi); `polarity_step()` with its window timeline. Check the decision rule and the 1 % contrast threshold.
2. **Speed loop (v1/v2)**: the RUN branch without a position loop. See R-09: for hfi motors this path is
   effectively unused.
3. **Position loop**: `run_position()`: profile (`profile()`, discrete braking curve), square-root position
   controller, speed-mode drag (`lag`), acceleration feedforward, speed PI on the angle difference or the observer.
   Check the origin handling at RUN entry and that a new target applies bumplessly.
4. **Torque mode**: `run_current()`: what tracks the rotor so the return to speed/position mode is bumpless; the
   cut above w_max.
5. **Speed observer**: `obs_gains()`, `observe()`: three-pole placement; gains in the comment are from a symbolic
   derivation (LOG.md, knob wall) — re-derive or test.
6. **Detent feedforward**: `harm_faded()`, `detent_eval()`; identification `foc_seq_fit_*`; per-turn frame
   `mech_off`, `mech_track()`, alignment `foc_seq_mech_align_*` / `align_add()` (correlation over pole-pair
   candidates). Check R-21.

Check:
- No following-error limit in position mode, by design (user decision, DESIGN.md v3) — R-01.
- `foc_seq_set_gains()` with `bw_pos_hz = 0` switches the position loop off at run time (R-09).
- `foc_seq_mech_align_stop()`: correlation without means; the `-2` sentinel; what happens with very few samples.
- Every setter clamps or drops non-finite input (test_nonfinite covers them; verify the list is complete).

## Step 7: Harmonics and fits

Read: `struct foc_harm`, `struct foc_harm_fit` in foc.h, [harm.c](../lib/foc/harm.c) (70 lines).

Check: the Fourier coefficients are exact only over whole periods sampled evenly; identification runs must respect
that (bench procedure). R-10 (float accumulation).

Resistance estimator (v5, W3.2): `struct foc_resist` in foc.h, [resist.c](../lib/foc/resist.c). Check: the flux
term uses θ₀ and θ₀ + ω̂·T_s (not the noisy next PLL angle), the projection the mid angle; the bridge model's
voltage is added (it is what the bridge does not deliver, negative along i); the random walk runs on every closed
block, gated or not; `bound()` keeps P positive semi-definite (|p_rp| ≤ √(p_rr·p_pp)) and the state in its span.
Open point: the block noise is the spread of z over the count, which counts the HF's alternating errors as noise
(conservative, slower; in the self-heating sim the block measurements scatter 0.34 of their stated σ). `block_meas()`:
the block's own R measurement from the prior and posterior marginal of R (gain k ≥ 1e-4, else none). Tests:
[test_resist.c](../tests/sim/src/test_resist.c) on the closed-loop drive.

Thermal model (v5, W3.3): `struct foc_thermal` in foc.h, [thermal.c](../lib/foc/thermal.c). Check: the prediction
is exact for P held over the step (F = [a, 1 − a; 0, 1], a = e^(−dt/τ)); the loss uses R at T̂_w; the start
covariance is fully correlated (soaked); the update order in `foc_thermal_update()` uses the old p_wa / p_ww; a NaN
current heats like the largest (safe side for a limit). Feed `r_meas`, never `foc_resist.r` (correlated, lags).
Tests: [test_thermal.c](../tests/sim/src/test_thermal.c) (synthetic), `test_self_heat` in test_resist.c.

Fixed-core estimators (v5, W3.5): [bridge.c](../lib/foc_fixed/bridge.c), [resist.c](../lib/foc_fixed/resist.c),
[thermal.c](../lib/foc_fixed/thermal.c), the float files' structure. Check: times inside the bridge model are
fractions of the period and the flux enters as ts / L (init rejects ts / L > 4); every variance product goes
through `foc_i64_muldiv()` (Q56 × Q28 needs 128 bits); int64 sums that can meet a saturated term use
`foc_i64_add_sat()`; the block spread is kept relative to the block's first value and its squares clamped to
±0.5 pu and shifted by 10, so 1e5 periods stay inside int64; products use an exact `m28()`, not `foc_q_mul()`
(24-bit under `FOC_Q_FAST`). Tests run through the SI adapter [est.h](../tests/sim/src/est.h) on both cores.

Bridge model (v5, W3.1): `struct foc_bridge` in foc.h, [bridge.c](../lib/foc/bridge.c). Check: the edge rules
match `step_switched()` in [plant.c](../lib/plant/plant.c) (rise at (1 − d)/2, delays ½(1 ± g)·t_d, the eaten pulse);
`walk()` resolves the edges in time order and the not-yet-resolved ones read as "never"; `axis_vf()`'s denominator
stays positive because init requires R·T_s < min(L)/2. Tests: [test_bridge.c](../tests/sim/src/test_bridge.c)
against the plant, per period and per 2 ms block.

## Step 8: The motor device

Read: [motor.h](../include/pmsm/motor.h) completely, then [motor.c](../subsys/motor/motor.c):
the double buffers (`cmd_publish`, `status_read`), `on_sample()` (interrupt), `excite_step()`, `motor_thread()`,
`motor_init()`; then [motor_float.c](../subsys/motor/motor_float.c) (the numeric part behind
[motor_num.h](../subsys/motor/motor_num.h), v6: the API functions, the devicetree macros and `BUILD_ASSERT`s at the
end; `motor_fixed.c` is its fixed-point twin, step 11b).
[motor_shell.c](../subsys/motor/motor_shell.c); [pmsm,motor.yaml](../dts/bindings/motor/pmsm,motor.yaml);
[subsys/motor/Kconfig](../subsys/motor/Kconfig). API.md, "Execution contexts".

It must: run `foc_cycle_step` in the power-stage callback with no kernel calls; run `foc_seq_step` once per period
(catching up after a late wake-up); exchange cmd/status without locks in the interrupt and without torn reads;
serialise API callers with a mutex; switch the bridge on and off from the interrupt following the state; report
faults; convert every devicetree property once at build time.

Check:
- The double-buffer protocol (comment at the top of motor.c): single writer each, single core. Convince yourself
  the reader's retry condition is sufficient. R-19.
- `on_sample()`: the order — break flag → `foc_cycle_step` → publish status → trace → bridge on/off. What happens
  in the cycle where the break fires, and in the one where `power_stage_enable` fails?
- Error codes of every API function against motor.h. R-04, R-17.
- `motor_align_detent()`: R-05. `motor_start()` holding the mutex across the offset calibration: R-06.
- Excitation: `ex_*` fields written by the thread while `ex_on` is 0, used by the interrupt while 1 — is the
  ordering guaranteed (atomics are sequentially consistent in Zephyr)? The rotor-still heuristic (`still_track`).
- Devicetree conversion macros (`HARM_AT`, `HFI_MAP`, `POS_BW_HZ`, `IS_HFI`) and the build checks: is every
  dangerous combination rejected at build time? What is not checked: gains vs PWM frequency (current bandwidth ≤
  f_PWM/20), speed bandwidth vs current bandwidth, injection voltage vs bus at run time.
- Shell: argument ranges, integer-only input (rpm, degrees), the default device.
- Split cycle (v7, `MOTOR_SPLIT`), window callback: `on_window()` (one step per window, pair to
  `power_stage_set_pair()`, status, trace; the excitation's pair while off). Deferred scheme
  (`CONFIG_PMSM_MOTOR_SPLIT_DEFERRED`): `on_sample_fast()` (fast path, publishes the window, pends), `on_deferred()`
  (slow path: window read with retry, status and pair published, trace). The slow interrupt writes the status
  and the pair, the fast one the window: one writer each. The excitation stays in the fast path at the PWM rate.

## Step 9: Power stage: class, STM32 driver, sim driver

Read: [power_stage.h](../include/pmsm/power_stage.h) (the timing contract),
[power_stage_stm32.h](../include/pmsm/power_stage_stm32.h), then
[power_stage_stm32.c](../drivers/power_stage/power_stage_stm32.c) with its binding
[pmsm,stm32-power-stage.yaml](../dts/bindings/power-stage/pmsm,stm32-power-stage.yaml) and
[HARDWARE.md](HARDWARE.md) (pin map, sense chain); [power_stage_sim.c](../drivers/power_stage/power_stage_sim.c) and
[power_stage_sim.h](../include/pmsm/power_stage_sim.h). Kconfig: `drivers/power_stage/Kconfig`. DESIGN.md
"Power-stage API". BRINGUP.md stages 2–6 and 9 show how it was verified on the bench.

It must (STM32): run TIM1 centre-aligned with the update event at the counter peak (checked at init), trigger the
ADC injected sequence from CH4/TRGO2 before the peak, reconstruct the phase with the shortest low-side window,
call the callback once per period, report the hardware break once and refuse to re-enable while it is active,
start with the bridge off, keep data shared with a zero-latency interrupt consistent by masking its NVIC line.

Check:
- Safety: what state are the outputs in during init, after a reset, after a break, during the offset calibration?
  The STSPIN830's own protection (3 A) and the BKIN path are the only hardware protection.
- `init_timer()`: prescaler/ARR split, the RCR trick for updates at the peak (`check_update_at_peak`).
- `ps_stm32_adc_isr()`: the current sign and scaling, `shortest_window()` (which phase is dropped), calibration
  sampling.
- ZLI rules: R-07. Code placement: R-12. Channel range: R-08.
- `power_stage_stm32_read_aux()`: a regular conversion interleaved with the injected sequence (RM0522 behaviour).
- Sim driver: timer batches (200 cycles per 10 ms tick on native_sim), spinlock, injected offsets, noise model.
- Deferred callback (v7): `ps_stm32_def_isr()` / `ps_stm32_pend_deferred()` and `DEF_ISR_DEFINE`: the vector from
  `interrupts`, the priority check against the ADC's, `register_deferred` masking both lines. Sim: run after the
  per-cycle callback, `def_due` for the delay hook. R-28.

## Step 10: Plant model and tests — what is actually proven

Read: [plant.h](../include/pmsm/plant.h) and [plant.c](../lib/plant/plant.c) (THEORY.md "Motor model");
[tests/sim/src/drive.c](../tests/sim/src/drive.c) (the whole drive in a plain loop); then skim each test file's
suite and test names. CONTRIBUTING.md, "Tests".

Check:
- The plant is the reference the controller is tested against. Does it model what matters for you (saliency and
  saturation yes; dead time, bridge resistance and winding temperature optional, off by default; unequal high-side and
  low-side resistance, ADC sampling skew between phases no)? See FEATURES.md
  "Non-ideal inverter in sim".
- For each requirement you care about, find the test that proves it (or note the gap): start from standstill,
  load steps, faults, reversal through zero, position accuracy, snap-back after a hand push, NaN robustness.
- Tests use FIT1036 numbers; a different motor class (high speed, low inductance) is not covered.
- R-13 (gaps): the sound synth and the demo I/O have no automated tests (the demo logic has: `tests/demos`); the STM32 driver is build-only.

## Step 11: Samples

Read the READMEs first, then the code. Lower priority unless you ship them.

| Sample | Read | Notes |
|---|---|---|
| [motor_basic](../samples/motor_basic/README.rst) | `src/main.c`, `src/sim_shell.c`, both overlays | The reference integration; the nucleo overlay is the tuned bench setup |
| [motor_demo](../samples/motor_demo/README.rst) | `src/demos.h` (constants and their bench reasons), `src/demos.c` (plain C logic, integers in both builds, tested in `tests/demos`), `src/main.c` (I/O, switching, sounds, shell), `src/touch.c` (double tap on the housing, tested in `tests/touch`) | R-15: touch rules tuned on one person's recordings |
| [common/sound](../samples/common/sound/) | `sound.h`, `sound.c` | Runs in the PWM interrupt as the excitation source: check its per-cycle cost |
| [hfi_bench](../samples/hfi_bench/README.rst) | `src/zs.c` (largest file, 2000 lines), `src/enc.c`, `src/hfi.c`, `src/drive.c` | Bench only, uses the core directly; R-14 |
| [power_stage_pwm](../samples/power_stage_pwm/README.rst) | `src/main.c` | Scope check, no motor |

## Step 11b: The fixed-point core (v6)

Read: the top of [foc_fixed.h](../include/pmsm/foc_fixed.h) (numbers, saturation), its Q primitives and
`foc_q_sincos`; [scale.h](../include/pmsm/scale.h) (bases from the devicetree, `BUILD_ASSERT`s);
[lib/foc_fixed/](../lib/foc_fixed/) side by side with `lib/foc/` (same files and function names);
[motor_fixed.c](../subsys/motor/motor_fixed.c) (DT → per unit, API milli-SI ↔ per unit) next to `motor_float.c`;
[tests/lib/foc/include/](../tests/lib/foc/include/) (one adapter header per core),
[test_extreme.c](../tests/lib/foc_fixed/src/test_extreme.c), [drive_fixed.c](../tests/sim/src/drive_fixed.c).
INTEGRATION.md §8 (scale guide), API.md "Fixed-point math core", PLAN.md v6 decisions.

It must: compute the same control law as the float core in per-unit Q3.28 with saturation instead of overflow
(no UB: the sanitize scenarios run it under UBSan); derive every scale at compile time from the devicetree and
refuse a motor that does not fit; keep `motor.h` identical apart from `motor_value`; link no soft-float routine
(`nm` on the nucleo `CONFIG_FPU=n` build).

Check:
- Every arithmetic helper saturates (symmetric, ±FOC_Q_MAX): the reason for the 1.42 × code and part of the
  1.63 × interrupt time. Where can a sum provably not overflow, so a plain add would do? R-24.
- Gains as mantissa + shift (`struct foc_q_gain`): built once from integer ratios; a gain that does not fit
  becomes 0 (feature off) instead of failing. Is "off" acceptable for each gain? R-25.
- 64-bit divisions only at init and in the 1 kHz step (`fill_status` while a polarity window is open is the one
  in the cycle's call graph). Confirm with the disassembly.
- Tolerances that differ between the cores: LOG.md, v6 F3.2–F8.2 tables. Each has a quantisation reason.
- `motor_fixed.c` conversions: rounding and saturation of mrad, mrad/s, µNm at the API edge; torque via
  `psi_uwb` and `pole_pairs`.

## Step 12: Build, configuration and tooling

Read: [Kconfig](../Kconfig), [subsys/motor/Kconfig](../subsys/motor/Kconfig),
[drivers/power_stage/Kconfig](../drivers/power_stage/Kconfig), [CMakeLists.txt](../CMakeLists.txt),
[lib/foc/CMakeLists.txt](../lib/foc/CMakeLists.txt) (`CONFIG_PMSM_RAM_TEXT` relocation list),
[zephyr/module.yml](../zephyr/module.yml), [west.yml](../west.yml), [scripts/lint.sh](../scripts/lint.sh).

Check: defaults (shell on with `SHELL`, ZLI on, RAM_TEXT on with STM32), what `select`s pull in (FPU, FPU_SHARING,
LL drivers), R-16, and that the relocation list matches the files the interrupt actually calls.

## Cross-cutting checks

### Real-time and concurrency

| Shared data | Writer | Reader | Mechanism |
|---|---|---|---|
| `foc_cmd` | motor thread | interrupt | double buffer + atomic counter |
| `foc_status` | interrupt | motor thread | double buffer + atomic counter, reader retries |
| `foc_seq` | motor thread and API callers | same | device mutex |
| excitation fields | thread (while off) | interrupt (while on) | `ex_on` atomic handshake |
| trace buffer | interrupt | thread after completion | `tr_left` atomic |
| STM32 offsets, callback pointer | thread | interrupt | NVIC mask of the ADC line |
| `foc_win` (split, deferred) | fast interrupt | slow interrupt | double buffer + atomic counter, reader retries |
| `foc_pair` (split, deferred) | slow interrupt | fast interrupt | double buffer + atomic counter |
| `foc_status`, `foc_cmd` (split, deferred) | slow interrupt / thread | thread / slow interrupt | as above, the slow interrupt in place of the per-cycle one |

Budget: the interrupt must end before the next counter peak (`late` = 0) and stay below 80 % of the period
(DESIGN.md v2). The last logged figure with the HF angle correction is 81 % at 36 kHz (R-03). The motor thread's
period misses are counted in `motor_status.late`.

### Faults and safety

Protection layers: the STSPIN830 (its own over-current and over-temperature, EN/FAULT) → TIM1 break (outputs off in
hardware) → per-cycle software trips (OC, OV, UV, NaN) → sequencer FAULT latch, cleared only by `motor_stop()`.
Not present: over-temperature from the board NTC, I²t / thermal model, stall or lock-loss detection, following-error
limit, watchdog, auto-restart (R-01, R-02). Decide which your product needs.

### Configuration surface

Every motor behaviour is set in the devicetree; run-time tuning setters exist for loop gains, filter and observer
but not for the start sequence or HF settings. Values are integers with units; the `BUILD_ASSERT`s in motor.c are
the only consistency checks.

## Making it fit a smaller MCU

The reference target is a Cortex-M33 with FPU at 144 MHz, 256 KiB flash, 128 KiB SRAM. Measured costs (STM32C542,
LOG.md Z5.3, P4.4, M5.5; host `sizeof` for the structs; footprint from a `motor_basic` nucleo build of 2026-12-01):

| Item | Cost |
|---|---|
| Interrupt, align-if (v1) | ≈ 14 µs mean at 144 MHz (≈ 2000 cycles incl. entry and ADC reads) |
| Interrupt, HF injection | ≈ 20.5 µs mean (`foc_cycle_step` ≈ 2370 cycles), with HF angle correction 21.9 µs |
| `struct foc_cycle` | ≈ 2.0 KiB (angle ring for the speed average 1 KiB, HF angle table 0.5 KiB) |
| `struct foc_seq` | ≈ 1.5 KiB (≈ 1.2 KiB of it detent fits and per-turn alignment state) |
| Trace buffer (`CONFIG_PMSM_MOTOR_TRACE`) | 28 KiB per motor at the default 1024 samples |
| `CONFIG_PMSM_RAM_TEXT` | ≈ 9 KiB SRAM |
| motor_basic (nucleo, shell, trace, timing) | text ≈ 90 KiB, bss ≈ 42 KiB |

What can be made optional, roughly in order of payoff (none of these Kconfig options exist yet; they are
proposals to decide on):

| Feature | Saves | How | Impact |
|---|---|---|---|
| Lower PWM frequency (DT) | ISR load scales with f_PWM: 36 → 18 kHz halves it | `pwm-frequency-hz` | HF tone audible at f_PWM/2; current bandwidth ≤ f_PWM/20 |
| HF injection | ≈ 6 µs per cycle, `foc_hfi`, HF table | `CONFIG_PMSM_FOC_HFI`: compile out `step_hfi()`, polarity, HF fields | No zero-speed or position control; align-if only |
| Position loop, profile, torque mode | Code in `seq.c`; little RAM | `CONFIG_PMSM_FOC_POSITION` | Speed control only |
| Detent feedforward (electrical, per-turn, fits, alignment) | ≈ 1.2 KiB RAM, code in `seq.c`/`harm.c` | `CONFIG_PMSM_FOC_DETENT` (+ `_MECH`) | More low-speed ripple |
| HF angle correction | 0.5 KiB table, ≈ 0.7 µs per cycle | `CONFIG_PMSM_FOC_HFI_MAP` | ≈ 1° more estimate error at low speed |
| Speed observer | Small | `CONFIG_PMSM_FOC_SPEED_OBSERVER` | Haptics damping falls back to the filtered speed |
| Speed-average history | Up to 1 KiB | Make `FOC_OMEGA_AVG_MAX` a Kconfig int (64 is enough at ≤ 10 kHz PWM) | Shorter window at low speed |
| Trace, shell, timing, excitation | Already optional | Leave off in products | — |
| `CONFIG_PMSM_RAM_TEXT` | 9 KiB SRAM | Already optional | Worst-case ISR from flash up to +4 µs |
| Motor thread period | CPU in the thread | `CONFIG_PMSM_MOTOR_PERIOD_US` 2000 | Lower speed/position bandwidths |

Hard limits: the float core needs a hardware FPU (Cortex-M4F/M33F/M7). Without one, `CONFIG_PMSM_FOC_FIXED`
builds the integer core (v6): on the C542 with `CONFIG_FPU=n` its interrupt takes 35.8 µs (1.63 × the FPU build),
so 20 kHz instead of 36 kHz, and its code is 1.42 × larger (≈ 15 KiB in SRAM with `CONFIG_PMSM_RAM_TEXT`). It
needs `SMULL` (32 × 32 → 64): Cortex-M0/M0+ would need a Q15 variant (FEATURES.md); R-16. The STM32 driver needs an advanced-control timer and an ADC with
an injected sequence triggered by it; the 3-shunt scheme is fixed (single-shunt is excluded by the IP rules).

## Requirements check

Fill in what your product needs; each "no" is a candidate to make optional or drop, each "yes, but more" a gap.

| Capability (as built) | Needed? | Notes |
|---|---|---|
| Sensorless start from standstill on any PMSM (align + I/f, minimum speed = handover, fixed direction) | | |
| Sensorless through zero speed on salient motors (HFI; audible tone at f_PWM/2) | | |
| Position control, multi-turn, relative to the start (no absolute position, no homing) | | |
| Low-speed accuracy: 0.4° (1 rpm) / 0.7° (5 rpm) / 1.9° (30 rpm) lag spread on the FIT1036 | | Target was 1° |
| Torque mode (haptics, application-side control) | | |
| Detent feedforward identified on a bench with an encoder, stored per unit in the devicetree | | No in-device identification |
| Sounds through the stopped motor | | |
| Faults: OC, OV, UV, hardware break; latched until stop | | No thermal, stall, following-error, auto-restart |
| One power-stage driver: STM32 TIM1 + ADC1, three low-side shunts | | Other MCUs need a driver |
| Run-time tuning via shell and API | | |
| Multiple motors per MCU (one thread and device each; not tested on hardware) | | |

## Review points

Found while writing this guide and the docs (2026-12-06). Status is for the reviewer to fill in.

| ID | Tag | Where | Point | Status |
|---|---|---|---|---|
| R-01 | safety, design | `lib/foc/seq.c` `run_position()`; DESIGN.md v3 "Position error" | No following-error limit and no lock-loss detection in position mode (by design: turn by hand as far as wanted). A jammed load gets `max-current` indefinitely; a slip of the estimate moves the position silently. Decide whether the product needs a following-error or stall fault and a thermal limit | |
| R-02 | safety | `lib/foc/cycle.c` `check()` | Software protection is OC/OV/UV on one sample per period plus the hardware break. No over-temperature (board NTC unused), no I²t, no watchdog, no auto-restart | |
| R-03 | timing | LOG.md, P4.4 library; DESIGN.md v2 "ISR budget" | With the HF angle correction the interrupt runs 21.9 / 22.4 µs mean/max at 36 kHz = 81 %, above the 80 % budget. Accept and raise the budget, lower the PWM frequency, or trim the per-cycle path | |
| R-04 | api, doc | `motor_start()` in `subsys/motor/motor_float.c` / `motor_fixed.c`, `drivers/power_stage/power_stage_stm32.c` `ps_stm32_calibrate_offsets()`; `include/pmsm/power_stage.h` | `motor_start()` documents `-EIO` as "in FAULT", but it also passes through `-EIO` from the STM32 offset calibration ("no ADC samples"), which `power_stage_calibrate_offsets()` does not document. Same in `motor_excite_start()` | |
| R-05 | bug?, api | `motor_align_detent()` in `subsys/motor/motor_float.c` / `motor_fixed.c` | Releases the mutex between its steps and sleeps for seconds: concurrent `motor_set_*` calls interleave with the sweep and spoil it; no way to cancel; ends in position mode at the start point. Fine for the demo's single caller — confirm for other callers | |
| R-06 | timing | `motor_start()`, `motor_excite_start_at()` in `subsys/motor/motor_float.c` / `motor_fixed.c` | `motor_start()` / `motor_excite_start()` hold the device mutex across the offset calibration (256 PWM periods + polling, ≈ 10–20 ms); the motor thread blocks on the mutex, so `late` counts periods on every start. Harmless in STOP, but `late` then no longer means "scheduling problem" (bench, fixed build at 20 kHz: +21 per start; LOG.md, v6 "F9.2 Bench") | |
| R-07 | timing, design | `subsys/motor/motor.c:252`; `power_stage_stm32.c:221`, `:232`, `:577` | In STOP the interrupt calls `power_stage_disable()` every PWM cycle (three GPIO writes through the Zephyr GPIO API plus three compare writes) from a zero-latency interrupt. Verify the GPIO path has no kernel calls or asserts with side effects; consider switching only on transitions | |
| R-08 | bug (config) | `power_stage_stm32.c:90` | `adc_channel_ll[]` covers channels 0–13; no `BUILD_ASSERT` that `adc-channels` and `aux-adc-channels` are below 14: a bad devicetree reads past the array at init | |
| R-09 | design, test | `POS_BW_HZ` (`motor_float.c`) / `POS_BW_PU` (`motor_fixed.c`); `lib/foc/seq.c:132`, RUN branch of `foc_seq_step()` | For `"hfi"` motors the position loop is always on (`position-bandwidth-hz = 0` means 0.8 × speed). The v2 speed-loop path for hfi motors is only reachable through `foc_seq_set_gains(…, 0)` (hfi_bench). Keep it (and test it) or remove it; or make it a DT choice | |
| R-10 | numerics | `lib/foc/harm.c:54` | The Fourier fit accumulates in float32 over long runs (tens of thousands of samples); consider double or compensated sums and compare with the bench refine results | |
| R-11 | check | `lib/foc/cycle.c:23` | The HF validity threshold derives L_q from `ls·(1+|k_s|)` instead of the devicetree q inductance. Intended? | |
| R-12 | footprint, timing | `drivers/power_stage/power_stage_stm32.c` (`poll_break`, `shortest_window`, `set_enables`, enable/disable); `lib/foc/CMakeLists.txt` | Not every function on the interrupt path is marked `__ramfunc` or in the relocation list; the statics are probably inlined into the ISR. Check the map file with `CONFIG_PMSM_RAM_TEXT` | |
| R-13 | test | `samples/common/sound/`, `samples/motor_demo/src/main.c` | The synth and the demo I/O have no automated tests; the STM32 driver is build-only. The demo logic is tested since v6 (`tests/demos`) | |
| R-14 | design | `samples/hfi_bench/src/zs.c` | The bench builds its own `foc_cycle_cfg`/`foc_seq_cfg` (1.5 V injection, no observer) instead of the devicetree of motor_basic (4.5 V, observer loop at 60 Hz, speed 28 Hz): bench measurements may not describe the shipped settings | |
| R-15 | plan | `samples/motor_demo/src/touch.h`; PLAN.md T2.2 | The double-tap rules (1.25 % / 0.6 %, taps 20–180 ms, gap ≤ 0.19 s, 0.5 s quiet before or 0.3 s after a double tap, off above 0.25 A) are tuned on two bench recordings of one person (`tests/touch/src/trace_*.h`, 0.9 MB); the 0.19 s gap limit separates valid pairs (≤ 165 ms) from a hand spinning the rotor (≥ 195 ms) by 30 ms only (LOG.md, v4, "R_m 22 kΩ fitted: recordings and thresholds") | |
| R-16 | portability | `Kconfig` (`PMSM_FOC_FLOAT`: `select FPU if CPU_HAS_FPU`) | Since v6 a part without FPU uses `CONFIG_PMSM_FOC_FIXED`. The default float choice on such a part still builds silently with soft-float (≈ 10× slower, does not run the motor: LOG.md, v6 "F0.2 Baseline"). Add a build warning, or default to fixed without `CPU_HAS_FPU` | |
| R-17 | api | `motor_set_gains()` in `subsys/motor/motor_float.c` / `motor_fixed.c` | `motor_set_gains()` accepts a position bandwidth on align-if motors without `-ENOTSUP`, unlike the other hfi-only setters | |
| R-18 | footprint | `include/pmsm/motor.h` `struct motor_trace_sample`; samples/motor_basic `prj.conf` | Trace = 28 KiB per motor at the default; enabled in motor_basic on the nucleo | |
| R-19 | design | `subsys/motor/motor.c:43-56` | The cmd/status exchange assumes a single core (the interrupt cannot run in parallel with the thread). Fine on Cortex-M; document if SMP targets are ever considered | |
| R-20 | footprint | `include/pmsm/foc.h` `struct foc_seq` | ≈ 1.2 KiB of detent fit and alignment state is always allocated, used only during identification/alignment | |
| R-21 | design | `lib/foc/seq.c` `run_position()` origin, `foc_seq_set_detent_mech()` doc | The per-turn frame is carried across stops assuming the rotor moves less than half an electrical period (16° mechanical on the FIT1036) while stopped. A rotor turned by hand while stopped shifts the per-turn feedforward by whole periods and adds cogging until the next `motor_align_detent()` | |
| R-22 | check | `CONFIG_PMSM_MOTOR_THREAD_STACK_SIZE` (1024) | The motor thread stack (float context, logging on faults) has not been measured; motor_demo's main stack overflowed before (LOG.md, demo stack overflow). Check with the thread analyzer | |
| R-23 | doc | `include/pmsm/*.h`; `doxygen docs/Doxyfile` | Doxygen reports ≈ 25 functions whose `\param` lists are incomplete (e.g. `foc_pi_step`, `foc_obs_init`, `motor_set_gains`, `power_stage_stm32_read_aux`) and an `<order>` pseudo-tag in `fit1036.h`; links from API.md to the other docs do not resolve inside Doxygen (fine on GitHub) | |
| R-24 | footprint, timing | `include/pmsm/foc_fixed.h` (`foc_q_add/sub/mul/gmul`), `lib/foc_fixed/` | Every operation saturates inline: fixed core 25.1 KiB vs 17.8 KiB float, interrupt 35.8 vs 22.0 µs (LOG.md, v6 "F9.1 Sizes"). Plain arithmetic where a bound is proven, or `QADD`/`SSAT` where the target has the DSP extension, would shrink both | |
| R-25 | design | `lib/foc_fixed/pi.c`, `hfi.c`, `gains.c` | A gain whose mantissa is negative or whose shift falls outside 1..62 becomes 0: the loop or feature silently switches off instead of a build or init error | |
| R-26 | test | `tests/sim/src/sim.c` and its five suites | Float-only (they test float building blocks directly); the fixed equivalents are covered by the shared bodies in `tests/lib/foc` and by `tests/lib/foc_fixed` (user, 2026-12-16). The fixed drive runs the other eight suites | |
| R-27 | check | `lib/foc/cycle.c` `window()`, `lib/foc_fixed/cycle.c` | Split cycle: the slow path rebuilds what each period applied from the tags and `pm[]` (last 4 pairs). A sample whose pair has left the history (slow path more than 3 windows late, which faults anyway) counts as outputs off. Agree, or keep more history? | |
| R-28 | timing, design | `drivers/power_stage/power_stage_stm32.c` `ps_stm32_def_isr()`; `samples/motor_basic/boards/nucleo_c542rc_split.overlay` | The deferred interrupt is a normal Zephyr ISR at priority 0 on TIM1_CC (vector 39); other priority-0 interrupts (UART, timers) delay its start but do not preempt it. Measured (LOG.md, "S4 Bench"): float running end after pend ≤ 44 µs of 50, over 0 in quiet windows, but 1..76 overruns per second while the shell receives (UART also at priority 0); fixed with HFI does not fit (slow step 37 µs). `ps timing` `end` / `over` tell. Window callback (default since 2026-12-22): the step runs above the UART, which then waits up to ≈ 42 µs; characters still dropped while typing (LOG.md, "S4 Window callback"). Cause: the load at 40 kHz (pasted lines lost characters, 4 of 62); at the chosen 36 kHz none lost, FIFO or not (LOG.md, "S4 Bench: fixed 36 / 18 kHz -O2, UART, ..."). The split overlays keep the USART2 RX FIFO | resolved |
| R-29 | design | `subsys/motor/motor_float.c` / `motor_fixed.c` `motor_num_init()` | Split cycle: with the window callback (default) the excitation current loop runs once per window and its duty applies a window later than unsplit (more peaking at 2 kHz, `test_excite.c` bound 0.75 A at 0.5 A); in the deferred scheme it runs every PWM period in the fast interrupt (gains from T_PWM). Acceptable for sounds? Cost in the fixed build not measured | |
| R-30 | timing | `lib/foc/cycle.c` / `lib/foc_fixed/cycle.c` `rec_cycle()`, `rec_win()`; `struct foc_rec` | W4.2: the interrupt (or the slow window step) copies two periods (≈ 12 words) into `c->rec` when the thread has requested one (`req != done`), about once per ms; the thread reads after `done == req` (store-release). ISR cost not measured on the bench yet (W4.3) | |
| R-31 | design | `subsys/motor/motor_float.c` / `motor_fixed.c` `init_temp()`; `include/pmsm/motors/fit1036.h` | Estimator tuning is fixed in code (prior R ±10 %, ψ ±5 %, random-walk rates, 20 ms blocks, σ0 5 K); FIT1036 thermal C and R_th are estimates (⚠). At one operating point R and ψ do not separate: the motor test needs load steps. Expose in the DT, or keep fixed? | |
