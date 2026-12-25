# Engineering log

Findings, numbers, causes and fixes, in the order they were made. Append only: new findings go at the end of the
current phase's section; finished phases are history. Decisions that came out of them are in
[DESIGN.md](DESIGN.md) (binding) and the current plan in [PLAN.md](PLAN.md). Other files refer to entries as
"LOG.md, <heading>".

## v1: sensorless FOC from standstill via align and I/f (done 2026-11-29)

### v1 milestones

#### M0 Workspace & skeleton
- [x] M0.1 `docs/PLAN.md`, `docs/FEATURES.md`, `docs/HARDWARE.md`
- [x] M0.2 `west.yml` (T2, Zephyr v4.5.0 pinned to SHA, allowlist `cmsis_6` + `hal_stm32`); devcontainer (`ghcr.io/zephyrproject-rtos/ci:v0.29.4`, workspace volume `/workdir`, repo at `/workdir/spin`)
- [x] M0.3 Verify STM32C5 support upstream (SoC, dtsi, nucleo_c542rc board, HAL2 LL tim/adc)
- [x] M0.4 Module skeleton (`module.yml`, Kconfig `CONFIG_PMSM_FOC`, `lib/foc`, `include/pmsm/foc.h`, `tests/lib/foc` with one trivial test); twister on native_sim passes

#### M1 Core math (host)
- [x] M1.1 Clarke/Park/inverse Park, fast sin/cos
- [x] M1.2 SVPWM (min/max injection), voltage circle limit
- [x] M1.3 PI with output limits + anti-windup
- [x] M1.4 Gain calculation from motor params
- [x] M1.5 ztest vectors for all of the above

#### M2 Plant + closed-loop sim (ideal angle)
- [x] M2.1 Discrete PMSM model (dq: Rs, Ls, flux, pole pairs, J, B, load torque) + ideal inverter (duty → voltage) with the duty delay
- [x] M2.2 FOC current loop + speed loop with true angle; CI tests: current step response, speed step

#### M3 Sensorless
- [x] M3.1 Luenberger observer (rotating EMF) + PLL; test against plant angle at constant speed
- [x] M3.2 Startup state machine (align → I/f → handover → closed loop), ISR/thread split as decided
- [x] M3.3 Per-cycle faults (OC, OV, UV)
- [x] M3.4 Sim scenarios in CI: start-up, speed steps, load step

#### M4 Zephyr device
- [x] M4.1 Power-stage API header + `pmsm,sim-power-stage` driver (wraps the plant)
- [x] M4.2 `pmsm,motor` binding + device, motor thread, cmd/status exchange; `tests/motor` (API, faults, offsets)
- [x] M4.3 Shell: `motor start|stop|speed <rpm>|status`
- [x] M4.4 `samples/motor_basic` on native_sim; extend `tests/motor` (shell)

#### M5 STM32 power stage
- [x] M5.1 TIM1 PWM, verify on scope without motor (frequency, center alignment, update at the peak): `pmsm,stm32-power-stage` + `samples/power_stage_pwm`. Dead time is the STSPIN830's (measure on OUTx in M5.2)
- [x] M5.2 ADC injected trigger + sampling point + duty→sample delay on scope; offset calibration. Sample point from
  the registers (CCR4 = ARR − 94) plus the M5.1 alignment; duty delay 1 by the preload + update-at-peak design.
  STSPIN830 dead time on OUTV measured with `CONFIG_SAMPLE_DC_CURRENT` (insights: M5.2 dead time)
- [x] M5.3 BRK input: TIM1 BKIN on the STSPIN830 EN/FAULT (`break-input`), checked by pulling EN/FAULT to GND in `samples/power_stage_pwm`
- [x] M5.4a Sim, tests and overlays on the measured FIT1036 parameters: one set in `include/pmsm/motors/fit1036.h` (C) + `dts/common/pmsm/fit1036.dtsi` (DT); startup handover and gains re-checked
- [x] M5.4 Align at low current with current-limited PSU → I/f → closed loop; `samples/motor_basic/boards/nucleo_c542rc.overlay` (12 V, 0.5 A start, 400 rpm both directions)
- [x] M5.5 ISR timing < 50 % of PWM period at 20 kHz: `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` (DWT + TIM1 CNT),
  `ps timing` in motor_basic. Running at 400 rpm: run max 18–20 µs (37–40 %), end ≤ 29 µs after the peak.
  Zero-latency IRQ moved to FEATURES

#### M6 Docs
- [x] M6.1 README + integration guide (binding, params, API, Kconfig) and `docs/BRINGUP.md` (bring-up method and measurements); `scripts/motor_trace.py`


### v1 insights

#### M0 Workspace and skeleton

- 2026-11-25 (M0): Devcontainer works: `west list` shows zephyr @ v4.5.0 SHA, `cmsis_6`, `hal_stm32`;
  SDK 1.0.1 in `/opt/toolchains`. The manifest repo is picked up as a Zephyr module via
  `zephyr/module.yml` without extra config.
- STM32C5 upstream in v4.5.0: `soc/st/stm32/stm32c5x`, `dts/arm/st/c5/stm32c542.dtsi` (includes c532),
  board `nucleo_c542rc` (hello_world builds: 16 KB flash). TIM1/ADC1 nodes exist (ADC compatible
  `st,stm32n6-adc`). `hal_stm32` ships STM32CubeC5 2.1.0 LL with `LL_ADC_INJ_*` (JSQR), TIM break,
  TRGO2, dead-time. Board yaml lists no `adc`/`pwm` support — irrelevant, we use our own driver.
- Twister rejects space-separated `tags`; use YAML lists.
- Run tests: `west twister -T spin/tests -p native_sim` from `/workdir`.
- Zephyr leaves the FPU off by default (hello_world: soft-float). `CONFIG_PMSM_FOC` now selects
  `FPU` + `FPU_SHARING` when `CPU_HAS_FPU` (ISR and motor thread both use float).
- Small math helpers are `static inline` in `foc.h`. `fminf`/`fmaxf` compile to VMAXNM/VMINNM
  on FPv5 without `-ffast-math` (checked with the real `nucleo_c542rc` build flags, `-Os`).

#### M1 Core math

- 2026-11-25 (M1): Core math done. Clarke/Park/inverse Park, `foc_wrap_pi`, `foc_q_limit`,
  `foc_duty_to_ab` are `static inline`; others are in `lib/foc/*.c`. Vectors are small float structs,
  passed and returned in s0–s3 under the hard-float ABI.
- `foc_sincos`: Cody-Waite reduction with pi/2 split into 3 parts (exact for |x| < 3200), then
  Taylor to r^9 / r^8. Measured max error < 2e-7 on ±20 rad, < 1e-6 up to ±3000 rad.
  ~60 instructions, no libm calls, no tables.
- SVPWM: `max_duty` clamps both ends symmetrically; the linear limit is
  `(2·max_duty − 1)·Vbus/√3`. The top duty only reaches `max_duty` at 30° + k·60° on that circle.
- Voltage limit: d first. The q-PI limit is `foc_q_limit(vd, vmax)` per cycle, so anti-windup sees
  the real circle. PI anti-windup: the integrator moves towards a limit only until the output
  reaches it (`integ ≤ hi − p`), holds if p alone saturates, and is clamped to the current limits
  (handles a shrinking q limit). The first version held the integrator whenever a step would
  overshoot the limit, which froze a low-Kp PI below the limit. Caught by an Inf test, now covered
  by `test_integrator_reaches_limit`.
- Speed-PI gains need J → new DT param `inertia-nano-kg-m2`. PI zero at wc/4 (~76° PM).
  FIT1036 rotor J ≈ 6e-6 kg·m² (estimate, **⚠ unverified**).
- Zephyr builds with `-Wdouble-promotion -Werror`; native_sim uses `-m32 -msse2 -mfpmath=sse`,
  so there is no x87 excess precision in tests.
- Twister: `pmsm.lib.foc` runs on native_sim, `pmsm.lib.foc.build` is build-only on nucleo_c542rc.
  Run both: `west twister -T spin/tests -p native_sim -p nucleo_c542rc`.
- Non-finite policy (see `foc.h` header comment): functions that keep state, set limits or produce
  duties always return finite values in range (NaN → neutral value, ±Inf saturates). The linear
  transforms propagate NaN on purpose; **M3.3 fault checks must be NaN-aware** (`!(x >= min && x <= max)`
  or `isfinite()`). A plain `x > max` test is false for NaN and would let a broken reading through.
  Covered by `tests/lib/foc/src/test_nonfinite.c`.
- Intrinsics (FPv5, checked in the disassembly): VMAXNM/VMINNM (`fmaxf`/`fminf`), VSQRT (`sqrtf`, no
  errno check because the argument is provably ≥ 0), VRINTA (`roundf`, no `-fno-math-errno`
  needed), VSEL, VMLA/VMLS (contracted multiply-add). `lroundf` → VCVTA only with `-fno-math-errno`;
  not needed because `roundf` + cast is just as short. Header helpers are `always_inline`:
  at `-Os` GCC otherwise calls `foc_clampf` out of line.
- Per call (instructions, nucleo_c542rc `-Os`): `foc_sincos` 49 (branch-free), `foc_svpwm` 62,
  `foc_pi_step` 29, `foc_limit_circle` 31.
- CORDIC (present on C5): not used. See FEATURES.md.

#### Static checks (`scripts/lint.sh`)

- 2026-11-25: Zephyr's static checks, added as `scripts/lint.sh`. Pitfalls:
  `ZEPHYR_SCA_VARIANT=gcc` fails on `native_sim` (it reads `GCC_COMPILER_VERSION`, which only the SDK
  toolchain sets), so it runs on `nucleo_c542rc`. Its 11 findings are all in Zephyr `cbprintf`
  and the STM32 LL HAL, none in this module. Sanitizers need the 64-bit `native_sim`. Zephyr's
  `CONFIG_ASAN_RECOVER` defaults to y and UBSan only reports by default, so without twister's
  `--enable-*san` flags a finding would not fail the test. The `.sanitize` scenario sets
  `ASAN_RECOVER=n` + `-fno-sanitize-recover=all` (checked with an injected signed overflow).
  checkpatch must run from `zephyr/` to pick up `.checkpatch.conf` (it ignores the SPDX tag
  placement). The first run found only an `ARRAY_SIZE` hint and formatting in two test files.

#### M2.1 Plant

- 2026-11-26 (M2.1): Plant in `tests/sim/plant/` (`plant.h`/`plant.c`, no Zephyr includes): surface
  PMSM in the rotor dq frame + ideal inverter, double precision, RK4 with `substeps` per PWM period
  (default 8 in tests). The inverter voltage is held constant in the **stationary** frame over the
  period (cycle average), so the dq voltage rotates within a step as on the real motor. Call order
  per cycle: `plant_sample()` → controller → `plant_step(duty)`. `duty_delay` (0..2, default 1; 1 is what the hardware should have, 2 covers a missed latch and robustness tests)
  is a FIFO: the duty passed now is applied `duty_delay` steps later; `p.applied` / `p.va` hold
  the duty and αβ voltage of the last step (what the M3 observer must use). `t_load` is an active
  torque (it reverses a stalled rotor); passive loads come with M3.4 if needed. State fields are
  public, so scenarios set initial speed/angle, load and Vbus steps directly.
- Tests (`pmsm.sim`, + `.sanitize`; host only, no target build): locked-rotor RL step vs. the analytic
  response (1e-7 A), duty delay 0..2 and FIFO order, common mode / clamping, short-circuit steady
  state at constant speed (checks the cross-coupling and back-EMF signs, 1e-6 rel.), torque sign and
  Kt via impulse = J·Δω, viscous decay and constant-load deceleration. Comparisons use the applied
  `p.va`, not the requested voltage: float duty rounding alone is ~4e-7 A.
- Twister merges `common: platform_allow` with the per-scenario list, so a common list makes every
  scenario run on every platform. Keep `platform_allow` per scenario only.
- M4.1 (sim power stage) will need the plant inside the module; move `tests/sim/plant/` then (it has
  no Zephyr dependencies, so only the path changes).

#### README

- 2026-11-26: `README.md` documents the physics and control strategy, mostly as diagrams: P&ID
  (`docs/img/pid.svg`), signal flow, frames and PWM timing (`docs/img/*.svg`, light/dark via
  `prefers-color-scheme`), startup states and layers (Mermaid), plus the equations (amplitude-invariant
  Clarke and the 3/2 in torque, motor model, gains, observer/PLL). Integration guide still to do.

#### M2.2 Current and speed loop

- 2026-11-26 (M2.2): `foc_current_step()` in `lib/foc/foc.c`: Clarke → Park (θ) → d PI (±vmax) → q PI
  (±`foc_q_limit(vd, vmax)`) → inverse Park at θ + ω·t_adv → SVPWM. Takes the angle and speed as inputs, so
  the M3 observer/forced angle plug in without changes. No decoupling feed-forward (backlog). The speed PI
  stays a plain `foc_pi` stepped by the caller (the motor thread in M4; `tests/sim/src/sim.c` now).
- Angle advance `t_adv = 1.5·Ts` (`FOC_ADVANCE_PERIODS`): the duty acts during the next period, centred
  1.5 periods after the sample. At 40 rad/s mech it cuts the d excursion on a 1 A q step from 63 to 53 mA.
  Costs a second `foc_sincos`.
- Sim results (FIT1036 estimates, 24 V, 20 kHz, delay 1, current 500 Hz, speed 50 Hz): current step
  t63 = 0.94 τ, no overshoot at standstill or ±40 rad/s; at fs/20 (1 kHz) 2 % overshoot, at fs/10 13 %.
  Speed step 0 → 50 rad/s: 18 % overshoot (PI zero at wc/4 on a reference step; M3 ramps remove it),
  settles to 2 % in 36 ms. Load step 0.05 Nm: dip to 31 rad/s (J is tiny), back in 35 ms, iq = TL/Kt.
  Top speed at 24 V is where the back-EMF fills the circle: vmax/(p·ψ) ≈ 103 rad/s ≈ 980 rpm with the
  ψ estimate; no windup in either PI when saturated there.
- With the duty delay the PI "catches up": delay 0, 1 and 2 cross 63 % on the same cycle at 500 Hz, so
  the response is a poor detector of the delay. M3 observer tests must check the delay directly.
- `foc_current_step` on nucleo_c542rc `-Os`: 79 instructions plus calls to `foc_sincos` (2×),
  `foc_pi_step` (2×) and `foc_svpwm`: about 300 instructions per cycle, a few % of the 20 kHz budget.

#### Non-finite audit

- 2026-11-26 non-finite audit of every `foc.h` function. Bug: a NaN speed in `foc_current_step()`
  made the inverse Park use angle 0 instead of θ (the doc said "speed counts as 0"); Inf·0 with
  t_adv = 0 did the same. Fix: the advance ω·t_adv goes through `foc_sanitizef(…, π)`. Gaps closed:
  subnormals and 1e20 (overflows when squared) in `bad[]`; NaN/Inf propagation asserted for the
  linear transforms; `foc_torque_constant` → `foc_gains_speed`; PI with FLT_MAX gains and limits;
  `foc_current_init` with bad gains/ts/max_duty/t_adv; `foc_current_step` with all inputs bad at once.
  Known, documented: θ beyond `FOC_SINCOS_MAX_ARG` counts as 0, so callers must pass a wrapped angle.

#### M3.1 Observer and PLL

- 2026-11-26 (M3.1): `foc_obs` (`lib/foc/observer.c`): exact ZOH discretisation of the αβ RL model
  (a = e^(−R·Ts/L), b = (1 − a)/R via `expm1f`, so it stays accurate for small R·Ts/L and R = 0). The EMF
  is taken at mid-period (half rotation applied twice, so one `foc_sincos`). Predict, then correct with
  r = i − î⁻. Gains in closed form put a double pole at z = e^(−2π·bw·Ts): g_i = 1 − z²/a,
  g_e = (1 − z)²/b. Bad parameters give an inert observer (ê = 0). State is clamped to `i_lim`/`v_lim`.
  `foc_duty_hist` (delay 0..2) pairs each sample with the duty applied in the period before it, i.e. the
  duty written `delay + 1` cycles earlier; the sim checks it against `plant.applied` every cycle.
- `foc_pll` (`lib/foc/pll.c`): ε = −e_d·sign/max(|ê|, e_min), critically damped PI
  (`foc_gains_pll`: Kp = 2ω_n, Ki = ω_n²), angle advanced by ω̂·Ts before each step. Two pitfalls found
  in the sim:
  1. Taking the sign from ω̂ (the PI output) gave a period-2 limit cycle when Kp·ε > |integrator|:
     ω̂ alternated +836/−1933 rad/s with the true speed at −550. The sign now comes from the integrator.
  2. A phase detector alone pulls in slowly: wrong-sign preloads took up to 9000 cycles. A frequency aid
     fixes this. It adds k_f·Ts·(ê_dq,prev × ê_dq)/(|ê|²·Ts) to the integrator, with k_f = Kp/4. That is the
     rotation residual in the PLL frame (≈ ω − ω̂) and does not depend on the angle error. The first
     version used the αβ rotation sin(Δφ)/Ts. It was biased by (ωTs)²/6 (3.8e-4 rad error at
     1200 rad/s) and pulled ω̂ to 0 without EMF. Measuring in the PLL frame fixes both. Lock now takes
     < 400 cycles from any preload above ≈ 100 rad/s electrical. At 30 rad/s electrical
     (|ê| = 0.33 V), a wrong-sign preload can still fail to lock, so M3.2 must preload from the forced angle.
- Sim results (defaults: observer 2 kHz, PLL 150 Hz, e_min 0.1 V; all from zero state at standstill,
  acquired during the speed-up on the true angle). Steady state at 5..90 rad/s, either direction, 0 or
  0.05 Nm: angle error < 0.3 mrad, speed error < 2e-4 rad/s, |ê| within 1e-3 of p·ψ·ω. Rs ±30 %:
  no angle error (acts along q at i_d = 0), |ê| off by 5 %. Ls ±30 %: 11 mrad. Duty delay assumed ±1
  period: 32 mrad, 100× the matched error. The prediction error does **not** reveal a wrong delay at
  constant speed (the EMF estimate absorbs the error); the angle against the plant does. On the
  hardware (M5.2) check the delay on the scope, not via the observer residual.
- Sensorless closed loop after a switch from the true angle at 50 rad/s: 0.05 Nm load step costs
  ≤ 45 mrad of angle error during the dip, a 50 → 80 rad/s step ≤ 60 mrad; steady state back to < 1 mrad.
  The PLL angle lag under acceleration matches asin(α/ω_n²) (5 %, unit test).
- Cost on nucleo_c542rc `-Os`: `foc_obs_step` 137 instructions + 1 `foc_sincos`,
  `foc_pll_step` 119 + `foc_sincos` + `foc_pi_step` (now one VDIV, one VSQRT). Observer + PLL add
  ≈ 400 instructions per cycle; the whole per-cycle FOC path is ≈ 700.
- Host `math.h` declares `finite()`; don't name static helpers after libm functions (broke a host
  build of `lib/foc`).

#### M3.2–M3.4 Startup, faults, sim scenarios

- 2026-11-26 (M3.2–M3.4): Split as decided, both in the math core (no Zephyr): `foc_cycle` (`lib/foc/cycle.c`,
  ISR) and `foc_seq` (`lib/foc/seq.c`, motor thread), exchanging `struct foc_cmd` (thread → ISR: state,
  i_ref, forced speed, `pll_hold`) and `struct foc_status` (ISR → thread). M4 only adds the double buffer
  and the power-stage glue: PWM on iff `status.state` is ALIGN/IF/RUN. The sim harness
  `tests/sim/src/drive.c` runs `foc_cycle` every PWM cycle and `foc_seq` every 20 cycles on the plant.
- I/f puts the current on the forced **d** axis (same frame as align, so the I/f start causes no torque
  step). The rotor lags by δ with Kt·i·sin δ = load; at the handover `i_q = i_start·sin δ` (δ = forced − PLL
  angle, from the status) keeps the torque, and the current-PI integrators are rotated by δ so the voltage
  vector is continuous. The forced angle follows the PLL in RUN, so δ reads 0 there.
- Two-step align: a rotor exactly 180° off is a dead point of a one-step align; it then ran I/f with the
  PLL locked 180° off. Turning the align vector by 90° in the third quarter of `t_align` fixes it (any
  start angle tested, both directions). In the sim the current loop damps the align swing within ~50 ms;
  no active damping needed (the plant has almost no friction, so the hardware should be easier).
- Handover speed: this motor has a large R·i against a small ψ: at 1 A and 15 rad/s mech, R·i = 3.6 V
  vs ω·ψ = 1.8 V. In I/f with i_d = 1 A an Rs error turns ΔR·i_d into a false EMF along d. With Rs +30 %
  and handover at 15 rad/s the PLL locked 180° off and the motor ran backwards. At 30 rad/s (≈ 290 rpm)
  Rs/Ls ±30 % all start: handover angle error ≤ 0.29 rad, speed dip to 14 rad/s at worst (Rs ×1.3), back
  in lock < 50 ms. On the hardware: measure Rs, or lower i_start before raising the handover speed.
- Plant: the active `t_load` turns a stalled rotor backwards, so a loaded start needs a passive load. New
  `t_fric` (Coulomb, sign smoothed with tanh over 0.5 rad/s) and `plant_coast()` (PWM off: currents 0,
  mechanics only; valid below the voltage-limited top speed where the diodes stay off).
- Faults: checked only while the PWM is on (trips while off are dropped, so a low Vbus at rest does not
  latch; starting at that voltage trips in the first active cycle). Bad limits fail safe: they trip on the
  first active cycle. The sequencer leaves STOP only once the status also says STOP, so a lagging FAULT
  status cannot re-latch on restart. An over-current test "trip during align" was dropped: the ISR clamps
  i_ref to i_trip, so with working sensing the loop cannot reach the trip level; OC comes from sensing
  faults and shorts (covered by an injected offset and NaN, and by BRK on the hardware).
- Sim results (defaults: i_start 1 A, align 0.1 s, I/f 300 rad/s² to 30 rad/s, ramp 500 rad/s²): standstill
  → RUN in 0.2 s from any rotor angle; 50 rad/s reached with < 5 % overshoot, steady angle error < 1 mrad.
  Start against 0.05 Nm friction: δ = asin(load/(Kt·i)) within 0.1 rad, preload within 15 % of load/Kt,
  no dip below 90 % of the handover speed. 40 → 90 rad/s step < 3 % overshoot; 0.05 Nm load step at 90
  rad/s dips < 40 %; target below the handover speed (or reversed) holds at the handover speed.
- Cost on nucleo_c542rc `-Os`: `foc_cycle_step` 297 instructions (includes the rarely taken transition
  code), `fill_status` 55 (one VSQRT), no libm calls; the per-cycle path is ≈ 850 instructions.
  `foc_seq_step` 188, at 1 kHz.

#### M4.1 Power-stage class and sim driver

- 2026-11-26 (M4.1): Plant moved to `lib/plant/` + `include/pmsm/plant.h` (`CONFIG_PMSM_PLANT`, selects
  `PMSM_FOC`); `tests/sim` uses it unchanged. Power-stage class in `include/pmsm/power_stage.h`
  (`__subsystem` + `DEVICE_API(power_stage, …)`), `CONFIG_PMSM_POWER_STAGE`. Out of tree, the header must be
  registered with `zephyr_syscall_header()` (done in `drivers/CMakeLists.txt`), otherwise the API's iterable
  section is not generated and `DEVICE_API_GET` fails to link (`_power_stage_driver_api_list_start`).
  Twister treats an unknown vendor prefix as a devicetree error: `dts/bindings/vendor-prefixes.txt` adds `pmsm`.
- BRK is reported in-band (`POWER_STAGE_FLAG_BREAK` in the next sample) instead of a second callback, so the
  motor ISR glue raises `foc_cycle_trip(FOC_FAULT_EXT)` in the same context as `foc_cycle_step` (no locking).
- `pmsm,sim-power-stage` (`drivers/power_stage/power_stage_sim.c`): per cycle sample (+ injected − calibrated
  offset) → callback → `plant_step(latest duty)` if on, else `plant_coast()`. DT holds the "true" motor (integer
  units), separate from the controller's parameters, so mismatch tests stay possible. Cycle source: a kernel
  timer that runs the cycles due by `k_uptime_ticks()` (`tick-period-us`, default 1000), or none
  (`tick-period-us = 0`) and the test steps with `power_stage_sim_run()` (deterministic). native_sim's tick is
  100 Hz, so a 1 ms timer fires every 10 ms: a fixed batch per expiry ran 10× too slow; following the uptime
  fixes it (200-cycle batches at 20 kHz). Extras: `power_stage_sim_lock()` (plant access), `_set_offset()`,
  `_brk()`, `_cycles()`.
- Tests `pmsm.power_stage.sim` (+ `.sanitize`): sample = plant state, one callback per cycle on and off, duty delay
  and hold, clamp incl. non-finite, disable in the callback acts in the same cycle, `-EBUSY`/`-EIO`/`-ERANGE`
  paths, offset calibration, BRK reported once and blocking enable while active, timer source tracks uptime.
  Closed loop through the API (`foc_cycle` in the callback, `foc_seq` every 20 cycles in it for determinism):
  standstill → RUN in < 0.5 s, 50 rad/s ± 5 %, BRK → FAULT with `FOC_FAULT_EXT`, stop clears it.
  Pitfall: 950 · 1e-3f ≠ 0.95f and 1 − 0.95f ≠ 0.05f in float; tests compare against `info->max_duty`.

#### M4.2 Motor device

- 2026-11-26 (M4.2): `pmsm,motor` device (`subsys/motor/motor.c`, `include/pmsm/motor.h`, `CONFIG_PMSM_MOTOR`,
  default y with a `pmsm,motor` node; selects `PMSM_FOC` + `PMSM_POWER_STAGE`). The API is plain functions on the
  device (one implementation, no vtable). Speeds are mechanical rad/s (SI like the core); the binding takes rpm.
  All gains and limits come from DT at build time, the timing (`ts`, `max_duty`, `duty_delay`) from
  `power_stage_get_info()` at init. PLL/forced-speed limit = 2 · p · max speed. Currents, Vbus trip levels and
  max speed are required properties (no safe default); BUILD_ASSERTs check trip > max/start current,
  vbus-max > vbus-min, handover < max speed, init priority above the power stage's.
- cmd/status exchange: each buffer pair has one writer, which fills `b[(n + 1) & 1]` and then `atomic_inc(n)`
  (wraps, no signed overflow). The ISR reads cmd without a retry (the thread cannot preempt it); the thread
  retries its status copy if n advanced by ≥ 2 (the second ISR write reuses the buffer being copied).
  The ISR writes `foc_cycle_step`'s status straight into the inactive buffer (no copy). Single-core argument;
  revisit for SMP.
- Motor thread: `k_timer` + `k_timer_status_sync()`; when late it steps `foc_seq` once per elapsed period (ramps keep
  their rate) and counts the misses in `motor_status.late`. The period must be whole kernel ticks (BUILD_ASSERT):
  native_sim's 100 ticks/s would run the 1 kHz speed loop at 100 Hz. `tests/motor` sets 10000 ticks/s.
- ISR glue: disable every off cycle (cheap, also resets the duty after a BRK); if `power_stage_enable()` fails
  (BRK input still active) it raises `FOC_FAULT_EXT`, otherwise ALIGN would wind the current PIs up with the
  bridge off. `motor_start()` calibrates the sense offsets every time (outputs are off in STOP), so drift is
  removed per start; out-of-range offsets refuse the start (`-ERANGE`).
- `foc_seq.faults` keeps its bits after STOP; `motor_status.faults` reports them only in FAULT (caught by the test).
- `tests/motor` (`pmsm.motor`, `.sanitize`, `.build` on nucleo_c542rc with the sim power stage as a stand-in for
  ARM warnings): start → RUN → 50 rad/s ±5 %, estimate within 1 rad/s of the plant, set_speed 80, reverse start,
  direction fixed, stop → coasting with zero current, `-EBUSY` right after stop, restart, BRK pulse → FAULT/`-EIO`
  → stop clears → restart, BRK held at start → FAULT, offsets calibrated / `-ERANGE`, NaN/Inf → `-EINVAL`;
  `late == 0` throughout. native_sim runs in simulated time, so `k_msleep` waits are deterministic.

#### M4.3 Shell

- 2026-11-26 (M4.3): `subsys/motor/motor_shell.c`, `CONFIG_PMSM_MOTOR_SHELL` (default y with `SHELL`):
  `motor start <rpm> [device]`, `stop [device]`, `speed <rpm> [device]`, `status [device]`; without a name the
  first `pmsm,motor` instance. Only names from the DT motor list are accepted (no `device_get_binding()` on an
  arbitrary device), and `stop`/`status` complete them. rpm is an integer (`shell_strtol`, |rpm| ≤ 1e6): no
  `strtof` dependency, and sub-rpm resolution is not needed from a shell. Start errors are spelled out
  (`-EALREADY`, `-EIO` fault, `-EBUSY` still stopping, `-ERANGE` offsets). `status` prints fixed-point via
  `snprintk` so targets need no `CBPRINTF_FP_SUPPORT`; raw i/vbus may be NaN/Inf and print as such (no UB
  float→int cast). GCC `-Wformat-truncation` on ARM wants 32-byte scratch buffers for that helper.
- Checked in a scratch app (dummy shell backend, ASan + UBSan on native_sim/native/64; ARM build warning-free):
  start 500 → RUN at 500.0 rpm, speed 700, stop, `-EBUSY` right after stop, reverse start −400, error paths.
  The committed shell test is M4.4. In STOP, `status` still shows the last ref/target (as `motor_status`).

#### M4.4 Sample

- 2026-11-26 (M4.4): `samples/motor_basic` — `main()` only reports readiness, the shell does the rest.
  `boards/native_sim.{overlay,conf}` put the motor on `pmsm,sim-power-stage` (timer-driven, real-time slowed) and
  raise the tick rate; run with `-uart_stdinout` to type at the shell on stdin/stdout. `sample.yaml` runs it on
  native_sim with a console regex on the ready line; `lint.sh` and the documented twister command now pass
  `-T spin/samples`. The nucleo_c542rc overlay waits for the STM32 power stage (moved to M5.4).
- `tests/motor` gets the shell (dummy backend, so every scenario incl. the nucleo build compiles
  `motor_shell.c`) and a `motor_shell` suite in `src/test_shell.c`; helpers shared with `test_motor.c` moved to
  `src/common.{c,h}`. It checks commands against the API and the plant (500/700/−400 rpm reached, named device),
  the start error messages (`-EALREADY`, `-EBUSY`, `-EIO`, `-ERANGE`), fault display (`0x8 break`) and cleared
  after stop, and rejection of missing/garbled/fractional/out-of-range speeds, non-motor devices (`ps`) and
  extra arguments. The suite's setup waits for the dummy backend to become active (the shell thread initialises it).
- Sample: the simulated motor has 1 mNm·s/rad viscous friction (≈ 0.29 A at 500 rpm), otherwise iq settles to 0 and
  the shell shows nothing to control. Sample-only `sim show|load <mNm>|friction <mNm>|vbus <mV>`
  (`src/sim_shell.c`, built with `CONFIG_PMSM_POWER_STAGE_SIM`) reads and sets the plant under
  `power_stage_sim_lock()`. Checked: 100 mNm load step at 500 rpm dips to 477 rpm, recovers in < 1 s at 0.84 A;
  `sim vbus 8000` → FAULT under-voltage.
- With that friction the drive is voltage-limited at 844 rpm (|v_dq| = 12.47 V = Vbus/√3 · (2·0.95 − 1):
  EMF 10.7 V + Rs·iq 1.75 V), below max-speed-rpm = 950; nothing reports it (FEATURES). The speed PI does not wind up:
  950 → 600 rpm settles without undershoot.

#### M5 prep: pinning

- 2026-11-27 (M5 prep): Pinning checked against the MB2213 B-02 schematic, UM3615 and the IHM16M1 schematic
  (`docs/ref/`, gitignored: vendor copyright). Default C542RC solder bridges route every v1 pin; only R34 and R35 come
  off the IHM16M1. CN10-1 (SB9 DNF) and CN10-24 (no-connect) are free, so R42 is optional; all three (R34, R35, R42) were removed anyway. VBUS divider 1/16; current
  sense ≈ 0.504 V/A around 1.558 V. BEMF dividers were listed in reverse order (U = CN7-38/PC0).

#### M5.1 PWM and motor parameters

- 2026-11-27 (M5.1): STSPIN830 datasheet: with MODE low there is no programmable dead time; turn-on propagation
  450 ns vs turn-off 250 ns gives ≈ 200 ns break-before-make, so TIM1 generates none and `dead-time-ns = 200` is
  reported only. Internal over-current 3–3.5 A pulls EN/FAULT low (bridge off in hardware, seen on BKIN).
  `pmsm,stm32-power-stage` is a child of the timer node (clocks, reset, IRQ from the parent, which also needs
  `st,prescaler`). Update at the peak: loading RCR = 1 with the software update put the updates on the valleys
  (the first overflow only decrements the repetition counter; seen on the C542, the init check caught it). Fix:
  load RCR = 0 with UG, then preload RCR = 1: the first overflow updates and reloads 1, so every update is a peak.
  Init still polls the first update and checks DIR. Verified on hardware via pyOCD: ARR 3600, CCR 900/1800/2700. The nucleo_c542rc board enables usart1 on PB14/PB15 (ENV/ENW) and
  spi1 on PA5–PA7: overlays must disable both.
- Motor (FIT1036) measured: Rs ≈ 1.93 Ω, Ls ≈ 0.63 mH, ψ ≈ 9.6 mWb (Kt ≈ 0.16 Nm/A); see HARDWARE.md. The tests,
  sim and sample overlays still use the old estimates (3.6 Ω, 1.5 mH, 11 mWb), scattered over ~12 files; switching
  them is its own step before M5.4 (milestone list).
- 2026-11-27 (M5.1 scope): 50 µs period; PA8/PA9/PA10 high 12.5/25/37.5 µs; every pulse centred 25 µs from the
  PA5 toggle, which lands ≈ 0.9 µs after the centre of the all-low window (counter peak + ISR entry and the GPIO
  call, ≈ 130 cycles at 144 MHz). The M5.2 ADC trigger comes from the timer itself, so this latency only eats into
  the callback budget.

#### M5.2 Sampling

- 2026-11-27 (M5.2): C5 ADC (N6-type IP): exit deep power-down, regulator (LDORDY), calibrate, enable; channels need
  PCSEL preselection; f_ADC ≤ 36 MHz = PSIS 144 MHz / 4 (RCC ADCDACPRE, set through the clock-control `configure`
  of an `ADCDACPRE_SEL` entry); t_CONV = t_S + 13.5 cycles. No injected queue (no JQM), so one fixed sequence
  ia, ib, ic, vbus triggered by TIM1 TRGO2 = OC4REF (CH4 in PWM mode 2, CCR4 = ARR − 94 ticks = 0.65 µs before
  the peak, centring the second current conversion on it). The driver drops the current of the phase with the
  highest duty before or after the peak. First run read 1.40 V / 1.28 V offsets on I_V / I_W: on the C542, ADC
  inputs 6/7 default to PA6/PA7 and need the SBS_PMCR remap to PB0/PB1 (`adc-pin-remap`). With it: offsets
  1935 / 1961 / 1940 counts (1.559 / 1.580 / 1.563 V, nominal 1.558 V), zero-current noise ±4 counts (±6 mA),
  Vbus 12.10 V at a 12 V supply.
- 2026-11-27 (M5.2 timing): The callback started 11–16 µs after the peak: the sample (without `CONFIG_PMSM_FOC`)
  had no FPU, so the driver's float conversion in the ADC ISR ran in soft-float. `PMSM_POWER_STAGE_STM32` now
  selects `FPU` + `FPU_SHARING`: 3.3 µs (trigger −0.65 µs, 4 conversions ≈ 2 µs, ISR entry + conversion ≈ 2 µs),
  measured in the sample from TIM1 CNT/DIR at callback entry. Bridge enabled without load: OUTx switch 0–12 V
  with the expected duties.

#### M5.2 Dead time

- 2026-11-29 (M5.2 dead time): `samples/power_stage_pwm` with `CONFIG_SAMPLE_DC_CURRENT` (duties 50/47/53 %),
  200 ns/div photos, PA9 → OUTV edge delays (±30 ns): no motor ↑ 540 / ↓ 290 ns, so every pulse is ≈ 250 ns
  short; with the motor and 0.13 A flowing into leg V ↑ 370 / ↓ 280 ns: the current clamps the node high
  during break-before-make and the pulse grows by ≈ 160 ns (≈ 40 mV at 12.1 V). The no-load shortening is the
  same on all legs and cancels line-to-line: DMM 0.360 / 0.723 V for U–V / V–W, ideal 0.363 / 0.726 V. With the
  motor 0.244 / 0.495 V and ib = −0.13 A, ic = +0.13 A (console), ia 0: 0.495 V / 0.13 A = 3.8 Ω matches
  2·Rs. Each loaded leg loses ≈ 0.115 V against the ideal: ≈ 40 mV dead time + ≈ 75 mV ohmic, i.e. ≈ 0.6 Ω per
  leg (STSPIN830 RDS(on) + shunt) in series with Rs. The observer and current PI see the duty-based voltage, so
  their resistance is ≈ Rs + 0.6 Ω ≈ 2.5 Ω, not 1.93 Ω: use that in M5.4a. Dead-time distortion (± 40 mV at
  0.13 A, current-sign dependent) stays in FEATURES (compensation) for v1. `dead-time-ns = 200` stays.

#### M5.3 Break input

- 2026-11-29 (M5.3): BKIN = PB12 (AF1) = STSPIN830 EN/FAULT, active low, filter 8 × f_CK_INT (56 ns), OSSI = 1 so the
  outputs are forced low (not floating) while MOE = 0. BIF cannot be cleared while the input is active, so the ADC
  ISR polls it once per period (no BRK IRQ: MOE is already cleared in hardware and the STSPIN830 disables its own
  bridge), reports the break on the first set poll only and drops ENx; `enable` refuses while BIF is set or the
  break is unreported, and checks that MOE really came back. Read back: BDTR 0x00039400, AF1.BKINE = 1. Hardware:
  EN/FAULT briefly to GND → one break report, PWM low; held low → `enable` −EIO; released → `enable` works again.
  `break-input` is opt-in: without BKIN in pinctrl the timer would see a constant level.

#### M5.4a FIT1036 parameter set

- 2026-11-29 (M5.4a): One FIT1036 parameter set: integers in DT units in `include/pmsm/motors/fit1036.h` (C helpers
  `FIT1036_RS` … as floats), `FIT1036_DT_MOTOR` in `dts/common/pmsm/fit1036.dtsi` (DT syntax trips clang-format
  and checkpatch in a .h; the module's dts_root puts both `include/` and `dts/common/` on the DTS include path).
  Used by tests/sim, tests/power_stage, tests/motor and the motor_basic native_sim overlay; `tests/lib/foc` keeps
  its own numbers (math vectors, not a motor). Rs = 2.53 Ω = 1.93 winding + 0.6 bridge (M5.2): the plant lumps
  the bridge into the winding, so plant and controller agree. Re-check: current PI Kp = L·ωc = 1.98 V/A, Ki = R·ωc
  = 7.9 kV/(A·s) at 500 Hz (τ = L/R = 0.25 ms; fs/20 = 1 kHz rule holds); Kt 0.18 → 0.158 Nm/A. Handover at
  30 rad/s: EMF p·ψ·ω = 3.17 V against R·i_start = 2.53 V (ratio 1.25, was 1.01), so the margin grew; startup,
  load, fault and observer scenarios pass unchanged. No-load voltage limit at 24 V: 118 rad/s (1127 rpm, was 103);
  the two voltage-limit tests moved to 100 rad/s (current) and 150 rad/s (speed). With the sample's 1 mNm·s/rad
  friction the limit is ≈ 102 rad/s (≈ 980 rpm, computed), so max-speed-rpm 950 is now reachable. The speed-limit
  test compared the saturated PI output with `==`; p + (hi − p) need not round to hi, now within 1e-6.

#### M5.4 First spin

- 2026-11-29 (M5.4): First spin, `samples/motor_basic` on the C542 + IHM16M1 at 12 V (PSU limit 1.5 A), 0.5 A align
  and I/f, handover at 290 rpm: `motor start 400` runs smoothly in closed loop in both directions, supply 0.03 A.
  Status at 400 rpm: emf 4.5–4.7 V (≈ 410 rpm by ψ, so ψ = 9.6 mWb fits), v_q 4.4–4.8 V, i_q −0.05…0.14 A, PLL
  speed snapshots 355–392 rpm: estimator noise or a slow speed-loop swing, not resolved by 4 snapshots (inertia is
  still the estimate). `late` 11 = motor-thread periods missed, all during offset calibration.
  Bug found: after a boot with the PSU off (EN/FAULT low through UVLO → BIF set, MOE stays 0, two break reports
  dropped while stopped) `enable` set MOE and read it back at once: still 0 (the write needs a few timer clocks;
  BDTR showed MOE = 1 shortly after), so `enable` returned −EIO and the motor reported a break fault. MOE is now
  polled up to 64 reads. Found with temporary counters read over SWD (pyOCD), removed again.

#### M5.5 Interrupt timing

- 2026-11-29 (M5.5): ADC-interrupt timing in the STM32 driver (`CONFIG_PMSM_POWER_STAGE_STM32_TIMING`): entry from
  TIM1 CNT/DIR (ticks after the peak), run time from the DWT cycle counter (callback included), latest end;
  `power_stage_stm32_timing()` in `pmsm/power_stage_stm32.h`, shell `ps timing` in motor_basic (nucleo conf).
  C542 + IHM16M1, 12 V: stopped: entry 1.9–11.2 µs, run ≤ 7.6 µs (15 %); running at 400 rpm: entry 1.9–13.5 µs,
  run mean 14.1 µs (28 % CPU), max 18.3–20.0 µs (37–40 %), end ≤ 29 µs after the peak, i.e. > 20 µs before the next
  peak latches the duty. Budget met without the zero-latency IRQ; entry jitter (≈ 11 µs, other interrupts and
  `irq_lock` sections incl. shell output) is the larger share of the end time (FEATURES). The motor thread missed
  11 more 1 ms periods (`late` 12 → 23) while the shell printed. First readout gave run = 0: pyOCD switches the
  DWT counter off again when it detaches after flashing (DEMCR.TRCENA), so the readout re-enables it and warns.

#### Speed noise (6·f_e)

- 2026-11-29 (speed noise): `motor status` speed spread ±10 % at 400 rpm. A per-cycle trace
  (`CONFIG_PMSM_MOTOR_TRACE`, `motor trace <n>`, buffer read over SWD with pyOCD `savemem`, spectrum with numpy)
  showed the PLL speed ripple at 6·f_e: 42 / 65 / 72 rpm amplitude at 300 / 400 / 500 rpm (330 / 440 / 550 Hz),
  i.e. a constant ≈ 1.35° wobble of the estimated angle → 5th/7th back-EMF harmonics of the FIT1036 (a dead-time
  voltage error would shrink with speed). The EMF magnitude moves only ≈ 2 % and the real speed ≈ 3 rpm (inertia):
  an estimator artefact, passed by the speed PI into i_q (≈ 30 mA at 6·f_e). A 300 Hz low-pass on the PLL speed
  (first fix, against white noise) halved it only. Now `foc_cycle` averages the PLL speed over 60° electrical:
  wrap(θ[k] − θ[k−x]) / (x·ts) from a ring of 130 PLL angles, x fractional (interpolated) from the averaged speed,
  1…128 cycles; exact cancellation of 6·f_e and its multiples at any speed, O(1) per cycle. The plant got
  `psi5`/`psi7` (λd += (ψ5+ψ7)·cos6θ, λq += (ψ7−ψ5)·sin6θ) to reproduce it: sim fed-back ripple 2.8 → 0.002 rad/s,
  white-noise case 1.55 → 0.14 rad/s. Average plus the 300 Hz low-pass made the load step too slow (angle 0.054),
  so the low-pass defaults to off (`speed-filter-hz` 0) and the load-step angle bound is 0.06 (0.051 now).
  Hardware at 400 rpm: fed-back speed sd 29 → 9.2 rpm (381–420), 6·f_e gone; left ≈ 9 rpm near 2·f_e (146–161 Hz)
  and 22 mA of 6·f_e in i_q (the current loop follows the wobbling angle). ISR mean 14.1 → 16.3 µs, max 20.6 µs (41 %).

#### 2·f_e ripple

- 2026-11-29 (2·f_e ripple): 0.5 s traces at 2 kHz (`motor trace 10`), single-frequency DFT at 300/400/500 rpm.
  The "2·f_e" ripple left after the 60° average is two lines: (1) 24·f_m = 2·f_e + 2·f_m (120/160/200 Hz): PLL
  speed 8.7/10.7/12.8 rpm, EMF magnitude 2.2/2.0/2.1 %, i_q 15/21/27 mA. Constant relative EMF ripple and no mirror
  line at 2·f_e − 2·f_m → the 24 stator slots (slot-passing frequency of 24 slots / 22 poles), a motor property
  like the 5th/7th harmonics. (2) exactly 2·f_e (110/147/183 Hz): 13.9/11.1/10.2 rpm, EMF 3.0/1.4/0.8 % — falls
  with speed faster than a constant voltage error would; cause open (per-phase current-gain mismatch through the
  observer is the main suspect). f_e, f_m, 2·f_m lines < 1 rpm (no offset or eccentricity problem). Neither can be
  averaged out without a 165–180° window (6–7 ms at 400 rpm, too slow for the 50 Hz speed loop). Left for v1: fed-
  back speed sd ≈ 9 rpm (2 %) at 400 rpm, smooth running. Traces need the serial port free (a VS Code serial
  monitor holding /dev/ttyACM0 swallows the shell; after it lets go, a reset may be needed).

#### 24 V

- 2026-11-29 (24 V): `motor_basic` NUCLEO overlay moved to a 24 V supply: max-speed-rpm 500 → 1000, vbus-min 9 → 20 V.
  No-load voltage limit at 24 V = 0.9·24/√3 / (p·ψ) = 118 rad/s (1127 rpm); at 1000 rpm the EMF is 11.1 V of the
  12.5 V circle, leaving 1.4 V (≈ 0.55 A of R·i_q) for load and acceleration. PLL/forced limit follows (2 × max speed);
  top electrical frequency 183 Hz, far below the 2 kHz observer. At 20 V the limit is ≈ 940 rpm: a sagging bus
  saturates (speed settles low) before it trips. Hardware, 24.1 V, unloaded, `motor start 1000`: fed-back speed
  991–1020 rpm, PLL snapshots 920–1094, EMF 10.8–11.8 V (≈ 0.3 V above p·ψ·ω), v_q 11.3–12.0 V (up to 96 % of the
  circle, so ≈ 0.5 V headroom, not 1.4 V), i_q −0.03…0.21 A, i_d ±0.18 A (larger than at 400 rpm; not traced).
  Under load 1000 rpm will sit near the voltage limit; 950 is the safer limit.

## v2: zero-speed operation (HF injection)

Insights of the current phase ([PLAN.md](PLAN.md)) go here.

#### Z1.1 AS5600 reference

- 2026-11-30 (Z1.1, sample): `samples/hfi_bench` (nucleo_c542rc only, build-only in twister): AS5600 under I2C1 at
  400 kHz (`CONFIG_I2C_STM32_V2_TIMING` computes the timing), same power-stage node as motor_basic but no
  `pmsm,motor` device, because the motor API has no fixed-angle hold and Z1.2 needs to command the injection axis
  itself. `drive.c` runs `foc_current` at a commanded angle and speed 0 in its own power-stage callback (500 Hz
  bandwidth, hold ≤ 1 A, trip 2 A or break). `enc.c`: `enc_read()` reads RAW ANGLE in one 2-byte transaction; the
  upstream driver reads STATUS and RAW ANGLE in two and leaves CONF alone (default slow filter 16×, 2.2 ms step
  response per datasheet), so `enc filter` sets SF/FTH (volatile, nothing burned). `enc align` holds 0/90/180/270/0°
  el and derives direction, step errors and the offset from the last point, so a start on the unstable point
  doesn't matter. Hardware numbers (read rate, latency, noise with the bridge off/on, offset) still to measure.
- 2026-11-30 (Z1.1, hardware): AS5600 on the FIT1036 as received, 3V3, I2C1 at 400 kHz, 24.2 V bus. STATUS reports
  the magnet **too weak** (ML set, AGC 128 = top of the 3.3 V range, magnitude ≈ 1040). Nothing specific found for
  the FIT1036; the usual fixes are a smaller air gap or a stronger diametric magnet. The upstream `ams,as5600` driver
  rejects every fetch while ML is set (−ENODATA, "Magnet too weak"), so it is unusable on this motor; `enc_read()`
  reads RAW ANGLE directly and works. Raw read 137/140/144 µs min/mean/max (7.1 k reads/s). Standstill noise from 2000 reads: slow filter 16× σ 0.083
  counts (0.08° el) with the bridge off, 0.097 with PWM on at i = 0; 2× filter (0.286 ms) σ 0.50 / 0.51 counts
  (0.48 / 0.49° el). PWM does not couple into the encoder; even 2× is ~10× below the 5° el criterion.
  `enc align` (0/90/180/270/0° el, 0.5 s each): direction + (counts rise with the field angle). Offsets from three
  runs, each one electrical turn further along the shaft: 40.5° (0.5 A), 36.3° (1 A), 29.6° (0.5 A); step errors
  −9…+9° el at 0.5 A, −7…+4.5° at 1 A; the two 0° points of one run differ by −4…+7° el. After release the rotor
  moves up to 40° el into a cogging detent. The spread of the offset along the shaft (≈ 11° el = 1° mech)
  points to an encoder error that depends on the mechanical angle (weak/off-centre magnet), multiplied by the 11
  pole pairs, on top of cogging and friction at the align points. A single-point offset is therefore good to about
  ±6° el only. Hold voltage at 0.5 A: v_d 1.39 V → 2.78 Ω (model R 2.53 Ω incl. bridge; the difference includes the
  dead-time voltage error, not separated).
- 2026-11-30 (Z1.1, sensor board refitted): the original spacers put the chip ≈ 2 mm from the magnet ("too weak");
  at ≈ 1 mm (spacers removed, board held closer) STATUS is ok, magnitude 2090–2120 (was ≈ 975), AGC 124. Centred
  with `enc watch` (new: AGC, magnitude, its min..max over 2 s, status every 250 ms) to ≤ 1 % magnitude swing over a
  hand-turned revolution. Earlier the magnet had been touched with a phone-case magnet (to find north); NdFeB is
  unlikely to be demagnetised by that, but it can pull a glued magnet out of its seat: check the seat if the field
  drops again. Noise σ 0.26 counts (16×) / 0.48 (2×), quantisation level as before. `enc align` 0.5 / 1 / 0.5 A:
  offsets 34.3 / 25.2 / 29.7° el (spread 9°, before 11°), step errors −9…+9.6° el, 0/0 point mismatch −4.5…+6.2°.
  Centring the sensor hardly changed the spread, so the align itself is the limit: the rotor stops where the hold
  torque (1.5·p·ψ·I = 79 mNm peak at 0.5 A) balances cogging (24N22P: 264 periods per turn = 15° el) and bearing
  friction, a few degrees off the commanded angle; consistent with the smaller errors at 1 A. A single align gives the
  offset to about ±5° el; averaging many points over a turn in both directions should cancel cogging and friction.
- 2026-11-30 (Z1.1, map): `enc map [mA [settle ms]]` holds the current at 120 points per mechanical turn (33° el
  steps; 120 is no divisor of the 264 cogging periods per turn, so cogging averages out of the offset and lands in
  bin 24), each approached in ≤ 3° steps from the same side, forward then backward, 32 reads per point after 250 ms.
  Error e = encoder − commanded angle (el). The forward/backward mean cancels friction, its mean is the offset, its
  harmonics 1–4 per mechanical turn (vs the encoder's own angle) become the correction in `enc_theta_el()`. On-target
  analysis checked against numpy on the raw points. Results at 1 A / 0.5 A (bins = cycles per mechanical turn, el
  degrees; stiffness of the hold 1.5·p·ψ·I = 158 / 79 mNm per rad el):

  | Term | 1 A | 0.5 A | Reading |
  |---|---|---|---|
  | Offset | 29.19° | 29.17° | repeatable to 0.02°, no constant torque |
  | Friction (half the fwd/bwd difference) | 0.78° | 1.51° | ∝ 1/I: 2.1 mNm bearing friction |
  | Bin 2 (encoder) | 3.86° | 4.29° | same phase, nearly current-independent: encoder error (magnet tilt or field shape) |
  | Bin 1 (encoder) | 0.46° | 0.57° | centring is good |
  | Bin 22 = 2 per electrical period | 2.90° | 5.77° | same phase, ∝ 1/I: a torque of 8.0 mNm |
  | Bin 24 (cogging 264 alias, or the 24 slots) | 1.81° | 3.30° | ∝ 1/I: ≈ 5 mNm |
  | Bin 44 = 4 per electrical period | 0.62° | 1.43° | ∝ 1/I: ≈ 1.8 mNm |
  | Residual rms after offset + correction + bin 24 | 2.31° | 4.65° | mostly bin 22 (mechanical, so not corrected) |

  The 2-per-electrical-period line is a real detent torque (scales as 1/I at the same phase; a current-gain mismatch
  would give a current-independent angle error, reluctance torque would grow with I). It is the likely cause of the
  open exact-2·f_e speed ripple (LOG.md, 2·f_e ripple): a fixed torque ripple filtered by the inertia falls with speed.
  The bin-2 encoder value still holds ≈ 0.4° of a 1/I part; extrapolating both maps to infinite current
  (2·X(1 A) − X(0.5 A)) would remove it, not needed at this size. Offset and correction live in RAM: rerun `enc map`
  after each reset (≈ 70 s), or store them once Z1.2 needs them on every boot.

#### Z1.2 HF response

- 2026-11-30 (Z1.2, method): `samples/hfi_bench` gained the injection path in its own power-stage callback: ±V_h along
  a commanded axis θ_h, sign flipping every PWM period (10 kHz), added after the d/q current PIs (voltage limit reduced
  by V_h); the PIs see the mean of the last two samples; Δi = s·(i[k] − i[k−1]) with s the sign written `duty_delay`
  + 1 cycles earlier, summed in αβ (with second moments) over N periods. `hfi sweep <Vh> [id] [iq] [ms] [steps]` keeps
  the rotor still and steps θ_h through one electrical turn (36 axes, 100 ms each); model par = V_hT_s(S + D cos
  2(φ − δ)), perp = −V_hT_s D sin 2(φ − δ), S, D the mean and half-difference of 1/L_d, 1/L_q, k_s = D/S, δ the
  low-L axis from the encoder d. `hfi pol` injects on the encoder d axis with ±I_p on d; `hfi turn n` repeats the sweep
  at n rotor positions over a turn (ramped 1 A hold, released into a detent). The encoder calibration of Z1.1 is now in
  `src/enc_cal.h` and loaded at boot. native_sim self-check (round-rotor plant, twister scenario
  `pmsm.sample.hfi_bench.sim`): step −0.29 % from V_hT_s/L_s (R drop), k_s 0.10 %, so the sign pairing and the fit are
  right. Float second moments leave ≈ 0.1 mA of numerical noise floor on the per-period σ (hardware noise is ≈ 2.4 mA).
- 2026-11-30 (Z1.2, clamped rotor at 50.5° el, 24.2 V): the FIT1036 is strongly salient.

  | Run | L_d µH | L_q µH | k_s | Axis vs enc d | Angle σ from 1 ms |
  |---|---|---|---|---|---|
  | V_h 1 V | 459 | 791 | 26.5 % | −4.0° | 0.69° |
  | V_h 2 V | 472 | 807 | 26.3 % | −4.1° | 0.35° |
  | V_h 4 V | 482 | 824 | 26.3 % | −4.2° | 0.18° |
  | 2 V, i_d +0.3 A | 445 | 789 | 27.9 % | −5.2° | 0.28° |
  | 2 V, i_d −0.3 A | 496 | 828 | 25.1 % | −4.2° | 0.38° |
  | 2 V, i_q +0.2 / +0.4 / +0.6 / +0.8 A | 477 / 478 / 477 / 476 | 806 / 802 / 800 / 794 | 25.7 / 25.4 / 25.3 / 25.1 % | −2.6 / −0.9 / +1.4 / +3.3° | 0.34–0.39° |
  | 2 V, i_q −0.4 / −0.8 A | 459 / 444 | 810 / 835 | 27.6 / 30.6 % | −8.2 / −10.8° | 0.28–0.30° |

  Per-period noise across the axis ≈ 2.4 mA (≈ 1.5 ADC LSB) independent of V_h, so the angle σ ∝ 1/V_h. Apparent L
  rises ≈ 5 % from 1 to 4 V (dead time while the ripple crosses zero current, not separated), k_s does not. Least
  squares on the points (numpy) agrees; the cross-axis amplitude equals the along-axis 2θ term (44.3 vs 44.1 mA) as the
  model requires, residual < 1 %. Cross-saturation: the axis moves ≈ 9° el per A of i_q (−10.8° at −0.8 A, +3.3° at
  +0.8 A, rotor moved ≤ 2.9° el in the clamp, accounted for). Polarity (`hfi pol 2000`, injection on d): L_d,incr
  472 µH at 0; 452 / 493 µH at ±0.25 A, 433 / 519 µH at ±0.5 A, 414 / 551 µH at ±0.8 A; contrast (Δi₊ − Δi₋)/(Δi₊ +
  Δi₋) 4.4 / 9.1 / 14.1 %, larger Δi with +i_d as expected (the magnet's flux saturates further).
- 2026-11-30 (Z1.2, `hfi turn 12`, rotor free): rotor rested at 12 electrical angles spread over the whole turn; the
  low-L axis stayed within −5.3…+6.7° el of the encoder d axis, so the saliency is fixed to the rotor (a stator-fixed
  artefact such as a current-gain mismatch would not follow it). k_s varies 22.6–35.7 % (L_d 409–492, L_q 778–872 µH)
  from position to position, repeatable at one position (26.25 / 26.53 / 26.25 %). Not a stator-fixed 2θ term (fit:
  2.1 %, leaves 5.8 % rms) nor a low harmonic of the mechanical angle (1/2/3/6 per turn leave 4.7–6 %); probably the
  rotor's detent position against the 24 slots. Resolving it needs a dense map (e.g. `hfi turn 72`). For the estimator
  the ±6° el axis scatter is the larger error, not the noise.
- Cause of the saliency: the magnets are ≈ air (μ_r ≈ 1.05) and the rotor iron is round, so there is no geometric
  saliency. The magnet flux runs through the stator teeth and yoke and the thin rotor back-iron along d and loads that
  iron towards saturation; the incremental (small-signal) inductance along d is therefore lower than along q, where the
  iron carries no magnet flux. The polarity data confirm it: +i_d (adding to the magnet flux) lowers L_d further, −i_d
  raises it; a geometric saliency would be symmetric in ±i_d. Eddy currents in the magnets and the rotor ring at 10 kHz
  could add to it (they shield the d path differently); a second injection frequency (sign held for 2 periods, 5 kHz)
  would separate them.
  Measured 2026-12-14: no sizable eddy saliency from 4 to 18 kHz (section v5, eddy saliency).

#### Z2.1 plant

- 2026-11-30 (Z2.1): the plant integrates flux linkages instead of currents. λ_d = ψ_d(θ) + (L_d0/c)(1 − e^(−c·i_d)) −
  ½k·i_q², λ_q = ψ_q(θ) + (L_q0 − k·i_d)·i_q (ψ_d, ψ_q the PM flux with its 5th/7th harmonics), from the co-energy
  W' = ψ_d i_d + ψ_q i_q + (L_d0/c)(i_d + (e^(−c i_d) − 1)/c) + ½(L_q0 − k i_d) i_q², so the mutual terms are equal and
  T_e = 1.5p(λ_d i_q − λ_q i_d + i_d ∂ψ_d/∂θ + i_q ∂ψ_q/∂θ). The currents stay the public state: each step converts
  them to fluxes, integrates (RK4), and inverts with Newton on i_d (i_q in closed form), warm-started from the last
  currents; 1 iteration for the round motor, 2–4 for the FIT1036. Fit to the Z1.2 data: incremental L_d(i_d) =
  L_d0·e^(−c·i_d) with c = 0.179 /A (log-linear least squares on `hfi pol` at 0, ±0.25, ±0.5, ±0.8 A; L_d0 474 µH,
  residual ≤ 3.7 µH), L_d0 472 µH and L_q0 807 µH from the 2 V sweep, k = 53.2 µH/A from the axis shift vs i_q
  (½·atan(2k·i_q/(L_q0 − L_d0)) plus a −4.16° constant, residual ≤ 0.46°). Constants in `fit1036.h`
  (`FIT1036_LD/LQ/DSAT/CROSS`), DT properties on `pmsm,sim-power-stage` (default round), `FIT1036_DT_SALIENCY` in
  `fit1036.dtsi`. Not modelled: k_s varying 22–36 % with rotor position, the 1/i_q asymmetry of L_q, dead time.
- Tests (`tests/sim/src/test_saliency.c`): flux/current round trip on a ±3 A grid; round parameters give L·i and the
  v1 torque; incremental L_d within 1.5 % of the bench at all seven currents, apparent L_d between L_d0 and the
  incremental value; square-wave Δi along and across the axis vs the analytic small-signal response L_inc⁻¹·v·T_s
  within 1 % at 12 angles and with five bias points; polarity ratio e^(2c·0.5) (1.196; bench 1.1997); 36-axis sweep at
  i_q = 0.8 A finds the low-L axis at the analytic 7.4° (bench +7.4°); torque = 1.5p·∂W'/∂θ_e at fixed stator
  currents with the co-energy integrated numerically (a non-symmetric mutual term makes it path-dependent). Mutation
  check: dropping the saliency torque fails the torque test; a wrong cross-term sign fails four tests. All v1 tests
  pass unchanged.

#### Z2.2 sense noise

- 2026-11-30 (Z2.2): `pmsm,sim-power-stage` gets `current-lsb-microamps`, `current-noise-microamps`, `noise-seed`
  (default off): per phase sample raw = i + offset + σ·n, rounded to the LSB, n from xorshift64 (sum of 12 uniforms −
  6, bounded ±6σ); the offset calibration averages 1024 samples when there is noise. IHM16M1: LSB 1598 µA (3.3 V /
  4096 over 0.33 Ω × 1.528), σ 2.0 mA per phase (bench: 2.4 mA per αβ sample difference = 1.7 mA per αβ sample =
  2.1 mA per phase incl. 0.46 mA of quantisation). `IHM16M1_DT_SENSE_NOISE` in `fit1036.dtsi`. Test
  (`tests/power_stage/src/test_sense_noise.c`): mean after calibration, σ within 3 % of √(σ² + LSB²/12), sample
  differences whole LSBs.
- hfi_bench on the salient, noisy plant (twister `pmsm.sample.hfi_bench.sim_salient`, rotor locked like the bench
  clamp: the frictionless plant turns 164° under the injection's small reluctance torque otherwise): L_d +0.6 %, L_q
  +0.2 %, k_s 26.03 % vs 26.19 %, axis 0.02°, angle σ 0.35° el from 1 ms, the same as the bench at 2 V. Plant, noise
  model and measurement method agree.

#### Z3.1 foc_hfi

- 2026-11-30 (Z3.1): `struct foc_hfi` in `foc.h`; `foc_hfi_split`, `foc_hfi_error`, `foc_hfi_inject` are `FOC_INLINE`
  (inlined into the bench's ISR on ARM, no calls), init/reset in `lib/foc/hfi.c`. The history mirrors `foc_duty_hist`
  (h[0] = the injection applied in the period that ended at the latest sample) and keeps the signed amplitude and the
  axis (angle + sin/cos), not just the sign bit as the bench did. Reason: the response must be demodulated in the
  axis that was injected. In a frame rotated by δ the large along-axis term leaks into the cross term and shifts ε by
  ≈ −δ·(1 + k_s)/(2k_s) = −2.4·δ for the FIT1036, so a PLL that moved since the write would bias its own error.
  `foc_hfi_error` returns ε against that axis; `foc_pll_step_err(p, ε, axis)` adds wrap(axis − θ̂) after the advance.
- ε scaling changed from the plan's ε = Δi_q̂/(k_s·Δi_d̂) (= sin 2θ̃/(1 + k_s cos 2θ̃), slope 2/(1 + k_s) ≈ 1.6 at
  lock) to (1 + k_s)/(2k_s)·Δi_q̂/Δi_d̂: slope 1, so the PLL gains mean the same for the HF and the EMF error and the
  Z3.2 blend needs no extra gain. The error is 0 if Δi_d̂ ≤ `di_min` (also catches a wrong pairing: the response then
  points against the injection), for |k_s| outside 1…90 %, or for non-finite input; limited to ±1.
- The fundamental is the two-sample mean if either of the last two periods injected (bench: while the current
  command injects); the sign keeps alternating at amplitude 0 so a fade keeps the pairing.
- Tests (`tests/lib/foc/src/test_hfi.c`, model with L = diag(L_d, L_q) in a fixed or slowly turning rotor frame and
  a write-to-apply pipeline): along-axis step V_hT_s/L exact for delay 0/1/2 and negative for a plant delay one
  longer; a fundamental ramp stays in the mean and cancels in the HF sum; `hf_valid` exactly delay + 1 cycles after
  injection on/off; ε matches the analytic curve within 1e-4 at 36 angles for k_s 26 %, 10 %, −26 % and V_h 1 / 4 V,
  slope at lock 1 ± 2 %; closed loop (PLL 50 Hz) locks from ±80° to < 0.2°, from −100° onto the opposite axis
  (polarity ambiguity), and tracks ±50 rad/s el within 0.5°. `test_nonfinite.c`: init, split/error/inject and
  `foc_pll_step_err` over `bad[]`.
- `samples/hfi_bench` now uses `foc_hfi_split`/`foc_hfi_inject`. Self-check on the salient noisy plant unchanged:
  k_s 26.03 %, L_d +0.57 %, L_q +0.22 %, axis 0.02°, σ 0.35° el from 1 ms. Round plant: step −0.33 % (was −0.29 %,
  the mean now also covers the first injected period).

#### Z3.2 foc_cycle with HFI

- 2026-11-30 (Z3.2): `foc_cycle_cfg` gets `hfi_vh`, `hfi_ks`, `hfi_w_lo/hi/off`, `hfi_t_fade`; with `hfi_vh` = 0 (or a
  rejected k_s) the v1 code path runs unchanged (all v1 sim and motor tests identical). With HFI, `step_hfi()` in
  `cycle.c`: split the sample, observer on the fundamental current and the applied voltage minus the injection of
  that period (`foc_hfi_applied`), PLL on `foc_pll_step_mix` (new: w·(ε + wrap(axis − θ̂)) + (1 − w)·EMF error,
  frequency aid × (1 − w)), current PIs on the fundamental through the new `foc_current_step_ab` (stops before the
  SVPWM, keeps the advanced angle) with vmax − level·V_h, then ±level·V_h along that advanced d axis, then SVPWM.
  Injection only in RUN (Z3.3 adds the lock states). Faults stay on the raw samples: the protection should see the
  peak including the ripple (≈ ±0.08 A at 2 V), so the plan's "faults on the fundamental" was changed.
- First run: started in RUN at standstill 69° off, the PLL's acquisition swing pushed ω_f to −408 rad/s el > ω_2 in
  8 ms; the HF weight followed the speed estimate to 0 at once, the EMF-only PLL at zero speed kept spinning at
  −300…−500 rad/s and the injection faded out: lost. Two fixes: the speed part of the weight is rate-limited to the
  fade time (20 ms full scale), so a few-ms transient leaves HF in charge and it pulls the PLL back (ω_f peaked at
  −200 and returned); and the level starts at 1 on entering RUN below ω_2 instead of fading in from 0 (during the
  fade-in the error had also been rejected: `di_min` is now per volt of the actual amplitude, A/V).
- Sim (`tests/sim/src/test_hfi_cycle.c`, salient FIT1036 plant, 2 mA noise per phase, V_h 2 V, ω_1/ω_2/ω_off
  100/200/300 rad/s el, fade 20 ms, PLL 150 Hz): RUN at standstill from 40°/−69° locks to 0.48°/0.20° (max 1.7° over
  the next 50 ms), from 143°/−166° onto −d (the polarity ambiguity, Z3.3), rotor moves < 0.1° el. Clamped rotor,
  i_q +0.4/+0.8/−0.8 A: angle error +4.0/+7.6/−6.7° el (cross-saturation; analytic +7.1° at 0.8 A, bench +7.4°).
  Torque mode (i_q ±0.03 A, free rotor): standstill → +600 rad/s el (injection fades out) → through zero → −600,
  max angle error 1.86° (HF-only 1.86°, blend 1.42°, EMF-only 0.59°). v1 start (align, I/f) with HFI configured:
  handover above ω_off, no injection, speed reached.

#### Z3.3 start path

- 2026-11-30 (Z3.3, IP): claims of US10784805, US11894740B1 and US11251734 read via Google Patents (summaries in the
  PLAN IP table). US10784805 (Wolong, IPMSM, to ~2040) claims polarity from two opposite-amplitude pulses with the
  two current responses compared (method claim 9), and HF position followed by such a pulse pair (claim 15); the
  planned ±I_p test was close to it. Polarity is now one-sided: HF response per volt at i_d = 0 vs at +I_p on the
  same axis. Reliability from the Z1.2 data: the zero-bias L_d (472 µH) sits at the geometric mean of the ±I_p
  values within 0.0 / 0.4 / 1.2 % at 0.25 / 0.5 / 0.8 A, so a common (dead-time) offset that the two-sided test
  would cancel is ≤ 1.2 % against a one-sided contrast of 4.4 / 8.6 / 14 %; window noise ≈ 0.1 %.
- Core: `enum foc_state` gains HF_LOCK and POLARITY (before FAULT, which stays last). Both run closed loop on the PLL
  angle with full injection and the HF error only; requested without `hfi_vh` they trip with `FOC_FAULT_CFG`.
  `foc_cmd.hf_meas` (window id; a change restarts the sums) and `foc_status.hf_par/hf_n/hf_meas` carry the mean
  along-axis response per volt from the ISR to the 1 kHz sequencer; `foc_cmd.flip` (counter) turns the PLL angle,
  the speed-average history and the current-PI integrators by π. The HF offset term in `foc_pll_step_err/mix` is
  now taken modulo π, so the injection history of the old axis right after a flip is no error.
- `foc_seq_cfg.hfi`: STOP → HF_LOCK (`t_lock`) → POLARITY (window at 0, ramp, window at +`i_pol`, ramp down) →
  decide (ratio < 1: flip; |ratio − 1| < `FOC_POL_MIN_CONTRAST` 1 % or no response: `FOC_FAULT_HFI`) → RUN with
  w_ref = 0 and the speed PI at 0. The target may be anywhere in ±w_max, through zero. A NaN window result in the
  status gave a NaN reference (found by the new non-finite case); results are now accepted only positive and finite.
- Sim (`tests/sim/src/test_hfi_start.c`, salient plant, noise, V_h 2 V, t_lock 50 ms, I_p 0.5 A, windows 20 ms,
  ramps 10 ms, i.e. RUN 120 ms after start): 36 start angles all correct, 18 flipped, ratio 0.915 or 1.092 (bench
  1.09), angle error ≤ 0.99° el 50 ms into RUN, rotor motion before RUN ≤ 0.012° mech. Hold at 0 with a 47.5 mNm load
  step (0.3 A): i_q 0.302 A, max angle error 6.3° el, speed back to 0, drift 14.8° mech (speed loop only, no
  position loop). Speed steps +5.24 / −5.24 / +60 / −60 / 0 rad/s mech (through zero and the blend region both
  ways): max angle error 1.6–2.4° el, speed within 1 %. Controller without HFI: `FOC_FAULT_CFG`. Plant without d
  saturation: ratio 0.9995 → `FOC_FAULT_HFI`.
- Device: `motor.c` counts the two states as on, the shell names them (`hf-lock`, `polarity`). Binding and status
  fields follow in Z4.

#### Z3.4 robustness

- 2026-11-30 (Z3.4): most Z3.4 scenarios came with Z3.2/Z3.3 (36 start angles, hold with load step, ±50 rpm
  reversal, blend region both ways, noise on, v1 unchanged). New `tests/sim/src/test_hfi_robust.c`: the plant off
  the controller by ±30 % in L (L_d and L_q together), k_s (L_q moved), d saturation (polarity contrast) and Rs, plus
  one corner with all four in the weak direction (L +30 %, k_s −30 %, saturation −30 %, Rs +30 %); each: 12 start
  angles, then +5.24 / −5.24 / +60 / −60 / 0 rad/s mech. Shared settings moved to `tests/sim/src/hfi_cfg.h`.

  | Variant | Contrast | Start err (° el) | Motion before RUN (° mech) | Run err (° el) | Speed err / tolerance |
  |---|---|---|---|---|---|
  | L −30 % / +30 % | 1.090 / 1.092 | 0.70 / 1.28 | 0.010 / 0.015 | 1.93 / 2.90 | 0.29 / 0.59 |
  | k_s −30 % / +30 % | 1.092 / 1.092 | 1.37 / 0.77 | 0.015 / 0.011 | 2.87 / 2.07 | 0.58 / 0.37 |
  | saturation −30 % / +30 % | 1.063 / 1.121 | 0.99 / 0.99 | 0.012 | 2.37 | 0.44 |
  | Rs −30 % / +30 % | 1.092 | 0.98 / 1.00 | 0.013 / 0.012 | 2.37 / 2.38 | 0.42 / 0.46 |
  | worst corner | 1.063 | 1.79 | 0.018 | 3.43 | 0.83 |

  All 108 starts correct. A k_s mismatch only scales the HF loop gain (ε slope (1 + k_s)/(2k_s) of the controller vs
  the plant's), Rs hardly matters at these currents; the weakest point is the polarity contrast, still 6× the 1 %
  threshold at −30 % saturation. Not modelled: k_s varying with rotor position (bench 22–36 %), dead time, the
  position dependence of the polarity contrast: those are for Z5.1 on hardware.
- The sim suite now runs ~75 s on native_sim (twister) and ~60 s under ASan, over twister's 60 s default:
  `timeout: 900` in `tests/sim/testcase.yaml`.

#### Z4.1 binding

- 2026-11-30 (Z4.1): `pmsm,motor` gets `zero-speed` (`"align-if"` default, `"hfi"`), `d-`/`q-inductance-nano-henries`
  (default 0; k_s = (Lq − Ld)/(Lq + Ld) computed at build time), `hfi-voltage-millivolts` (2000),
  `hfi-blend-low-rpm`/`-high-rpm`/`hfi-off-rpm` (90/180/260, the sim's 100/200/300 rad/s el on 11 pole pairs),
  `hfi-fade-ms` (20), `hf-lock-time-ms` (50), `polarity-current-milliamps` (500), `polarity-ramp-ms` (10),
  `polarity-window-ms` (20). The plan's `saliency-permille` became the two inductances: they are what the bench
  measures, the same names as on `pmsm,sim-power-stage`, and `FIT1036_DT_HFI` in `fit1036.dtsi` fills them from
  `fit1036.h`. With `"align-if"` the HFI values are not used (`hfi_vh` = 0, `seq.hfi` = 0).
- BUILD_ASSERTs for `"hfi"`: both inductances > 0; |k_s| in 1…90 % (integer form of `FOC_HFI_KS_MIN/MAX`); 0 <
  hfi-voltage ≤ vbus-min / 4; blend-low < blend-high ≤ off < max-speed; 0 < polarity-current < trip-current; lock
  time and window > 0. Checked by hand: tests/motor with an HFI overlay builds; with Ld = Lq it stops at the
  saliency assertion. The fault log names `FOC_FAULT_CFG` ("config") and `FOC_FAULT_HFI` ("polarity").
  `motor_start`/`motor_set_speed` needed no code change (the sequencer clamps); their docs describe both methods.
  An HFI build in CI comes with the Z4.2 device tests.

#### Z4.2 status, shell, device tests

- 2026-11-30 (Z4.2): `foc_status` gets `hf_level` and `hf_eps`; `motor_status` gets `hfi` (method), `hfi_level`,
  `hfi_weight` (0 while off), `pol_ratio` and `pol_flipped` (the last polarity test, kept in STOP). `motor status`
  prints `hfi     level 1.00, weight 1.00, polarity 1.091 (kept|flipped|not tested)` for HFI motors and names the
  two new states (`hf-lock`, `polarity`) and fault bits (`config`, `polarity`). `motor_trace_sample` gets `hf_eps`
  and `hf_w` (7 floats, 28 bytes); `trace dump` and `scripts/motor_trace.py` (`SAMPLE_FLOATS`) follow.
- Bug found by the new shell test: the polarity ratio was printed with 4 decimals, but the shell's `fmt()` supports
  0…3 (its scale table has four entries), so it read past the table ("1.12449759"). Now 3 decimals.
- `tests/motor`: new scenarios `pmsm.motor.hfi` (+ `.sanitize`, `.build` for nucleo_c542rc) with `hfi.overlay`:
  the sim power stage gets the FIT1036 saliency and the IHM16M1 sense noise, the motor `zero-speed = "hfi"`. The
  align/I-f suites compile out (`MOTOR_HFI` in `common.h`), `src/test_hfi.c` runs instead: start at 0 through
  HF_LOCK and POLARITY (no ALIGN/IF; ratio 1.09, not flipped, rotor still), start 160° off (flipped, ratio 0.917,
  then +10 rad/s turns the rotor forwards), ±5 rad/s through zero and ±60 rad/s above hfi-off (level and weight 1
  resp. 0, speed within 5 %), hardware break during HF_LOCK (FAULT, `-EIO` on start, stop clears, restart works),
  shell status lines in all states and with negative and zero targets, trace at standstill (`hf_w` 1, |ε| < 0.15).
  A first try at ±10 rad/s failed on the weight: 10 rad/s = 95 rpm is already inside the blend (low end 90 rpm).

#### Z5.1 standstill on hardware

- 2026-11-30 (Z5.1, firmware): `samples/hfi_bench/src/zs.c` runs the library's `foc_cycle` (it takes over
  `drive.c`'s power-stage callback while active) and `foc_seq` (1 kHz thread) with HFI, settings as the binding
  defaults with motor_basic's limits (0.8 A, 2 A trip, 20…30 V). Shell `zs start/speed/stop/status` (status shows
  the PLL angle against the encoder) and `zs pol <n> [hold mA] [Ip mA] [window ms] [ramp ms]`: n positions over one
  mechanical turn (pp·360/n ° el steps, held at 0.8 A, released into the detent), at each an HFI start; logged:
  encoder after release and 300 ms later (settling), at POLARITY entry and at RUN (motion per phase), PLL − encoder
  50 ms into RUN, ratio, flip. native_sim (`sim_salient`) checks 6 starts at boot (`zs self-check: ok`).
- First start on the bench: RUN, ratio 1.116, PLL − encoder +4.9° el. `zs pol 36` with the Z3 settings (I_p 0.5 A,
  windows 20 ms, ramps 10 ms), twice: 36/36 correct both times, contrast ≥ 7.2 %, error ≤ 7.8° el, but **motion
  up to 6.5° mech** (criterion 5°), repeatable at the same positions. Split by phase: settling after the release 0,
  HF_LOCK ≈ 0 (one 1.6°), **POLARITY up to 6.5°**, flipped and kept alike. Cause: the HF axis the PLL holds is
  −5…+8° el off the magnet axis (the error column; Z1.2 found the same scatter), so +I_p on it makes Kt·I_p·sin(off)
  ≈ 8 mNm at 6°, as large as the detent (8 mNm, Z1.1) and friction (2 mNm). The sim plant has neither the axis
  offset nor cogging, so the sim showed ≤ 0.03°.
- Bias vs time under bias (36 positions each; contrast = |ratio − 1| or |1/ratio − 1|):

  | I_p, window, ramp | Correct | Min contrast | Max motion (° mech) | Max error (° el) |
  |---|---|---|---|---|
  | 500 mA, 20 ms, 10 ms | 36/36 | 7.0 % | 6.54 | 7.75 |
  | 300 mA, 10 ms, 5 ms | 36/36 | 1.15 % | 2.87 | 7.72 |
  | 250 mA, 10 ms, 5 ms | **35/36** | 0.56 % | 2.35 | 7.53 |
  | 500 mA, 10 ms, 5 ms | 36/36 | 5.5 % | 3.12 | 8.20 |
  | 500 mA, 5 ms, 3 ms | 36/36 | 4.4 % | 2.40 | 7.90 |

  The contrast scales roughly with I_p, but **depends on the rotor position**: 7–20 % at 0.5 A at most positions,
  lowest where the rotor rests near 165–180° el (same position, 7.0 / 1.15 / 0.56 % at 500 / 300 / 250 mA; the
  wrong start at 250 mA was there). So keep 0.5 A and shorten the time under bias: windows 5 ms (100 samples, ratio
  noise ≈ 0.16 %) and ramps 3 ms, now the binding defaults (were 20/10 ms); RUN 66 ms after the start.
- Confirmation `zs pol 72 800 500 5 3`: **72/72 correct**, 36 flipped, contrast ≥ 2.2 % (at 179.9° el; next 4.5 %
  at 166°, then ≥ 7 %), angle error +2.31 ± 4.29° el (−7.1…+8.5), motion before RUN ≤ 2.98° mech. The angle error
  is the HF axis offset (estimator bias against the magnet, repeatable per position), not noise; correcting it is a
  research item in FEATURES.md (map from the EMF angle at speed). The 2.2 % spot is 2.2× the 1 % threshold: watch it
  on other motors; a larger I_p there would also move the rotor more.
- Sim: shorter windows in `tests/sim/src/hfi_cfg.h` too; all scenarios pass. The robust matrix compared one sample
  of the rotor speed and failed the worst corner by 6 % once RUN came earlier; it now averages over the last 0.1 s
  of each step (≤ 4 % of the tolerance in every variant).

#### Z5.2 through zero on hardware

- 2026-11-30 (Z5.2): `zs prof <rpm> ...` in `samples/hfi_bench`: HFI start, 1 s at 0, then each target for 2 s,
  sampled every 10 ms (status, then one encoder read, `bench_rotor_theta_fast`); encoder filter set to 2× (0.29 ms)
  with `enc filter 3 0`. 24 V, rotor free, no load.
- `zs prof 100 -100 300 -300 0` (settled part of each 2 s step; ±300 rpm is above hfi-off, EMF only):

  | Target (rpm) | Speed mean / sd | PLL − encoder mean / sd (° el) | HF weight, level |
  |---|---|---|---|
  | 0 (after start) | +0.7 / 1.8 | +6.7 / 0.7 | 1, 1 |
  | +100 / −100 | +100.9 / 34 and −99.9 / 30 | −0.5 / 5.1 and +2.1 / 4.2 | 0.8, 1 |
  | +300 / −300 | +300.5 / 10 and −300.2 / 12 | −8.2 / 6.2 and +8.0 / 6.1 | 0, 0 |
  | 0 (end) | +0.4 / 1.5 | −4.2 / 0.6 | 1, 1 |

  The ±300 errors are antisymmetric: a sampling offset of ≈ 0.4 ms (the encoder is read after the status, plus I²C
  time), not an estimator error; the symmetric part is −0.1° (EMF) and +0.8° (100 rpm, HF weight 0.8). The sd at
  100 rpm (4–5°) is the HF axis offset changing with the rotor position (Z5.1). Speed ripple at 100 rpm is real: the
  encoder's own 10 ms speed has sd 19 rpm (the 2·f_e detent torque of v1 at low speed), the estimate adds noise
  (sd 34). No fault, no lock loss through zero or the blend region in either direction.
- Hold at 0 by hand (`zs prof 0 0 0 0 0`, 11 s, rotor twisted and held both ways): i_q up to ±0.80 A (the speed
  loop's limit), rotor pushed ±55° mech, estimated speed ±100 rpm; stayed in RUN and locked. PLL − encoder −13.3…
  +10.3° el; mean by current: −4.6° near 0 A (rest position), +3.3° at +0.5…0.8 A, −1.6° at −0.5…−0.8 A
  (cross-saturation plus the position-dependent offset). After release the rotor rests 11.7° mech from the start
  (speed loop, no position loop).
- θ_c(i_q): not added. The worst error at full current (13° el) costs cos 13° = 2.6 % torque and does not threaten
  the lock; the commissioning item stays in FEATURES.md, together with the research item on mapping the HF axis
  offset from the EMF angle.

#### Z5.3 timing and V_h

- 2026-11-30 (Z5.3, V_h by ear): `zs vh <mV>` in hfi_bench, `zs prof 0 0 0` at standstill, PLL − encoder after
  0.5 s; the user listened:

  | V_h | Angle σ (° el) | Speed estimate σ (rpm) | Heard |
  |---|---|---|---|
  | 1.0 V | 1.34 | 4.0 | a little annoying |
  | 1.5 V | 0.92 | 2.7 | same as 1 V |
  | 2.0 V | 0.72 | 2.1 | annoying (at 150 rpm, injection plus motion: more so) |
  | 3.0 V | 0.47 | 1.4 | annoying |

  σ ∝ 1/V_h as in Z1.2. 1.5 V is the new `hfi-voltage-millivolts` default (was 2000), also in hfi_bench and
  `tests/sim/src/hfi_cfg.h`; the polarity-ratio noise at 1.5 V and 5 ms windows (≈ 0.2 %) stays ~10× below the
  weakest contrast (2.2 %). Above hfi-off the injection is off and the motor is silent.
- ISR timing (`ps timing`, `CONFIG_PMSM_POWER_STAGE_STM32_TIMING`, 3 s windows, 24 V, no load), samples/motor_basic,
  same board and day; HFI via a scratch overlay (`zero-speed = "hfi"`, 1.5 V); hfi_bench's `zs` gives the same:

  | Build | Speed | Run mean | Run max | End max |
  |---|---|---|---|---|
  | v1 | 400 rpm | 19.1 µs | 23.0 µs (46 %) | 34–39 µs |
  | HFI | 0 / 150 / 400 rpm | 21.3–21.5 µs | 25.5–25.8 µs (51–52 %) | 37–39 µs |

  HFI costs ≈ 2.3 µs mean / 2.8 µs max (≈ 330–400 cycles at 144 MHz), the same in the HF, blend and EMF regions (the
  HFI path computes everything every cycle). The v1 path itself grew from 14.1 / 18–20 µs (M5.5) to 19.1 / 23 µs,
  probably the 60° speed average added after M5.5 (index `%` arithmetic, interpolation) and the trace check. The
  budget (< 50 %) is missed by ≈ 1 µs; the end stays ≥ 11 µs before the next duty latch, so it works. Optimising is
  the next step.
- User, by hand at low speed: 30 rpm visibly uneven, 1 rpm stick-slip (creep, stick, jump). Mostly detent/cogging
  torque against a speed-only loop and speed-estimate noise at that speed, not the HF angle error (≤ 0.5 % torque):
  backlog items (position-controlled low speed, detent feedforward) in FEATURES.md.
- 2026-12-01: samples/motor_basic on nucleo_c542rc now sets `zero-speed = "hfi"` and `FIT1036_DT_HFI` in its board
  overlay (was the scratch overlay above). Without it, F5 / Ctrl+Shift+B on this branch built the v1 align and I/f
  start, which looked like a stale build. native_sim keeps align-if.
- 2026-12-01 (Z5.3, where the time goes): scratch on-target benchmark (nucleo_c542rc, 144 MHz, plant + `foc_seq` +
  `foc_cycle_step` with HFI, interrupts locked, DWT around `foc_cycle_step` only), RUN at 0 / 20 / 60 rad/s:

  | Code in | `-Os` mean / max (cycles) | ICACHE invalidated before each call |
  |---|---|---|
  | flash (ICACHE on, latency 4) | 2950–3120 / 3250 (20.5–22.6 µs) | 3380–3430 (23.5–23.8 µs) |
  | SRAM (`CODE_DATA_RELOCATION_SRAM`, MPU on) | 2200–2260 / 2270 (15.3–15.8 µs) | same |

  `-O2` for lib/foc: no gain (flash slightly slower, SRAM −3 %), dropped. So about a quarter to a third of the
  ISR is instruction-fetch stalls (flash wait states, direct-mapped ICACHE shared with the thread code); the
  rest is arithmetic. Per call from SRAM: `foc_pll_step_mix` 479, `foc_current_step_ab` 396, `foc_obs_step` 277,
  `foc_svpwm` 101, `foc_sincos` 93, `foc_pi_step` 59, `foc_wrap_pi` 26, `sqrtf` 25, a division 23 cycles; the
  remaining ≈ 1000 cycles are in `foc_cycle_step` itself (split, measure, error, schedule, `omega_avg`,
  `fill_status`).
- Fix: `CONFIG_PMSM_RAM_TEXT` (default y with the STM32 power stage) relocates the per-cycle lib/foc files
  (transforms, svpwm, pi, foc, observer, pll, cycle; not seq, gains, hfi) to SRAM with `zephyr_code_relocate`
  (selects `CODE_DATA_RELOCATION_SRAM` for the executable MPU region), and marks the ADC ISR, `write_duty`,
  `set_duty` and the motor's `on_sample` `__ramfunc`. Relocating the whole driver and motor.c cost 15 KiB (init,
  thread, calibration), so only those functions. motor_basic: SRAM 8 KiB relocated + 1 KiB ramfunc, RAM 52 KiB of
  64 (80 %, the 1024-sample trace is 28 KiB). `atomic_get` stays out of line in flash (3 calls per cycle via veneers).
  Bench, same setup as above (24 V, no load, samples/motor_basic with HFI, 1.5 V, 3 s windows):

  | Build | Speed | Run mean | Run max | End max |
  |---|---|---|---|---|
  | HFI, flash | 0 / 150 / 400 rpm | 21.3–21.5 µs | 25.5–25.8 µs (51–52 %) | 37–39 µs |
  | HFI, SRAM | 0 / 150 / 400 rpm | 19.9–20.3 µs | 20.2–20.6 µs (40–41 %) | 31.9–32.5 µs |

  The max drops by 5 µs, the mean only by 1.2 µs: the old max came from cycles where the thread code had evicted
  the ISR from the ICACHE; from SRAM mean and max differ by < 0.4 µs. Entry 1.9–12 µs after the peak (unchanged,
  ADC sequence), so the end is ≥ 17 µs before the next duty latch. Budget (< 50 %) met with 9 % margin.
- 2026-12-01 (Z5.3, correction from the real ISR): DWT around `foc_cycle_step` in `on_sample` (temporary patch,
  printed by `ps timing`), 24 V, HFI, 3 s windows, same firmware with `CONFIG_PMSM_RAM_TEXT` n / y:

  | Code in | Speed | `foc_cycle_step` min / mean / max (cycles) | ISR run mean / max |
  |---|---|---|---|
  | flash | 0 rpm | 2405 / 2422 / 2938 (16.7 / 16.8 / 20.4 µs) | 21.6 / 25.1 µs |
  | flash | 400 rpm | 2375 / 2394 / 2896 | 21.5 / 24.9 µs |
  | SRAM | 0 rpm | 2374 / 2374 / 2380 (16.5 / 16.5 / 16.5 µs) | 20.5 / 20.9 µs |
  | SRAM | 400 rpm | 2316 / 2318 / 2322 | 20.1 / 20.5 µs |

  In the drive the ICACHE is warm almost every cycle: from flash the mean is only 2 % slower than from SRAM. The
  "quarter to a third" above came from the scratch benchmark, where the double-precision plant between calls
  evicted the cache; it does not hold for the drive. What SRAM removes is the tail: cycles where thread code (shell,
  log, motor thread; direct-mapped cache) evicted ISR lines cost up to +560 cycles (+3.9 µs), and the budget is a
  max criterion. The arithmetic itself is ≈ 2320–2370 cycles (16.1–16.5 µs); the rest of the ISR (entry, ADC reads,
  `on_sample`, trace, duty write) ≈ 3.7–4 µs. Further gains have to come from the code, not from placement.

#### Z6.1 docs

- 2026-12-01 (Z6.1): the v2 content moved to the long-lived docs so PLAN.md can be replaced. DESIGN.md holds the v2
  goal, the final decisions (one-sided polarity, 5/3 ms windows, faults on raw samples, no θ_c(i_q), SRAM text), the
  alternatives not chosen and the full IP table; code and binding comments now point there instead of PLAN.md.
  README: "Zero speed: HF injection" with the saturation-saliency physics (incremental vs apparent inductance,
  polarity from the ±i_d asymmetry, cross-saturation), the injection/sampling diagram (`docs/img/hfi-timing.svg`,
  generated by `scripts/gen_hfi_svg.py`, which reuses the style of `gen_timing_svg.py`; that script now only writes
  when run as a program), the derivation of Δi and ε, start, blend and fade; the state diagram shows both start
  paths. Not rendered here (no SVG renderer in the container): checked by coordinates only.

## v3: position control

Insights of the current phase ([PLAN.md](PLAN.md)) go here.

#### P1.1 plant detent and low-speed baseline

- 2026-12-01 (P1.1, plant): `plant_params.detent[3]` = {n, t, phase}: detent torque Σ t·sin(n·θ_e + φ) with zero
  current, added to T_e (conservative: plant test checks J·ω²/2 + Σ t/(n·p)·cos(n·θ_e + φ) to 1e-9 over 0.5 s of
  coasting). `plant.fric_w_eps` (was the constant 0.5 rad/s): the Coulomb friction smoothing, so the rotor can really
  stick (0.5 rad/s = 4.8 rpm made friction a viscous term at 1 rpm). `plant.theta_m`: unwrapped mechanical angle for
  position tests. `plant_coast` integrates the angle with RK4 now (the detent depends on it). FIT1036 values from the
  Z1.1 map in `fit1036.h`: friction 2.1 mNm, detent 8.0 mNm at 2 and 1.8 mNm at 4 per electrical period, cogging
  5 mNm at 24 per electrical period (264 per turn; the map's bin 24 could also be 24 per turn, not resolved); phases
  were not recorded, the sim uses 0. Sim helper `hfi_detent()`.
- 2026-12-01 (P1.1, baseline): `tests/sim/src/test_low_speed.c`, v2 HFI speed loop, detent plant, friction smoothed
  over 0.01 rad/s, 2 mA sense noise, i_max 0.8 A (bench). A "hand" is a spring-damper (2 Nm/rad, 0.01 Nm·s/rad) from a
  hand angle to the rotor.

  | Scenario | v2 result (sim) | Bench (v2) |
  |---|---|---|
  | Push ±30° mech at 60 rpm, hold 0.2 s, let go | i_q ≤ 0.51 A; rests +1.2 / −1.2° mech from the start | — |
  | Push ±1 turn | i_q at the 0.8 A limit; rests +312 / −312° mech from the start | 11.7° after pushes to ±0.8 A (Z5.2) |
  | 1 rpm, 6 s | speed sd 664 % of the reference, stuck (< 20 %) 75 % of the time, position lag spread 8.2° mech | stick-slip (Z5.3) |
  | 30 rpm, 1 s | speed sd 105 %, stuck 14 %, lag spread 6.5° mech | visibly uneven (Z5.3) |

  Why a small push springs back: at a 0 reference the speed-PI integral is K_i·∫(0 − ω) = −K_i·Δθ, a position spring
  of K_i·K_t = 0.94 A/rad · 0.158 Nm/A = 0.15 Nm/rad, so 0.8 A is reached at 0.85 rad ≈ 49° mech. Past the
  limit the anti-windup clamps the integrator and the push is forgotten: 360° − 49° ≈ 312°. On the bench the
  integrator saw the estimated speed, so the same holds within the estimator's accuracy.

  Cause of the uneven low speed, by switching parts off (3 s at 1 rpm / 1 s at 30 rpm; lag spread in ° mech):

  | Detent | Noise | 1 rpm sd / stuck / lag | 30 rpm sd / stuck / lag |
  |---|---|---|---|
  | on | on | 689 % / 73 % / 7.6 | 108 % / 17 % / 7.2 |
  | off | on | 101 % / 26 % / 1.2 | 6 % / 0 % / 0.5 |
  | on | off | 660 % / 77 % / 7.3 | 106 % / 18 % / 6.1 |
  | off | off | 0 | 0 |

  The detent torque does it; the sense noise (through the speed estimate) is a floor of ≈ 1° mech at 1 rpm. The lag
  spread matches the spring above: 13 mNm of detent over 0.15 Nm/rad ≈ 5° mech.
- Expectation for P2: in the cascade P (K_pos) → PI the speed-PI integral of K_pos·e − ω adds K_i·K_pos·∫e: position
  error integrated (type 2). At the 2·f_e detent frequency (0.37 Hz at 1 rpm) that term alone is 25 A/rad, ≈ 27× the v2
  spring, so the 1 rpm stick-slip should go; at 30 rpm (11 Hz, near a 10 Hz position bandwidth) only ≈ 2.7× stiffer,
  so 30 rpm may still need the detent feedforward (P4.2).

#### P2.1 turn counter

- 2026-12-01 (P2.1): `foc_cycle` counts the wraps of the PLL angle every active cycle (`count_turns`: a step of more
  than π is a wrap, valid while |ω|·T_s < π; w_max·T_s = 0.15 rad) in both code paths, after the PLL step;
  `foc_status.turns` (uint32_t, modulo 2^32). Reset to 0 on leaving STOP; a flip (`foc_cmd.flip`) resyncs the
  reference angle so the π jump counts no turn. `foc_pos_diff(turns_a, θ_a, turns_b, θ_b)`: unwrapped difference with
  the turn difference taken modulo 2^32 as int32, so float32 never holds an absolute position (overflow of the counter
  after ≈ 52 days at w_max is harmless). Unit tests: ±2000 rad/s el for 1 s (318 turns) in both paths to 0.01 rad,
  reset on start, flip near the wrap, `foc_pos_diff` across the 2^32 wrap; non-finite: `foc_pos_diff` propagates
  NaN/Inf, `th_prev` stays wrapped under all bad inputs.
- Cost: `count_turns` is 15 instructions in SRAM (2 VCMP, one load/store pair; GCC keeps it out of line for its two
  call sites), ≈ 20–25 cycles of the ≈ 2370 of `foc_cycle_step` (≈ 1 %, 0.15 µs). Not measured on target: the next
  `ps timing` run (P4.1) covers it.
- Side note: in the flip unit test (HF_LOCK, zero currents) the PLL moves 0.06 rad in the flip cycle itself; harmless
  (no current, the sequencer zeroes the position at RUN entry), not investigated.

#### P2.2 sequencer position loop

- 2026-12-01 (P2.2, core): `foc_seq` gains the position loop, active with `hfi` and `bw_pos_hz > 0` (0 keeps the v2
  speed loop, so all v2 scenarios are unchanged). Reference as `struct foc_pos` (electrical turns + angle, origin =
  the first status in RUN, i.e. after a flip at RUN entry); `foc_pos_add()`. Online trapezoid with a discrete braking
  curve (moving at v then slowing by a·T per step covers v²/2a + v·T/2, so v_brake = √((aT/2)² + 2a|d|) − aT/2), the
  landing step lands exactly (may slow by a little more than a·T), a 1e-6·(1 + |target|) deadband stops creep on
  float residuals. Position controller v = v_profile + sign(e)·min(K|e|, √(2a|e|), v_lim), acceleration feedforward
  J·a/K_t, speed-mode drag to `lag` while the target ≠ 0, no limit in position mode or when holding 0.
  `foc_seq_set_position()`, `foc_seq_has_position()`. 8 unit tests (profile shape and timing for 5 distances,
  retarget, error law up to 1000 turns, drag/hold, feedforward, bumpless switches, origin after RUN, refused
  without the loop) and the non-finite set.
- Closed-loop probes on the detent plant (scratch, not committed; 2 mA noise, i_max 0.8 A, K 10 Hz, speed 50 Hz):
  - **Lock loss in moves.** 10-turn moves at 30 rad/s: when slowing through the blend region the rotor speed swings
    ±10 rad/s (detent at 50–100 Hz against 6e-6 kg·m²), the angle estimate loses lock and the position runs away
    (2700 rad estimated, rotor stopped). The v2 speed loop on the same profile reaches 34° el, the position loop
    tips it over. Not the acceleration (100–500 rad/s² all fail). Lower gains (K 5 Hz: 26°; speed 25 Hz + K 5 Hz:
    3.6°), higher blend speeds (×1.5: 7.5°) or **no speed average** (2.9–5.7°) keep lock. Cause: the 60° speed average
    is capped at 128 cycles = 6.4 ms, so below ≈ 165 rad/s el the speed feedback is ≈ 3 ms late: ≈ 58° of phase at a
    50 Hz speed crossover. A cap of 20 cycles (1 ms, temporary constant change) keeps lock (3.1°).
  - **Low speed not better yet.** With the cap (or no average) the position loop gives 1 rpm / 30 rpm lag spreads of
    5.7 / 4.7° mech (v2 baseline 8.2 / 6.5°, target 1°). Without noise and without detent it is exact (0.00°, also
    with friction: no hunting); with noise but no detent 6.3° (v2 speed loop: 1.2°); with detent but no noise 5.7°.
    So the position loop as tuned amplifies both the estimator noise and the detent at low speed; v2's speed-PI
    integrator alone did better against noise. Open: loop analysis (noise path through the speed feedback and K,
    gains vs the 1 kHz sampling), before the P2.3 scenarios.

#### P2.2b loop analysis

- 2026-12-01 (P2.2b, speed feedback): the position loop no longer uses `omega_f` (60° average, up to 6.4 ms window at
  low speed) but the PLL angle difference over its own 1 ms step, `foc_seq.w_meas`: an exact mean of the PLL speed
  (no aliasing of the per-cycle PLL noise), 0.5 ms of delay. The v2 speed loop and the HF blend keep `omega_f`.
- Probe matrix (scratch harness, detent plant, friction 2.1 mNm sticking below 0.01 rad/s, i_max 0.8 A; moves =
  ±10 turns at 30 rad/s, max angle error over two moves; lag = peak-to-peak lag behind the ideal ramp, ° mech):

  | Loop (K / speed bw, Hz) | Noise | Detent | Moves: max angle err | Lag 1 rpm | Lag 30 rpm |
  |---|---|---|---|---|---|
  | v2 speed loop | 2 mA | on | 12.8° el | 7.57 | 7.19 |
  | 10 / 50 | 2 mA | on | 2.8° el | 5.90 | 4.51 |
  | 10 / 50 | 2 mA | off | 2.7° el | 0.20 | 0.22 |
  | 10 / 50 | 0 | on | 1.8° el | 5.84 | 4.17 |
  | 10 / 50 | 0 | off | 0.4° el | 0.00 | 0.00 |

  Lock in moves fixed, and the noise is no longer amplified (P2.2: 6.3° with noise only). What is left is the detent
  against the loop: the estimate stays within −0.07…+0.15° mech of the rotor, the control error is ±3° mech with
  i_q only ±0.1 A (≈ the 13 mNm detent). The loop is too soft at these gains, not wrong.
- Gains (same matrix, noise and detent on; J × = plant inertia over the 6e-6 kg·m² estimate the gains assume):

  | K / speed bw | J × | Moves | Lag 1 rpm | Lag 30 rpm |
  |---|---|---|---|---|
  | 20 / 50 | 1 | 3.2° | 1.53 | 3.49 |
  | 20 / 100 | 1 | 3.2° | 1.11 | 1.57 |
  | 20 / 100 | 0.5 | **lock lost** | 7.36 | 2.48 |
  | 20 / 100 | 2 / 4 | 3.1 / 3.0° | 0.90 / 1.27 | 1.40 / 1.70 |
  | 25 / 100 | 1 | 3.3° | 0.95 | 1.60 |
  | 30 / 150, 40 / 200 | 1 | **lock lost** | 6.5–6.8 | 6.1–6.2 |
  | **15 / 75** | 0.5 / 1 / 2 | 3.2 / 2.7 / 2.8° | 1.18 / 1.15 / 1.27 | 2.45 / 2.30 / 2.36 |
  | 20 / 100, noise 4 mA | 1 | 6.4° | 1.24 | 1.68 |

  Limit: the speed loop runs at 1 kHz with ≈ 1.3 ms of loop delay (0.5 ms feedback mean, 0.5 ms hold, command
  hand-over and the 500 Hz current loop): ≈ 35° of phase at 75 Hz, 47° at 100 Hz, 70° at 150 Hz, on top of the
  PI zero (ω/4, 14°) and the position loop (K at a fifth, ≈ 11°). An effective speed bandwidth of ≈ 150 Hz goes
  unstable (30/150 at J × 1, 20/100 at J × 0.5). **15 / 75 Hz** is the robust choice while the inertia is an estimate:
  stable over J × 0.5…2, 1 rpm at 1.15–1.27° (target 1°), 30 rpm at 2.3–2.5° (target 1°): at 30 rpm the 2·f_e
  detent is at 11 Hz, near K, and the 264-per-turn cogging at 132 Hz above the speed bandwidth. That is what the
  detent feedforward would remove (decision in P2.3/P4.2). Measuring J (FEATURES) would allow 20 / 100.

#### P2.3 sim scenarios

- 2026-12-01 (P2.3): `tests/sim/src/test_position.c`, suite `sim_position`: detent plant, friction sticking below
  0.01 rad/s, 2 mA noise, i_max 0.8 A, K 15 Hz over a 75 Hz speed loop, 30° speed-mode lag. 37 s natively.

  | Scenario | Result (° mech unless noted) |
  |---|---|
  | Moves ±90° and ±10 turns at 30 rad/s | 0.05–0.10 off 0.1 s after the reference landed; overshoot ≤ 0.69; angle err ≤ 2.9° el |
  | Repeatability 0 → ±10 turns → 0, ×3 (6 returns) | −0.08…−0.02 at 0, no trend; angle err ≤ 3.1° el |
  | Hand ¼ / 1 turn at 60 rpm, 1 / 10 turns at 300 rpm, both ways, stop in 20 ms, hold 0.2 s, let go | rest −0.07…+0.06 from the hold position, overshoot ≤ 0.27; angle err ≤ 14.8° el |
  | Load steps ±79 mNm (±0.5 A) at 0 | ≤ 0.43 off after 0.3 s, largest deviation 7.5 |
  | Speed mode 1 / 30 rpm | lag spread 1.22 / 2.36 (v2: 8.2 / 6.5; target 1) |
  | Stall 0.5 s at 30 rpm, release | 55° behind the unstalled motion: made up about the 30° lag, no catch-up |
  | J ×0.5 / ×2, controller Rs, Ls ±30 % | all within 0.5 after moves and a hand turn; angle err ≤ 20° el (J ×0.5) |

- **Limit found: an instant stop by hand can slip the estimate.** With the stiff sim hand (2 Nm/rad on 6e-6 kg·m²,
  the rotor stops in ≈ 2 ms) a turn at 200–300 rpm stopped dead slipped by one electrical turn (−32.8° mech = 360°/11)
  or lost lock entirely (−439°) in 2 of 8 tries; stopped over 20, 50 or 100 ms from 100–500 rpm: 0 of 24 (rest within
  0.06°). Cause: above the blend the angle comes from the EMF only; when the rotor stops in milliseconds `omega_f`
  (60° average, low-passed) still reports the old speed for tens of ms, so the injection stays faded out while the EMF
  is gone, and the angle drifts. The scenarios use a 20 ms stop. A fix belongs in the estimator (bring the injection
  back when |ê| collapses below ψ·|ω̂|, or schedule it on a faster speed), not in the position loop.

#### P2.4 injection after an abrupt stop

- 2026-12-01 (P2.4, user decision: fix the P2.3 slip in the estimator): two changes in `foc_cycle`'s HF schedule.
  (1) Schedule speed min(|ω̂_f|, |ê|/ψ) for the injection hysteresis and the speed weight, `foc_cycle_cfg.hfi_psi`
  (DT flux linkage in the motor device, sim and hfi_bench; 0 keeps |ω̂_f|). |ê| is now computed once per cycle in the
  step and reused by the status (no extra sqrt). (2) Asymmetric fade: level and speed weight rise at once, fall at
  most by the fade step (v2 ramped both ways; the limit exists for the fade towards the EMF only).
- Instant hand stops (sim hand alone, rotor stops in ≈ 2 ms) from 1 turn (+0…22° in 4 steps) at 100/200/300/500 rpm,
  both ways, from a fresh start each (32 runs): old code 5 of 32 slipped by whole electrical turns; asymmetric fade
  alone 0 of 32 but transient angle errors up to 180° el (mean of the per-run maxima 124°: it came back by luck);
  both 0 of 32, worst 25.6° el, mean 16°. 20 ms stops: 25.6° el worst either way. New scenario
  `sim_position::test_hand_instant_stop` (200/300/500 rpm, both ways: rest within 0.04° mech, ≤ 25.6° el); the other
  scenarios, v2 HFI ones included, pass unchanged.
- Risk: a ψ set too high in DT makes |ê|/ψ read low, so the schedule leans to the HF side (injection on and HF weight
  up at higher speed than the blend speeds say); too low has no effect (|ω̂_f| is the smaller one). Cost per cycle: a
  multiply and a VMINNM.

#### P3.1 device and shell

- 2026-12-01 (P3.1): binding `position-bandwidth-hz` (default 0 = `speed-bandwidth-hz` / 5, so the 50 Hz default
  passes the build check ≤ speed / 4) and `speed-mode-lag-degrees` (30); every `"hfi"` motor runs on the position loop
  from now on. `motor_set_position(dev, pos, speed)`: `-EINVAL` (non-finite position, NaN speed), `-ENOTSUP`
  (align-if), `-EAGAIN` (not started or in FAULT); accepted between `motor_start()` and RUN (applies from the origin).
  `motor_status`: `position_loop`, `position_mode`, `position`, `position_ref`, `position_target`. Shell `motor pos
  <deg> [rpm] [device]` (a non-number third argument is the device), `pos` line in `motor status`. Device tests: suite
  `motor_position` in the existing scenarios instead of a new one (pmsm.motor.hfi: 1 turn there and back within 1°,
  pushed back 1+ turn at twice the current limit and released: back within 1°, speed mode ramp and hold, errors, shell;
  align-if: `-ENOTSUP`, no `pos` line). The v2 `motor_hfi` device tests pass unchanged on the position loop.
  samples/motor_basic on nucleo: `speed-bandwidth-hz = <75>` (P2.2b tuning).

#### P4.1 bench code

- 2026-12-01 (P4.1, code): `samples/hfi_bench` `zs` runs the position loop as the device defaults (speed 75 Hz,
  position 15 Hz, lag 30°; `hfi_psi` since P2.4). New: `zs pos <deg> [rpm]`, `zs hold <s>` (turn by hand, let go;
  CSV every 20 ms, rest against the start), `zs rep <cycles> [turns] [rpm]` (encoder at every return to 0, max and
  trend), `zs step <deg>` (relative, encoder every 2 ms for 0.5 s: overshoot, time to stay within 1°), `zs slow <rpm>
  <s>` (lag spread behind the ideal ramp). Positions from the raw AS5600 counts (`bench_rotor_mech`, no calibration:
  returns to the same place cancel the encoder error; the bin-2 encoder error would be ≈ 0.35° mech in a move),
  unwrapped while sampled every ≤ 10 ms. native_sim: `zs pos self-check` (one ±2 turn cycle at 300 rpm): returns
  within 0.061° mech. Board build: flash 119 KiB, RAM 35 KiB. Not yet run on the board.

#### P4.1 bench results (automated)

- 2026-12-01 (P4.1, bench, FIT1036 at 24.1 V, rotor free, no load; `samples/hfi_bench` `zs` at 1f12091; encoder raw
  counts, 0.088° per count). The AS5600 was disconnected at first ("I2C error" on every read); reconnected by the
  user.
- HFI start: RUN, polarity flipped (ratio 0.914), PLL − encoder 2.35° el.
- `zs step ±90` (twice each, at full speed: profile ≈ 110 ms): overshoot 0.00 / 0.26° (≤ 0.3 %), within 1° of the
  target after 136 / 99 ms from the command, end 0.53–0.62° mech off the encoder target (encoder error over 90° plus the
  position-dependent HF axis offset; not the loop: the estimate is on its reference).
- `zs rep 20` (±10 turns at 300 rpm, 80 moves through the blend): all 40 returns to 0 within **0.11° mech** of the
  start (−0.114…+0.089, about ±1 count), trend −0.12° over 20 cycles. No drift of the sensorless position over 400
  turns of travel.
- `zs slow` (lag spread behind the ideal ramp, ° mech): +1 rpm 30 s (½ turn) 2.73, −1 rpm 3.81; +30 rpm 10 s (5
  turns) 4.27, −30 rpm 4.31. Sim: 1.2 / 2.4; target 1. Part of this is measurement and estimate, not loop error: the
  raw encoder's 2-per-turn error (bin 2 of the Z1.1 map, 3.9° el ≈ 0.35° mech amplitude, ≈ 0.7° p-p over a turn) and
  the HF axis offset that varies with the rotor position (−5…+8° el ≈ 1.2° mech p-p, Z5.1). Not separated yet.
- ISR (samples/motor_basic, `motor start 0`, `ps timing`): standstill run mean 20.5 µs, max 20.8 µs (**42 %**, v2
  41 %), end max 33.8 µs; during `motor pos 3600 300` the same (max 20.8 µs, end 33.5 µs). `motor pos 3600 300` and
  `motor pos 0` landed with position = reference = target. Motor-thread `late` = 11 since boot (in the start or
  the shell traffic; not investigated).
- 2026-12-01 (P4.1, hand test by the user): `zs start`, `zs hold 20`, rotor turned by hand and let go: "pushed up to
  1111.8 deg (3.09 turns), rests -0.00 deg mech from the start (encoder), estimate +0.00 deg". Snap back from more than
  three turns to within one encoder count (0.088°); no slip, no fault.

#### P4.2 low-speed error split on the bench

- 2026-12-01 (P4.2): `zs slow` now splits the lag (calibrated encoder: offset and 1–4/turn correction of enc_cal.h,
  unwrapped electrically) into control (reference − estimate) and estimate (estimate − encoder) spreads; `zs gains
  <speed Hz> <pos Hz>` sets the next start's gains (pos 0: the v2 speed loop). Peak-to-peak, ° mech:

  | Loop | 1 rpm 30 s: lag (control / estimate) | 30 rpm 10 s: lag (control / estimate) |
  |---|---|---|
  | v2 speed loop, 75 Hz | 6.24 / 6.83 (both ways) | 6.26 / 6.80 |
  | position 15 / speed 75 Hz | 2.42–2.48 (1.51–1.74 / 1.55–1.67) | 3.95–4.14 (3.94–4.29 / 1.59–1.81) |
  | position 20 / speed 100 Hz | 1.58 (0.88 / 1.64) | 3.27–3.29 (3.49–3.56 / 1.60–1.71) |

  20 / 100 Hz is stable on the bench (sim: lock lost only if the real inertia were half the estimate): ±90° steps
  without overshoot, 2 cycles of ±10 turns back to 0.00°. So the FIT1036's inertia is not below the 6e-6 kg·m² estimate.
- Reading: the **estimate error is a floor of ≈ 1.6° mech p-p** at any loop gain (the HF axis offset that varies with
  the rotor position, −5…+8° el, Z5.1); with it the 1° target cannot be met at 1 rpm by the loop. At 1 rpm the loop
  error is 0.9° at 20 / 100 Hz. At **30 rpm the loop error dominates (3.5–4.3°)**: the 2·f_e detent at 11 Hz, near the
  position bandwidth, as the sim predicted; stiffer gains help little (4.1 → 3.3°). Remedies: detent feedforward for
  the loop error; a calibration of the HF angle error (FEATURES, research) for the estimate floor.

#### P4.2 inertia

- 2026-12-01 (P4.2, `zs inertia <mA> <deg>`): from rest a constant i_q (the thread overrides the sequencer's), encoder
  every ≈ 0.5 ms until the rotor has turned 120°; ω² fitted against the angle over the whole detent periods (16.4° mech
  each, so the detent does no net work): slope = 2(K_t·i_q − T_f)/J. At ±50 mA (7.9 mNm) the rotor mostly does not
  break away (detent + friction). 12 runs at ±100, ±150, ±200 mA (measured i_q 0.095–0.202 A), slope 577–1964 rad/s²,
  linear fit (residual 39 rad/s² rms, ≈ 3 %) with K_t = 0.158 Nm/A: **J = 2.39e-5 kg·m²** (4× the 6e-6 estimate in
  HARDWARE.md) and an effective friction of **8.1–8.9 mNm** over 0–50 rad/s (standstill bearing friction from the
  Z1.1 map: 2.1 mNm; the rest is speed-dependent loss). J scales with K_t (ψ = 9.6 mWb measured).
- Consequence: the speed-PI gains are J·ω_c/K_t, so with J = 6e-6 in DT every "speed bandwidth" on the bench was a
  quarter of its name: the bench runs of P4.1 and P4.2 ("75 Hz", "100 Hz") were ≈ 19 / 25 Hz speed loops. That is why
  the bench was worse than the sim (sim plant had the same wrong J as the controller) and why "20/100" did not go
  unstable.
- With J = 2.4e-5 in the gains (`zs gains <speed> <pos> 24000`), the bench was **loud and worse** (user: "very loud
  noises, sounds like some instability"): 15/75 Hz: lag 7.5–7.6° (1 rpm) / 8.8–9.5° (30 rpm), control error 8.4–9.0°,
  steps 2.3–3.2 % overshoot; 20/100 Hz: 8.5–10.2° / 9.3–9.8°, rep 2 × ±10 turns back within 0.97°. So the hardware's
  stability limit for the speed loop is far below the sim's (≈ 150 Hz): somewhere below 75 Hz real. Why is open
  (missing delay or noise in the sim: HF angle noise through the 1 ms speed difference, PLL dynamics, current limit);
  postponed by the user, as is the detent feedforward. Next: measured J in the FIT1036 parameters and the sim, then
  bench tuning in small steps around 20–30 Hz speed.

#### P4.2 measured inertia in the parameters, bench gains

- 2026-12-02 (P4.2, user: rework with the measured J): `FIT1036_INERTIA_NANO_KG_M2` 6000 → 24000 (HARDWARE.md).
  Plant and controller in the sim now both use it, so every sim number before this entry that depends on the
  dynamics (P1.1 baseline, P2.2b gain sweep, P2.3 and P2.4 scenarios) was for a rotor 4× too light.
- 15 test cases (both builds) failed with the new J; each was checked:
  - plant `test_mechanics`: 20 mNm no longer reverses 100 rad/s within 50 ms: load 0.1 Nm (test arithmetic only).
  - v1 start (`sim_startup`): with the real J the align/I-f current is an undamped ≈ 43 Hz spring (K_t·i·p =
    1.74 Nm/rad): the rotor swings 60–80 rad/s p-p in I/f, the handover catches δ at any phase (preload 0.51 A where
    the steady lag gives 0.36 A), and from the dead point without friction the observer locks only ≈ 30 ms into RUN
    (3 rad error). With the measured standstill friction (2.1 mNm, now in the tests) all 14 starts lock (≤ 0.079 rad
    0.2 s into RUN); overshoot into RUN up to 19 % from the dead point. **Known v1 limit**, not a code regression:
    the light sim rotor hid it; active damping (FEATURES) would fix it. The bench uses the HFI start. Bounds:
    transient angle 0.1 rad, overshoot 25 %, preload (load + J·a)/K_t ± 50 %.
  - `sim_speed` voltage limit: stepping down from the limit saturates the current ≈ 7 ms: 8 % undershoot (bound 10 %).
  - v2 baseline (`sim_low_speed`, v2 speed loop, 50 Hz): 1 rpm stuck 44 % (was 75 %), lag 4.0° (8.2°); 30 rpm speed sd
    27 % (105 %), 2.1° (6.5°); the v2 "position spring" K_i·K_t is 0.6 Nm/rad, so pushes below the current limit are
    now ≈ 10° (8° in the test, back within 1°), a turn stays at 346°. Bounds updated; the problem stays visible.
  - v3 position (`sim_position`), gains now 25 / 20 Hz (bench): all scenarios pass; 1 / 30 rpm lag 1.23 / 2.33°
    (bench 2.1 / 3.7°: the sim lacks the position-dependent HF axis error); instant stops rest within 0.43°; load
    step deviation 10.2° (bound 15°, the softer loop).
  - device tests (`motor_hfi`, `motor_position`): pass with `speed-bandwidth-hz = <25>` in `hfi.overlay`.
- Defaults (user: 25 / 20 Hz): `position-bandwidth-hz` default 0.8 × `speed-bandwidth-hz` (was a fifth), build check
  ≤ speed (was ≤ speed / 4): on the bench the textbook ratio was too soft against the detent and stiffer speed loops
  got loud. samples/motor_basic and hfi_bench: speed 25 Hz, position 20 Hz. Why the hardware's speed-loop limit is
  so far below the sim's is postponed (user), as is the detent feedforward.

#### P4.2 bench confirmation of the defaults

- 2026-12-02 (P4.2, hfi_bench at c61ceaf: 25 / 20 Hz, J 2.4e-5). Two false starts: the 24 V supply was off (UV fault
  at the first start, nothing moved), then the AS5600 was disconnected (I2C error on every read); both fixed by the
  user. Then: HFI start, PLL − encoder 6.0° el; i_q sd at hold 0.038 A (tuning run 0.030, the loud 30 / 20 Hz 0.049).
  Low speed (calibrated encoder): 1 rpm 2.50 / 2.67° (control 1.58 / 1.61, estimate 1.59 / 1.60); 30 rpm 3.76 / 3.89°
  (control 3.93 / 4.04, estimate 1.55 / 1.58), as in the tuning run. Steps ±90°: overshoot 2.1 / 2.6 % (tuning run
  0 %), end 1.5 / 1.7° from the raw-encoder target (the estimate floor at that position, so the 1° band is never
  entered). Repeatability 5 × ±10 turns at 300 rpm: returns within 0.09° mech, trend −0.10°.

#### P4.3 detent feedforward

- 2026-12-02 (P4.3, IP): checked before designing; table in PLAN.md (IP). Position-indexed cogging compensation on
  the current command is old prior art (EP0000530A1 1978, EP0564608A1 1993, Jahns & Soong 1996); US8058828 and
  US9205556 (both-direction current differencing at encoder positions) lapsed. Active: US8541968 (paired compensation
  trials with a closed-form amplitude) and US10333445 (ripple current turned into a voltage feedforward). So: identify
  from i_q at constant speed, no trials; add to the current reference only.
- Core: `struct foc_harm` (a cos nθ + b sin nθ), `foc_harm_eval()`, `foc_harm_fit` (textbook Fourier sums, exact over
  whole periods), `foc_seq_cfg.detent[3]` / `foc_seq_set_detent()` (clamped to ±i_max, NaN and orders > 64 dropped),
  applied in the position loop at the PLL angle half a step ahead, beside the acceleration feedforward (PI limits
  shifted by the sum). Only the 2- and 4-per-period lines: the HF angle error (±6° el, position dependent) is ±144° of
  phase at 24 per period, so the slot cogging cannot be indexed sensorlessly. Unit tests (`foc_harm` suite) and the
  non-finite set.
- Sim (`sim_position::test_detent_feedforward`): identified at 5 rpm both ways (two electrical periods each, mean):
  n 2 b = −0.0513 A against the plant's −0.0505 A (1.6 %), a 0.0002; n 4 −0.0128 against −0.0114. Lag spread 1 rpm
  1.23 → 1.03°, **30 rpm 2.33 → 0.25°**.
- Bench (`zs detent <rpm>|off|show`, same procedure in the 1 kHz thread; 25 / 20 Hz, J 2.4e-5):
  - at 5 rpm: n 2 **8.13 mNm** (0.0513 A; forward 7.20, reverse 9.06, same phase within 1°) — the Z1.1 encoder map
    found 8.0 mNm by holding the current; n 4 2.79 mNm (map 1.8). At 15 rpm: 7.37 / 3.62 mNm.
  - lag spread (control / estimate), ° mech, without → with (5 rpm fit): 1 rpm 2.55–2.58 → 2.28–2.49 (control
    1.5–1.8 → 1.5–1.7); 30 rpm 3.70–3.86 → 2.96 (control 3.9–4.0 → 3.1–3.2). With the 15 rpm fit: 30 rpm 2.96–3.19,
    1 rpm 2.43. Steps ±90°: 1.4 / 1.8 % overshoot; 2 × ±10 turns back within 0.09°.
  - So the 2/4-per-period detent is identified right, but it is only a quarter of the 30 rpm loop error on the bench
    (sim: nearly all). The remaining ≈ 3° control error comes from something the sim does not have. Candidates:
    torque ripple at other electrical orders (1 per period from current-sense gain/offset, 6 per period from the EMF
    harmonics and dead time), or the 24-per-period cogging the loop cannot follow at 132 Hz. Next: fit more orders
    (1, 6, 24) from the bench i_q to see where the rest is.

#### P5.1 docs

- 2026-12-02 (P5.1): v3 into the long-lived docs. DESIGN.md: v3 goal (reached, low-speed target missed), final
  decisions (gains 0.8 × speed by default, detent feedforward, injection schedule), alternatives, both v3 IP tables.
  README: "Position control" (position from turns, the square-root controller and its formula, profile, speed mode
  and lag, no following-error fault, detent feedforward, limits), intro and API list. docs/img/pid.svg: position
  controller ZIC 400 (z*, ẑ from ST 100); docs/img/signal-flow.svg: the thread band now reads profile + position P,
  ẑ and ω̂ from Δθ̂, the feedforwards, and the v2 states (it was still v1). No SVG renderer in the container: checked
  by coordinates only. BRINGUP stages 15 (measure J before tuning) and 16 (position loop by ear, acceptance runs,
  detent), checklist rows, two pitfalls. FEATURES: done items removed, "Position control: beyond v3". PLAN.md stays
  until the next phase replaces it.

#### Demo applications (samples/motor_demo), torque mode, pot input

- 2026-12-02 (user request, outside the P milestones): five button-selected demos driven by the R17 pot. Sim only
  so far (native_sim, salient noisy FIT1036, viscous 20 µNm·s/rad, `sim friction 2`); not run on the bench yet.
- Pot: ADC1 belongs to the power stage (injected ranks 1–4 full), so `aux-adc-channels` adds software-started regular
  conversions; injected triggers pre-empt them (RM0522), the current sampling keeps its timing. 48-cycle sampling
  for the trimmer's source impedance. Build-checked only.
- Speed / position / multiturn in the sim: pot end → 980 rpm (24 V voltage limit with the sim friction), pot ¼ →
  −479 rpm, centre holds; position ±135.0° at the pot ends; multiturn 3600° and back, hysteresis holds at 52 %.
- Knob (position mode on the nearest detent, 2° hysteresis past the midpoint): holds against 120 mNm
  (i_q −0.72 A); a flick past the end lands on detent 3 (120.0°), a push back on detent 0; flung 10 turns past the
  end it returns at the 300 rpm knob speed.
- Zero friction, first try as asked (speed setpoint = filtered measured speed): **does not work**. A 60 mNm push
  from rest did not move the rotor, a 60 mNm brake did not slow 190 rpm. Speed mode holds the position within
  `speed-mode-lag-degrees` (30°, a spring at full current); with the lag at 0 it is still held, because the speed
  PI's integrator is a position spring itself (K_i·K_t). Fix: torque mode in the sequencer (`FOC_SEQ_CURRENT`),
  the application computes the torque.
- Zero friction in torque mode, three iterations: (1) feedforward + P on (slow-filtered − measured speed) + integral:
  the integral of that difference is −τ·Δw, a pure function of the speed: it adds viscous drag (186 → 15 rpm in 2 s).
  (2) Speed observer with a residual-friction state, both poles at 0.2 Hz: it learns the hand push as negative
  friction (−1.1 mNm) and the rotor slows to 25 rpm. (3) 2 Hz observer, gated: an observer error beyond that of
  2 × the Coulomb friction (4.2 mNm, a hand) restarts it without learning. With the 5 ms position difference as
  speed it still crept to the speed limit: the 1 ms status granularity is ±20 % noise on a 5 ms difference, which
  trips the gate at random and the restarts bias the estimate. With `motor_status.speed`: holds 225 rpm
  (±0.5 rpm) after a push, residual 0.37 mNm = the sim's viscous 0.5 mNm minus the transient; a reverse push
  holds −684 rpm, a further push −870 rpm (residual 1.7 mNm = viscous 1.8). A 100 mNm Coulomb "hand" for 0.5 s
  stops it at 0 and it stays (torque 0 below 10 rpm). Loss after each push ≈ 5–10 % (learning transient). Pushes
  below the gate (sim 4 mNm) are learnt as friction.
- Torque mode has no speed loop, so a hard shove ran into the voltage limit (1120 rpm) and the observer wound up:
  the sequencer now cuts i_q in the direction of motion above `max-speed-rpm`, the demo stops learning above 90 %
  of it.
- To check on the bench: CW sign, pot direction and travel (Kconfig `DEMO_CW_NEGATIVE`, `DEMO_POT_INVERT`,
  `DEMO_POT_RANGE_DEG`), the real residual friction and HFI speed noise at low speed (10 rpm threshold), the knob
  feel at 0.8 A.
- Bench (2026-12-02, user): pot inverted (turning right lowers the reading, `CONFIG_DEMO_POT_INVERT` in
  `boards/nucleo_c542rc.conf`); knob detents too close at 40°: now 80° (240° range). **Zero friction always stopped
  once let go.** Friction sweep (app 1, steady-state i_q × K_t, 10 samples per point, sd 30–160 mA from the
  detent ripple): ±30 rpm 11.0 / 9.9 mNm, ±100 11.5 / 12.1, ±200 8.4 / 11.1, ±300 11.3 / 11.4, ±500 11.6 / 11.6,
  ±700 10.4 / 11.9, ±900 18.5 / 16.0. The running drag is ≈ 11 mNm, five times the 2.1 mNm standstill bearing
  friction the feedforward used, and above the observer's 4.2 mNm hand gate: it never learnt it. Fix (the usual
  haptics/exoskeleton "transparency" scheme): feedforward of the measured curve (table in the sample, linear in
  speed), the observer only for the residual; hand gate and residual limit fixed at 5 mNm. Sim: holds 583 rpm after
  a push, residual ≈ 0. Open: the detent (8 mNm) can still stop the rotor below ≈ 70 rpm (its energy barrier exceeds
  the kinetic energy); the detent feedforward is not in the motor device yet.
- Bench (user): zero friction works with the measured curve. Knob: switching between detents should be light,
  only past 0 or 3 full force. Position mode cannot do that (the speed-PI integrator reaches the full current
  within a few degrees: every detent was a wall). Now torque mode: detent torque 25 mNm (≈ 2 × the running
  friction) with a smooth peak at 0.2 of the spacing (16°; a sine peaks at 0.25), 0 at the midpoint; friction
  curve fed forward while turning; beyond the ends a wall of 0.2 Nm at 10° (above the 0.8 A ≈ 127 mNm limit, so
  full current); damping ζ 0.7 on each spring with the 1 ms position-loop speed (new
  `motor_status.position_speed`; `speed` lags 30 ms at 30 rpm). Demo loop 5 → 1 ms for that (dt from ticks).
  Sim: 15 mNm deflects 6.4° and returns; 30 / 60 mNm on the wall 1.5 / 3°; single pushes step exactly one detent
  (80.0, 160.0, 239.9°). Bench: holds still on detent 0, no late motor-thread periods from the faster loop.


#### Knob detents harder, no rest between them

- Bench (user): the knob detents were too soft to feel where they are, and the rotor could stay between two
  detents. Cause of the latter: the detent torque fell to 0 at the midpoint, so near it the profile was below the
  motor's own cogging (≈ 8 mNm) plus the standstill friction (2.1 mNm).
- Profile now (`detent_shape()`): a quarter sine from 0 on the detent to 50 mNm at 0.1 of the spacing (8°; was
  25 mNm at 16°), a raised cosine down to 15 mNm at 0.25 (20°), flat 15 mNm to the midpoint, where the sign
  flips: no point between two detents is at rest. Spring at a detent 0.56 Nm/rad (was 0.14), ≈ 24 Hz with
  the rotor alone (was 12 Hz); damping ζ 0.7 as before. 50 mNm ≈ 0.32 A.
- Sim (native_sim, "sim friction 2"): 15 / 30 / 45 mNm deflect 1.6 / 3.4 / 5.8° (was 15 mNm 6.4°) and return to
  ±0.1°; 60 mNm pushes of 0.13–0.31 s each end on a detent (0, 80, 160°), none between. Not yet on the bench.


#### Zero friction: a brake by hand no longer undone

- Bench (user): a finger against the freewheeling rotor slows it a bit, and once let go it speeds up again; only a
  strong brake keeps it slow. Reproduced on native_sim: 3 mNm for 1 s, 861 → 671 rpm, back to 860 rpm after.
- Cause: the 2 Hz residual-friction observer learnt every torque below its 5 mNm hand gate as friction. Learnt
  from the speed change, a single residual is a speed controller: its integral is −J·Δw/τ, so the speed lost while
  learning comes back (with 2 Hz poles a 200 rpm slowdown left ≈ 3 mNm of extra torque).
- Fix (`free_step()`): the residual is learnt per 100 rpm of speed (21 bins over ±1000 rpm, linear in between,
  τ 3 s), from the unexplained torque J·dw/dt (speed change over a 40 ms low-pass), and only while that is below
  1 mNm and for 0.5 s after it was above. Friction depends on the speed, a hand does not: what is learnt stays at
  its speed, so a slowdown by hand is not undone. `demo show` prints the unexplained torque and "(hand)".
- Sim (native_sim, "sim friction 2" + a finger as extra Coulomb friction): coasting t_un noise ≤ 12 µNm (one
  −52 µNm). 2 / 3 / 6 mNm for 0.3 / 0.2 / 0.1 s: 562 → 340 rpm and it stays (−2 rpm/s, the residual still being
  learnt). 4 mNm for 0.5 s or 2 mNm for 1 s: stops and stays stopped. A 1 mNm finger (at the gate) for 1 s:
  562 → 213 rpm, then creeps up 11 rpm/s (46 µNm learnt). Pushes, a reverse push and a later brake behave the
  same. Not yet on the bench; open: the HFI speed noise there must stay below the 1 mNm gate while coasting.


#### Zero friction as a speed hold with hand override; knob end detents

- Bench (user) after the per-speed residual: zero friction cannot be spun up to a high speed, and after a finger
  brake it always speeds up again; the knob vibrates a lot on the end detents.
- Zero friction, cause: with the residual hardly learnt (1 mNm hand gate, probably tripped by the speed noise) the
  friction curve alone sets the speed: wherever it over- or under-compensates, the rotor drifts to the speed where
  curve and real friction agree, from above and below. Friction compensation cannot keep a speed: a model error
  is a speed attractor, and a finger cannot be told from friction.
- New concept (`free_step()`): a speed hold that a hand overrides. Free: feedforward + residual only. When J·dw/dt
  (40 ms) stays within 1.5 mNm of itself and below 3 mNm for 0.2 s, the present speed is held and the mean J·dw/dt
  of that window is added to the residual. Hold: feedforward at the held speed + residual + 1 mNm per 8 rpm;
  beyond 8 rpm off it is a hand (free); the residual is integrated (1 s) only within 3 rpm. A false hand trigger
  costs nothing: 0.2 s later it holds the same speed again.
- Sim (native_sim, finger = extra Coulomb friction, plant friction 1 / 2 / 4 mNm against the table's 2): 1 mNm for
  0.3 s 570 → 500 rpm, 3 mNm for 0.1 s 570 → 464, 2 mNm for 0.1 s 228 → 165 (friction 4) and 720 → 651 (friction 1),
  each held to ±1 rpm for 6 s. Hard push to the 1000 rpm limit: held; 4 mNm for 0.1 s: 879 held; push: 999.
  The first try (1 mNm at 30 rpm off, latch only below 2 mNm) fought a 3 mNm finger back to the old speed and
  never latched with a 2 mNm model error.
- Knob, cause (not reproduced in the sim): at an end detent the wall (1.15 Nm/rad) started at the detent itself,
  against the now 4× stiffer detent spring on the other side. Now beyond an end detent first the detent profile up
  to its peak (50 mNm at 8°), then a ramp to 0.2 Nm 10° further: the end detents are the middle ones locally.
  Sim: 15 / 30 / 45 mNm against the wall 1.5 / 3.2 / 5.8°, 100 mNm 11.4°.

#### Zero friction: the friction curve was wrong; knob held in position mode on a detent

- Bench (user): the knob still buzzes sometimes on a detent (never in apps 2 and 3, position mode); zero friction
  worse: after a 2 s finger brake it does not stay at the new speed, sometimes speeds up, and it does not hold a
  steady speed.
- New `demo kick <mNm> <ms>`: adds a torque to the torque command for a while, a hand on the bench from the shell.
  With it (app 5): the latch during a steady −2 mNm brake took the brake as residual friction (+1.7 mNm), then the
  rotor ran back up to 360 rpm. A steady finger looks just like friction: the latch no longer learns anything,
  and latches only below 1.5 mNm (steady within 1 mNm; the bench noise of J·dw/dt is ±0.2 mNm).
- Then free after a −3 mNm kick at 192 rpm: **J·dw/dt +1.7 mNm**, the rotor ran up to ≈ 275 rpm, twice. The
  friction table was wrong: friction sweep again (app 1, `demo pot`, mean i_q over `demo log 3`, both
  directions, agree within 0.5 mNm; sd ≤ 8 mA from 200 to 800 rpm):

  | rpm | 10 | 31 | 52 | 82 | 113 | 143 | 175 | 216 | 268 | 371 | 475 | 578 | 682 | 785 | 888 | 938 | 975 |
  |-----|----|----|----|----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|
  | mNm | 4.9 | 6.0 | 6.6 | 9.3 | 8.8 | 8.7 | 8.9 | 9.5 | 10.6 | 11.85 | 12.95 | 13.9 | 14.9 | 15.75 | 16.75 | 15.8 | 17.25 |

  The old table (10.5 at 30 rpm, 11.0 at 100, 11.3 at 300, 11.6 at 500, 11.2 at 700; LOG.md, demo applications,
  10 samples with the detent ripple) was 2–5 mNm too high below ≈ 270 rpm and 1.5–4 mNm too low above 400 rpm:
  every coast drifted to ≈ 275 rpm, from above and below. That was also why the original observer version sped
  up again after a brake and could not keep a high speed.
- Bench with the measured table: residual learnt in the hold −0.1..0.3 mNm. Push to 848 rpm: held ±3 rpm. −1 mNm
  for 2 s: 847 → 150 rpm, held; for 1 s: 849 → 382 held; 0.3 s: 857 → 716 held. Push 10 mNm 150 ms from 382:
  934. Open: above ≈ 890 rpm the held speed steps down to ≈ 850 within a few seconds (learning faster, 0.3 s, did
  not help; there is no learning above 900 rpm).
- Knob: resting on a detent (within 1.5°, below 20 rpm, for 0.3 s) the rotor is now held in position mode at the
  detent, as in apps 2 and 3. A hand torque 30 mNm from the hold's own torque (the cogging, ≈ 7.6 mNm on the
  bench, taken 0.2 s after entering), or a deflection of 3°, hands over to the torque profile. New
  `demo_in.torque` (i_q·K_t). Bench at rest: held, i_q 30–63 mA, position steady. Sim: 15 mNm held at 0.1°,
  30 / 45 mNm hand over (3.3 / 5.8°) and return into the hold, 60 mNm pushes step one detent each (79.9, 160.0°).
  Hand feel on the bench not checked yet.
- Bench (user): the knob still vibrates; read live in that state: on detent 2 in the torque profile (not held), a
  ≈ 25 Hz limit cycle, position 158.9–162.6°, speed ±100 rpm, i_q ±450 mA. The friction feedforward (6–9 mNm in
  the direction of motion above 10 rpm) pumps the small oscillation, where the real friction is lower, and the
  hold could not catch it (entry only below 20 rpm). Now: back into the hold after 0.15 s within 2.5° of a detent
  at any speed (30 mNm deflect the profile 3.4°, so a pushing hand stays out), and no friction feedforward within
  2.5° of a detent. Bench at rest after the change: held, i_q −59..−13 mA, speed ±2.5 rad/s, position steady.
- Bench (user): still shaking sometimes. Read live: the end of a shake in the torque profile at detent 1 (78.5°,
  −84 rpm), then held for 8 s. The shake reaches past the 2.5° window (earlier −1.1..+2.6°), so the 0.15 s timer
  kept restarting and the hold never caught it; the shake itself is the stiff profile spring (0.56 Nm/rad, 24 Hz)
  on the 1 ms speed. The hold now gives the hardness on a detent, so the profile is softer again: peak 50 mNm at
  0.2 of the spacing (16°, 0.28 Nm/rad, 17 Hz), fall to 15 mNm by 0.35 (28°). Hold entry within 4° (30 mNm deflect
  the profile 6.6°, a pushing hand stays out), exit beyond 5° (10° in the first 0.2 s, while it settles), no
  friction feedforward within 4°. Sim: 15 mNm held at 0.0°, 30 / 45 mNm leave it (6.7 / 11.5°) and return into
  the hold, 60 mNm pushes step one detent. Bench at rest: held, i_q 22–49 mA, position steady.
- Bench (user): one position still shakes a little. Read live: held in position mode the whole time, the hold
  itself hunting ±0.06° at ≈ 12 Hz, i_q −80..+60 mA within 10 ms (quiet hold: a 27 mA spread). Apps 2/3 use the
  same loop; likely the target sits on an unstable point of the 24-per-period slot cogging (1.36° mech), which
  cannot be compensated sensorlessly (P4.3). Now the knob measures hunting in the hold (mean |torque − 0.1 s
  low-pass|, `demo show`); above 2 mNm for 0.5 s with no hand load (slow torque within 5 mNm of the hold's own)
  the target moves +0.68°, then −0.68, +1.36, −1.36° (half a slot period). A first version without the 0.5 s and
  hand conditions moved the target on every touch and load step (sim). Bench idle: hunting 0.2–0.5 mNm, no move.
  The shaking state itself was not reproduced after reflashing: its hunting level is still to be checked against
  the 2 mNm threshold.


#### PWM 36 kHz

- 2026-12-02: the HF injection tone sits at f_PWM/2 (the injection sign flips every FOC cycle), 10 kHz at 20 kHz PWM.
  With the Z5.3 timing (entry up to 12–13.5 µs after the peak, run ≤ 21 µs, end ≤ 34.5 µs) the binding limit is the
  duty latch at the next peak, not the CPU share: ≈ 26 kHz at most. Removing the entry jitter is the lever:
  - `CONFIG_PMSM_POWER_STAGE_STM32_ZLI` (default y, selects `ZERO_LATENCY_IRQS`): the ADC interrupt is a direct
    zero-latency vector (`IRQ_DIRECT_CONNECT(..., IRQ_ZERO_LATENCY)`, a plain `__ramfunc` handler; vector 32 points
    to SRAM, checked in the ELF). `irq_lock()` no longer masks it, so the driver's four `irq_lock` sections (enable,
    offset calibration, callback registration, timing readout) and power_stage_pwm's report mask the ADC NVIC line
    instead (`power_stage_stm32_cb_mask()`/`_unmask()`, nesting-safe, also from the callback). The callbacks
    (motor, hfi_bench, power_stage_pwm) use atomics and register writes only; STM32 GPIO set/clear are BSRR writes.
  - `ps timing` gains `late`: the ISR clears the TIM1 update flag at entry (set at every peak, RCR = 1); set again
    at exit means it ended after the next latch. Must stay 0.
  - Budget rule: end before the next peak (`late` = 0) and < 80 % of the period (was < 50 %; the 1 kHz motor
    thread, shell and UART need little).
  - motor_basic (and motor_demo, which includes it) and hfi_bench on nucleo_c542rc: `pwm-frequency-hz = 36000`
    (ARR 2000 at 144 MHz, T_s 27.8 µs), `max-duty-permille = 910` (keeps the 2.5 µs low-side window of 950 ‰ at
    20 kHz). Expected: entry ≈ 2 µs, run ≈ 21 µs (75 %), end ≈ 23 µs, ≈ 4.5 µs before the latch.
    power_stage_pwm stays at 20 kHz (BRINGUP stage 2 scope numbers).
  - Speed average: the window cap was 128 cycles (6.4 ms at 20 kHz); at 36 kHz that is 3.6 ms and the 6·f_e
    cancellation would be cut below ≈ 255 rpm instead of ≈ 140 rpm. Now capped in time (`FOC_OMEGA_AVG_T_MAX`
    6.4 ms, history 256 cycles, +0.5 KiB RAM): unchanged at 20 kHz (sim tests), the same window at 36 kHz.
  - All gains are in Hz and discretised with T_s from the power stage, so they need no change. `motor_trace.py
    analyse` takes `--f-pwm` (default 36000; earlier traces 20000).
  - Expected at 36 kHz, V_h 1.5 V: Δi per period × 0.56, angle noise × 1.34 (0.92 → ≈ 1.2° el, between the 1 V and
    1.5 V rows of Z5.3); V_h ≈ 2 V restores it with still less HF ripple current than 1.5 V at 20 kHz. Dead time
    ≈ 250 ns per edge is 0.9 % of the period (was 0.5 %). L_d/L_q were measured at 10 kHz; eddy currents may lower
    them at 18 kHz.
- 2026-12-02 (bench, motor_basic with HFI 1.5 V, 24 V, no load, 3 s windows): 35.8 k interrupts/s.

  | | Entry | Run mean / max | End max | late |
  |---|---|---|---|---|
  | Stopped | 1.77–1.90 µs | — / 7.0 µs (25 %) | 8.8 µs | 0 |
  | 0 rpm (HFI) | 1.77–1.90 µs | 21.0 / 21.2 µs (76 %) | 23.1 µs (83 %) | 0 |
  | 150 rpm (blend) | 1.77–1.90 µs | 21.0 / 21.3 µs (77 %) | 23.1 µs | 0 |
  | 400 rpm (EMF) | 1.77–2.27 µs | 20.6 / 21.3 µs (77 %) | 23.1 µs | 0 |
  | Window with `motor start` | 1.77–1.88 µs | — / 23.9 µs (86 %) | 25.7 µs (93 %) | 0 |

  Entry jitter gone (was 1.9–13.5 µs); ≥ 4.7 µs before the latch in steady state, 2.1 µs in the start cycle.
- Found by the new `late` counter: every `motor start` first gave 3–5 late interrupts, one run of 74 µs. A DWT
  window around `foc_cycle_step` (temporary) put 9776 cycles in the first cycle out of STOP: `reset()` cleared the
  speed-average history with a loop GCC turns into `memset`, and picolibc's `memset` in this build is a byte loop
  in flash: 1032 bytes ≈ 7400 cycles. At 20 kHz (520 bytes, ≈ 3700 cycles ≈ 26 µs) this start cycle probably ran
  late as well, unmeasured. Fix: the history is no longer cleared; `th_n` counts the entries written since the
  reset and older ones read as 0, identical results. Also `flip()` no longer rotates the history (258
  `foc_wrap_pi`): the history is kept in a frame without flips (`th_rot`, 0 or π), O(1). After the fix: 0 late in
  three starts; the start cycle is the worst at 23.9–24.3 µs, probably the first step plus `power_stage_enable()`
  from flash (320 cycles, GPIO via the driver API).
- motor status `late` (motor-thread periods) rises by ≈ 6 per start: the start holds the motor lock through the
  offset calibration (256 PWM periods ≈ 7 ms). Not the ISR; the same before (≈ 13 periods at 20 kHz).
- Open, bench: tone by ear and angle noise against the AS5600 at 1.5 / 2 V (`zs vh`), `hfi sweep` for L_d/L_q,
  STSPIN830 temperature, the v3 acceptance runs.

## Side feature: sounds through the stopped motor

#### S1 excitation API and sound sample

- 2026-12-02: `motor_excite_start(dev, fn, user)` / `motor_excite_stop()` (`CONFIG_PMSM_MOTOR_EXCITE`): with the
  sequencer in STOP, `on_sample()` runs a **separate** current loop (own `foc_current`, gains from R, L and
  `excite-bandwidth-hz`, default 1 kHz) on a fixed axis with i_q = 0 and the d reference from an application callback
  called every PWM cycle (clamped to max-current, NaN → 0). `foc_cycle`/`foc_seq` are untouched: they stay in STOP and
  keep reporting. Own fault checks (OC, OV, UV, break) end the excitation (`motor_status.excite_faults`), the motor
  does not go to FAULT. Axis: the frozen PLL angle (the last d-axis estimate; after an HFI hold the real d axis,
  |i_q| < 10 % of |i_d| in `test_d_axis_after_hold`), 0 at boot. Synthesis lives outside the library
  (`samples/motor_basic/src/sound.c`, shell `sound`).
- Rotor-still gate: the outputs are off in STOP, so a coasting rotor is not observed. Accepted when the speed at the
  stop was below `CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM` (5), or `CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS` (3 s) passed.
- Tracking (sim, 1 kHz loop): 0.5 A at 100 Hz within 10 %; at 1 kHz the peak is 0.25–0.6 A (first-order roll-off plus
  the duty delay), so tones above ≈ 1.5 kHz come out noticeably quieter. (Wrong, a sampling artefact: see S2.)
- Rotor motion off the d axis (sim, J = 6e-6, the old estimate; the measured 2.4e-5 makes all of it 4× smaller):
  - An abrupt square-wave start at 1.4 A, 800 Hz, axis 1 rad el off: the frictionless rotor kept a **mean speed**
    (moved 2 rad in 0.2 s): the first half period's impulse is not cancelled. A 5 ms attack removes it
    (0.16 rad left). Hence the per-note attack/release (3 ms) in the synth and the advice in `motor.h`.
  - What was left is a second-order mean torque: the wobble θ ≈ −K_t·i/(J·ω²) times the current gives
    ⟨T⟩ ∝ K_t²·pp·⟨i²⟩·sin 2φ/(J·ω²), towards the axis (≈ 1.6 mNm at 1.4 A, 800 Hz). Vibration defeats the bearing
    friction (dithering: 2.1 mNm Coulomb acts like a viscous term while the rotor shakes), so the frictionless and
    the friction-only sims both let the rotor align with the axis (moved exactly the 1 rad el offset). The detent
    spring (8 mNm at 2·f_e, ≈ 0.18 Nm/rad mech) holds it: 0.3 A, 1 kHz → < 0.002 rad; 1.4 A, 400 Hz → 0.038 rad
    (2.2°, the ⟨T⟩/k estimate), back when the sound ends.
- Sample (native_sim): `sound play powerup` → i_d ≈ −0.085 A at a random instant, rotor at 0 rpm; refused while
  running (-EBUSY) and right after a stop from 300 rpm (-EAGAIN). nucleo_c542rc build: 98 kB flash, 54.7 kB RAM.
  Not tried on hardware yet.

#### S2 a sound per demo

- 2026-12-02: synth moved to `samples/common/sound` (API `sound_play()`, `sound_playing()`; shell `sound`), used by
  motor_basic and motor_demo. Five demo tunes: speed (two revving glides), position (ping ping PIIING), multiturn
  (five rising whoops), knob (three clicks, a low thud), freewheel (swoop up, long glide down). motor_demo on a switch:
  `motor_set_speed(0)` (with HFI a position ramp: brakes and holds), wait until |speed| < 8 rpm for 30 ms (≤ 3 s),
  `motor_stop()`, the sound, `motor_start(0)`. `CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM=10` in the demo (hold jitter). Sim:
  five switches in a row, each back in RUN, no sound refused.
- Found: `motor_start()` right after the end of a sound failed with -EBUSY: the excitation's outputs go off only in the
  next interrupt and the offset calibration refuses while they are on. `motor_excite_stop()` (and `motor_stop()`
  ending an excitation) now wait for the outputs to go off (≤ 10 ms).
- Found: the S1 claim "1 kHz comes out at 0.25–0.6 A" was a measurement artefact: the test sampled the plant at kernel
  ticks, in step with the cycle batches (fixed phases). Recorded every cycle inside the source: 0.5 A in gives
  0.50 / 0.47 / 0.47 / 0.51 / 0.55 A at 0.1 / 0.5 / 1 / 1.5 / 2 kHz: flat to twice the loop bandwidth (slight peaking
  from the duty delay). The test now records per cycle.
- `tests/motor` `motor_position::test_shell` matched "pos     90." as text; with the excitation suite in front the
  sim's sense-noise sequence shifts and it read 89.9: now a numeric check (±0.5°). Also `CONFIG_SHELL_LOG_BACKEND=n`
  there: a late log line in the dummy shell redraws the prompt and cuts the captured output.
- `samples/motor_demo/doc/motor_demo.pdf` (`scripts/gen_demo_pdf.py`, reportlab): one A4 page to print next to the
  demo.

## Experiment: motor housing as a touch button (branch feature/touch, 2026-12-02)

Idea (user): the bridge edges charge the winding-to-housing capacitance; touching the housing with the body tied
to the board ground gives that charge a return path outside the shunts, so i_a + i_b + i_c ≠ 0.

- **Setup:** 24 V, AS5600 unplugged (it adds ≈ 150 pF from the windings to ground: 600 → 450 pF measured
  windings-to-housing at 600 Hz). Driver: `power_stage_sample.i0` = sum of the three sampled currents before the
  rebuild. `samples/hfi_bench` `cm`: probe = all legs at one duty (no torque, full-V_bus common-mode edge), the
  duty sets the time from the falling edge to the sample ((1 − d) · 25 µs).
- **Noise:** i0 sd 2.65 mA per sample (≈ 1.6 LSB); 1 s mean ± 19 µA, but offsets differ ±0.5 mA between
  calibrations and wander ≈ ±0.3 mA over 10 s.
- **Housing floating:** i0 flat (within the offset scatter) from 2.5 to 24 µs after the edge; −4.6 mA at
  1.25–1.5 µs (edge transient without any housing path).
- **Housing wired to GND:** extra −2.2 mA at 1.25 µs and −2.1 mA at 1.75 µs, ≈ −0.5 mA at 2–2.75 µs, nothing from
  3.25 µs on. Sign as expected (falling edge: the capacitance discharges out of the motor through the low sides).
  ≈ 4 nC of the 10.8 nC per edge returns within ≈ 2 µs.
- **Touch, other hand on a GND pin, probe at 95 % (1.25 µs), 100 ms blocks, 60 s:** released −5.92 mA
  (sd 0.17, 220 blocks), touched −8.55 mA (sd 0.16, 102 blocks): step −2.6 mA ≈ 16 sd, 0/322 blocks misclassified,
  response within one block. As large as the hard wire: the body path is low-ohmic within the 2 µs window.
- **Open:** without the hand on GND (body to earth only; not testable for now, the user accepts the hand on
  GND as the setup); shorter blocks (latency); while the motor runs (the
  normal sample is ≥ 2.5 µs after an edge at most duties, so a probe edge or an extra ADC trigger is needed).
- **Probe inside the running drive (`cm every <n>`, zs only):** instead of zero-vector probe periods (they would
  drop a period of voltage: Δi = e·T_s/L, ≈ 44 mA at 50 rpm, ≈ 0.9 A at 1000 rpm, plus an HFI glitch), the
  duties of every n-th period are shifted up until the highest is at max_duty. Same phase-to-phase voltages (the
  observer sees duties through the Clarke transform), last falling edge 1.25 µs before the sample. The shifted
  duty shows in the sample two periods later (bin 2 of 4: −4.1 mA vs +1.5 mA in the others, zs at 0 rpm).
  Shifting every period at 300 rpm: speed 289–318 rpm in snapshots vs 291–313 without, i_q alike; i0
  −8.6 mA, sd 7.7 mA (3.3 unshifted): the other legs' edges move with the voltage vector. Touch at speed not
  tested yet.
- **Touch while zs holds at 0 rpm, every period shifted (100 ms blocks, 60 s):** step only −0.70 mA (released
  −5.63, sd 0.23; touched −6.33, sd 0.24) ≈ 3 sd; 200 / 500 ms blocks 3.2 / 3.7 sd. Cause: only the last leg's
  edge (V_bus/3) falls 1.25 µs before the sample, the others ≥ ≈ 1.5 µs earlier (HFI and current-loop duty
  spread), where the touch current has mostly decayed: ≈ 1/3 of the probe's 2.6 mA.
- **Noise:** red, below ≈ 2 Hz (20 ms blocks of the plain probe: sd 0.24 mA against 0.13 white; most power
  < 0.5 Hz). Not ADC offset drift: the difference to the unshifted neighbour periods (`d_mA`, every 2) only
  goes from 0.21 to 0.18 mA per 100 ms. A causal step detector (200 ms against the mean 1.0–0.5 s before) on
  the zs capture: touch steps −0.58 … −1.15 mA, quiet steps up to ±0.77 mA: overlapping, not a reliable button.
- **Decision (user):** button only at standstill, as a gesture (double tap), for browsing the demos; holding the
  motor must not trigger. Duty shifting and the slow step detector at speed dropped (4 false touches in 3 min
  without touching at ±0.35 mA).
- **Zero-vector probe periods in the library:** `foc_cycle_probe()` makes the next step write max_duty on all
  legs, recorded as applied (observer sees 0 V), HF injection paused without advancing the square wave
  (`foc_hfi_pause()`). zs.c requests it every n-th period below 20 rpm. First version made the HFI angle drift
  (sim: 62° el in 0.5 s, bench: OC trip at 0 rpm): on the paused sample the PLL took HF weight 0 and followed the
  EMF alone. Keeping the weight with no error still left −11° el and a +12 rad/s el speed bias (the stale
  injection axis in the PLL's external error). Fix: no PLL step on a paused sample. Sim (salient plant, every
  4/5/7): angle error 1.9–2.5° el against 2.2–2.3° without probes; new `zs probe self-check` in sample.yaml.
- **Bench, zs at 0 rpm, every 5:** stays in RUN; bin 2 (probe) −7.0 mA, other bins ≈ 0 … +1 mA. Probe-sample noise
  sd 3.7 mA (2.65 without the drive) and per 20 ms block 0.66 mA (white 0.41), barely better at 100 ms (0.44):
  20 ms blocks at 1.2 mA gave 23 false touches and 2 false double taps in 120 s. Raw capture (`cm dump`): i0 of
  the probe samples follows the phase currents, ≈ −0.27 / −0.34 mA per 0.1 A on α / β (the edge moves with the
  current through the dead time), a linear fit leaves 2.3 mA per sample, 0.28 mA per 20 ms block.
- **Detector v2 (`cm button`):** 40 ms blocks, released level modelled as c + k_α i_α + k_β i_β by recursive least
  squares (5 s memory, frozen while touched), touch below −1.2 mA, release above −0.6 mA, 2 blocks debounce;
  double tap = two touches of 80–600 ms, gap ≤ 700 ms, no third within 400 ms. 60 s without touching: no event,
  lowest residual −0.86 mA. Touch amplitude with the drive running not measured yet.
- **Rebased on feature/sound (36 kHz, max duty 910 ‰, zero-latency ADC interrupt):** the probe edge is again
  1.25 µs before the sample, 7.2 kHz probe samples at every 5. zs at 0 rpm: bin 2 −2.1 mA against +1.2 … +2.0 mA
  in the others, per-sample sd 5.8 mA. ISR (`ps timing`, steady 4 s at 0 rpm): feature/sound 21.2 µs mean /
  21.7 µs max (78 %); first rebased build 22.3 / 22.8 µs (82 %, over the 80 % rule). Bisected: lib and driver
  changes cost nothing, the per-cycle hooks in the sample ≈ 0.7 µs (atomic_t accessors with barriers, two
  out-of-line calls). Inline hooks on plain volatile words, stats only on the probe-bin samples: 21.5 / 22.2 µs,
  with probe + stats 20.7 / 22.3 µs (80 %), late 0. Moving the sample's callbacks to SRAM did not help. Rest in
  FEATURES.md (user: postpone).
- **Touch with the drive holding (36 kHz, 60 s with a known sequence):** a long touch shifts the probe samples by
  −1.7 mA (−4.44 → −6.14 mA, block sd 0.92 / 0.55) with the current unchanged. Taps on the rotor (the stator is not
  reachable) are short (80–120 ms) and push the rotor: `ia` +9 … +20 mA, which through the current dependence
  (≈ −0.25 mA per mA) moves i0 by −3 … −5 mA; the touch part is hidden. Two of three double taps stand out only
  through that current transient.
- **Decision (user): dropped.** Common-mode touch sensing works for a held touch but not for taps; demos are now
  selected by a double knock detected from the drive's own response (motor_demo). The code is removed again (the
  branch's code equals feature/sound); it is in commit ab11452 ("Touch on the motor housing ...") on feature/touch.
- **Knock detection in motor_demo: does not work.** `demo log <s>` records min / mean / max of `i_q` and of the fast
  speed every 10 ms. App 2 (position hold), 70 s with a known sequence: double knocks give 15–21 mA in the
  high-passed 10 ms mean of `i_q` against ±5–15 mA quiet noise (the second knock of a pair does not stand out),
  one single knock 59 mA; nothing usable in the speed. Within 10 ms `i_q` spreads over 100–185 mA (HF injection
  ripple) and the fast speed over ±5 rad/s. The noise is real control activity (position loop on the HFI angle),
  not ADC resolution (1.6 mA per LSB, ≈ 0.1 mA after 10 ms of averaging). Turning the rotor by hand is
  unmistakable (800 mA current limit within 1 s); a double-twist gesture was considered and not done (user).
- **Status:** neither touch method is in use; demos are switched by the B1 button only. `demo log` stays as a
  diagnostic. motor_demo's main stack is now 2 KB (1 KB overflowed with the recorder inlined into main()).
- **Triple twist (motor_demo, `src/twist.c`):** a first rule (each twist ≥ 12° out and back within 4°, 60–700 ms,
  ≤ 0.8 s apart) caught none of 9 bench gestures: real twists are fast swings of 30–100°, ≈ 0.25 s each, coming
  back only to 13–25° between them (knob: sometimes into the next detent), the whole gesture ≈ 1 s. Rule now: a
  swing leaves the gesture's start by > 25° and ends back within max(40 % of its peak, 12°); a swing > 0.6 s or a
  gesture > 1.5 s restarts; the third swing triggers. Recorded sessions (4 × 40 s, apps 2, 4, 5, 1, `demo log`
  with position): 9 of 9 gestures, no trigger during a 2 s hold, knob play through detents, spinning / stopping /
  rocking in zero friction, pot-driven spinning and grabbing the spinning rotor (offline replay of the C code
  equals the Python model). Works in all five apps; B1 stays.
- **Triple twist, stricter (false positives on the bench when letting the rotor snap back):** real gestures start
  from rest, all three swings in the same direction (+50/+38/+47° …), 0.11–0.5 s each, swing starts 0.26–0.34 s
  apart (gesture 0.6–0.7 s). Rule now: rotor still (within 5° of where it stopped) ≥ 0.5 s before; swings on one
  side only (out > 25° on the other side ends the gesture); each next swing rises 25° above the lowest point since
  the last (a rotor stopping at 30° after an 87° swing counted twice before); swing 80–600 ms; swing starts ≤ 0.5 s
  apart and within 1.0 s. Snap-back sessions (2 × 60 s, position and knob, many push-and-release of all kinds):
  no trigger; three same-direction knob flicks 0.56–0.73 s apart triggered with the 1.5 s window, not with the
  rhythm limit. All recordings replayed: 9 of 10 gestures from rest (the miss: a third swing of only 27°), the
  grab of a spinning rotor no longer counts.

## Follow-up: position-loop noise

#### Position speed filter

- 2026-12-04 (user: audible noise at hold in position control). Cause, from the P4.2 bench numbers: i_q sd at hold
  0.038 A; the speed PI's K_p = J·ω_c/K_t = 2.4e-5 · 2π·25 / 0.158 = 0.024 A/(rad/s), so ≈ 1.6 rad/s mech of feedback
  noise, which is what σ ≈ 0.7° el of PLL angle noise per 1 ms sample gives through the angle difference
  (√2·0.7°/11/1 ms). The position term (K·e) adds ≈ 10× less. A linear model of the 1 kHz loop (rigid rotor, white
  angle noise; scratch) gives 43 mA (bench 38), 88 % of it above 200 Hz: the hiss. The v2 `speed-filter-hz` acts on
  `omega_f`, which the position loop does not use.
- Model, first-order low-pass on the speed feedback (i_q sd / 2° step overshoot): off 43 mA / 17.4 %; 300 Hz 35 / 16.9;
  200 Hz 28 / 16.7; 150 Hz 24 / 16.4; 100 Hz 19 / 16.8; 70 Hz 15 / 18.9 (the lag starts to show). Second order
  150 Hz 16 mA / 16.6 %: not worth the extra state. Chosen: first order, 100 Hz (≈ 4× the speed loop).
- Core: `foc_seq_cfg.bw_wfb_hz`, `foc_seq.a_wfb` (exact pole, 1 = off) and `w_fb` (filtered; `w_meas` stays the raw
  mean), `foc_seq_set_speed_filter()` (keeps the state). The speed PI and the detent angle advance use `w_fb`; current
  mode tracks it (bumpless return); RUN entry starts it at 0. Device: `position-speed-filter-hz` (default 100),
  `motor_set_speed_filter()` (-EINVAL, -ENOTSUP), shell `motor filter <hz> [device]`; hfi_bench: 100 Hz,
  `zs gains … <filter>`.
- Sim (`sim_position`, 25 / 20 Hz, 2 mA sense noise, detent): new `test_hold_noise`: i_q sd at hold, 1 s, 45.9 mA
  off → 16.9 mA at 100 Hz (37 %). Other scenarios with the filter: 1 / 30 rpm lag 1.32 / 2.32° (was 1.23 / 2.33),
  load steps 10.47° (10.2), with detent feedforward 30 rpm 0.26°; moves, hand tests, repeatability, parameter errors
  pass unchanged. Unit tests: filter response, run-time off, non-finite set (cfg field and setter).
- Not tried on hardware yet: by ear and `zs hold 2` (i_q sd), then `motor filter` 50…150 for the quietest setting
  that keeps `zs step` overshoot ≤ 10 %; then whether a speed loop above 25 Hz becomes quiet enough (FEATURES, bench
  vs sim speed-loop limit).
- 2026-12-04 (bench, motor_demo, filter 50 Hz, 2.5 V): still audible. The phone spectrum showed a hump around 100 Hz
  and fixed lines at ≈ 550 / 770 / 1300 Hz; turning the rotor away and letting it return made it quiet.

#### Hold oscillation and notch

- Per-cycle traces (`motor trace 9`, 4 kHz, 1024 samples) in the motor_demo build with `CONFIG_PMSM_MOTOR_TRACE`.
  Found first: the trace dump printed i_d / i_q with `fmt(…, 4)` and `fmt()` had scales for 0–3 decimals only: read
  past its table, garbage values (fixed: scale 10000 added).
- The "quiet" state after a push: i_q = −0.800 A = i_max, rotor 2.4° mech from the target, speed 0: the loop was
  saturated, not quiet (the angle estimate under full current is off; not followed up).
- A loud state with i_q mean ≈ 0 (crosses zero half the time), rotor ±20–28 rpm: a narrow line whose frequency moves
  with the speed-feedback filter: off ≈ 95 Hz (sd 35 mA), 100 Hz → 78 Hz (41 mA), 50 Hz → 62–66 Hz (54–57 mA). A
  frequency that moves with the filter points to loop phase, not a fixed resonance. With a steady load (i_q −65 mA)
  the same hold showed only a small 90 Hz line (sd 10 mA).
- Notch (biquad on the speed-PI output, run-time `motor notch`) at 95 / 40 Hz and 80 / 60 Hz: in the states that
  could be reproduced (i_q ≈ −34 mA, broadband noise) no measurable change (sd 18–19 mA either way); the oscillating
  state did not come back to test against. Removed again (user).

#### Hold hiss

- Broadband noise at hold is the main annoyance (user). i_q sd at hold (two recordings each, agreeing within ±1 mA):

  | V_h | Gains | Filter off | 100 Hz | 70 Hz | 50 Hz |
  |---|---|---|---|---|---|
  | 2.5 V | 25 / 20 | 20 mA | 9.3 | 7.8 | — |
  | 2.5 V | 18 / 15 | 13.6 | — | 5.2 | 4.2 |
  | 4.5 V | 25 / 20 | 9.0 | 5.0 | 3.8 | — |
  | 4.5 V | 18 / 15 | 7.0 | — | 2.7 | 2.4 |

  hf_eps sd 2.3 → 1.2° el from 2.5 to 4.5 V (∝ 1/V_h). The i_d sd (1.5 mA) is the measurement floor. (A first sweep
  was void: the flash had failed silently and the old firmware ran.)
- Sim (`sim_position`) with 18 / 15 Hz: 1 / 30 rpm lag 4.38 / 3.62° (was 1.32 / 2.32), load-step deviation 19.3°
  (10.5), snap-back overshoot > 5°: fails the v3 targets. 25 / 20 Hz with the 70 Hz filter: 1.37 / 2.29°, 10.86°,
  snap-back passes, hold i_q sd 45.9 → 13.3 mA (`test_hold_noise`). Decision (user): 4.5 V, 25 / 20 Hz, 70 Hz filter
  in the motor_basic / motor_demo overlay (bench 3.8 mA, quiet). The binding keeps the filter off by default.
- Code now: `foc_seq_cfg.bw_wfb_hz` / `foc_seq_set_speed_filter()` (as in the position speed filter entry above),
  `foc_seq_set_gains()` (speed PI from J / K_t, integrator kept; position gain), device `motor_set_speed_filter()`,
  `motor_set_gains()`, shell `motor filter <hz>`, `motor gains <speed> <pos>`; the 100 Hz binding default of the
  first entry is now 0. Tests: unit (filter response, gains, non-finite), device (`test_filter_and_gains`), sim
  (`test_hold_noise`).

#### Demo stack overflow

- motor_demo (bench build with the sounds of feature/sound) sometimes stopped on an application switch: shell silent, motor coasting. Live registers (pyOCD, no
  halt): ICSR VECTACTIVE 6 (UsageFault), PSP exactly at the bottom of `z_main_stack` (1024 bytes, PSPLIM stack
  guard); motor state frozen, TIM1 duties all 50 % (no current). The switch (stop, sound, start with offset
  calibration, a log message) runs in main; static frames main 312, motor_start 160, ps_stm32_calibrate_offsets 208
  bytes, plus FPU exception frames. `CONFIG_MAIN_STACK_SIZE=2048`; after 10 switches `kernel thread stacks`: main
  peak 1032 / 2048 bytes (so 1024 did overflow), all others ≤ 36 %.
- `late` counted 24 → 128 over those 10 starts: the known motor-thread periods lost to the offset calibration at
  each start (LOG.md, PWM 36 kHz), not the ISR.

## v4: touch on the motor housing (2026-12-05)

T0 bench feasibility (housing voltage as a touch electrode, circuit B); plan in PLAN.md.

Idea (user): touch without the second hand on GND, with board GND bonded to earth. Instead of measuring a return
current, the housing is treated as a floating node on a capacitive divider (C_wh to the windings, stray to GND); a
touch adds the body's capacitance to earth and lowers the housing's swing. Proposed front end (not built): 47 pF C0G +
22 kΩ tap from the stator into a BAT54S charge pump, R_L 47 kΩ ∥ C_L 47 nF, 1 kΩ to PA4 (ADC1_IN4, morpho CN7-32,
free on the IHM16M1 since R39 is not fitted), read as an aux channel in the 1 ms loop (no ISR change).

- **Body to earth (multimeter, thumb to the socket's PE pin):** 100 pF in shoes, 300 pF in socks (tiled floor on
  concrete). Board GND to PE: megaohms, so the USB/PC does not earth the board here; a wire to PE was added for the test.
- **Multimeter on the housing is useless for this:** no capacitance reading to PE (motor running or not); DC 106 mV
  released / 95 mV touched. The meter averages the 36 kHz swing and its 10 MΩ holds the housing at DC.
- **Scope (Hantek 2D72, 5 V/div, 10 µs/div, clip on board GND, tip on the housing; 24 V, motor running, board earthed;
  read from photos, ±5 %):** three V_bus/3 common-mode steps each way per 28 µs period, as expected. Housing swing
  ≈ 20.7 Vpp released (ratio 0.86 of V_bus, probe ≈ 15 pF included), ≈ 18.6 Vpp light touch (−10 %), ≈ 16.7 Vpp
  pressing hard (−19 %). As capacitance added to the divider (C_wh = 450 pF): +60 pF light, +125 pF hard. No visible
  settling after the steps at 10 µs/div: the floor path is fast compared with the period.
- **Finding:** the change depends on finger pressure: the skin contact acts as a series capacitance, so a light
  touch gives about half the effect of a firm one. Through the proposed front end, predicted ≈ 1.48 V released,
  1.33 V light (−185 counts), 1.15 V firm (−410 counts), against ≈ 2 counts of ADC noise.
- **Open:** Vpp by the scope's own measurement instead of photos; a quick tap (≤ 100 ms) on the rotor; the same
  test with the board unearthed for comparison.
- **Correction: the board was already earthed for AC.** Without the extra earth wire the touch works just as well. The
  megaohm reading only shows there is no DC path; the laptop charger couples the USB ground to its earth pin through
  its Y-capacitor (nF, far above C_body), which an ohmmeter cannot see. So B needs an AC path from board GND to earth
  of ≫ C_body (≥ ≈ 1 nF), not a wire.
- **Charger unplugged (laptop on battery):** the swing still drops on touch (the loop closes through the system's own
  capacitance to earth, the bench PSU's included), but the whole trace moves up and down slowly, presumably 50 Hz
  mains coupled onto the floating system. For the planned C_m tap this is a slow shift that the diode clamp follows:
  ≈ 7 mV at the output per 10 V of hum at 47 pF, removed by 20 ms block means. Hum amplitude and touch size on
  battery not measured yet.
- **Decision (user):** circuit B goes ahead as v4 (PLAN.md). A double tap on the housing switches the application and
  replaces the triple twist, whose code is removed in T4.1; the twist and knock work stays recorded above in
  "Experiment: motor housing as a touch button". B1 stays.

#### Demo switch during the startup: sound delayed 3 s

- **Symptom (bench):** switching the motor_demo applications quickly, the sound sometimes starts only after a few
  seconds, or not cleanly.
- **Reproduced on native_sim** (`demo pot 950`, `demo app 1` every 0.58–0.9 s): a switch that lands while the
  sequencer is still in HF_LOCK (or POLARITY, ALIGN, I/f) skips the hold at 0 in `stop_still()`, which only brakes
  from RUN. The stop then records the speed estimate of that moment as the coast-down speed: −248 rpm in HF_LOCK, the
  PLL still locking with the rotor at rest. Above `CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM` (10), so
  `motor_excite_start()` returns −EAGAIN for the full `CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS` (3000 ms):
  `play_sound()` waited 3006 ms. Switches from RUN waited 0 ms.
- **Fix (sample only):** `stop_still()` first lets a startup in progress reach RUN (at most HOLD_MS), then holds at 0
  and stops as before. The motor library stays conservative: a stop from an unobserved speed still counts as coasting.
- **Result (native_sim, 15 switches 0.58–0.9 s apart, 4 of them in HF_LOCK/POLARITY):** every sound started at once
  (0 ms retry), 36–100 ms from the switch in HF_LOCK/POLARITY, 36–240 ms from RUN. Not yet checked on the bench.

#### Demo switch hangs on the bench: noisy speed at standstill

- **The startup fix above did not help on the bench** (user). Instrumented build, `demo next` every 300 ms over the
  shell (same path as the button): most switches took **6.3 s**: the hold at 0 ran into HOLD_MS (3.3 s, no 30 ms run
  below 8 rpm), then the stop was taken as coasting and the sound refused for another 3 s (60 × −EAGAIN). The
  first switches after boot were fine; once the rotor rested at another angle, every switch hung.
- **Cause:** at standstill under HFI the speed estimates oscillate with zero mean. In the noisy case, 200 ms into
  the hold: `st.speed` (omega_f) up to 39 rpm, `position_speed` up to 83 rpm, but the position change over 50 ms
  ≤ 4 rpm (quiet case: all three ≤ 3 rpm). The demo's still test and the motor's rotor-still gate both used one
  speed sample (the gate: |omega_f| at the stop against `EXCITE_STILL_RPM` = 10).
- **Fix:** the motor (`still_track()` in `motor.c`) keeps the PLL angle (turns + theta) at anchors every 50 ms
  while on and takes the mean speed over the last 50..100 ms at the stop; restarted on each controller state change
  (the polarity flip at RUN entry turns the angle by π), |omega_f| only if on for under a thread period. The demo
  holds until two 50 ms windows in a row have a mean speed (position change) below 8 rpm, so the motor's window
  sees only still rotor.
- **Result (bench, 24 V, 40 switches 300 ms apart, noisy and quiet rest angles):** hold 100 ms (150 ms after the
  speed demo braking from 180–210 rpm), every sound on the first try (0 × −EAGAIN), including stops with
  `st.speed` at 26 rpm. Switch to switch ≈ 0.9–1.4 s, set by the sound lengths. tests/motor, all samples
  (native_sim, native_sim/native/64, nucleo_c542rc build) pass.

#### Demo sound level

- The five application sounds at 1400 mA (`sound play <name> 1400`, motor stopped, 24 V; the excitation clamps at
  max-current, 1.4 A): all played, no excitation fault, bus 24.2 V. The user found them good, so
  `CONFIG_DEMO_SOUND_MA=1400` in the demo's nucleo_c542rc.conf (4.7× the 300 mA default, ≈ +13 dB). Estimate, not
  measured: above ≈ 1.5 kHz, 1.4 A needs about the full phase voltage at 24 V (ωL·I ≈ 11 V at 2 kHz), so the top
  notes have no headroom left; more than max-current would mostly raise the low notes.

#### Demo knob: always torque mode, dead band and hysteresis

- Review of the knob against its bench history (LOG.md, v3, "Knob detents harder…" to "…knob held in position mode on
  a detent"): every fix added state (position-mode hold, hand detection on i_q, re-entry timer, hunting detector,
  target shifts) around three causes. (1) The detent was picked by rounding: at the midpoint the angle noise flipped
  the torque between ±15 mNm; the 2° hysteresis constant was defined but unused. (2) At rest the spring and the ζ 0.7
  damping acted on the noisy HFI angle and 1 ms speed: 5 rad/s speed noise alone is ≈ 18 mNm of damping torque.
  (3) The position-mode hold that replaced it hunts on the slot cogging (1.36°).
- Now (`knob_step()`): torque mode only, the hold and its state are gone (`demo_in.torque` too). The present detent
  is latched and changes only `DEMO_KNOB_HYST_DEG` (3°) past the midpoint. Within `DEMO_KNOB_DEAD_DEG` (2°) of it no
  detent torque, the profile starts at the band edge (continuous). Damping ζ 0.7 on the drive's 10 ms speed in the
  band, blended to the 1 ms speed over `DEMO_KNOB_DAMP_FADE_DEG` (3°) past it. Above `DEMO_KNOB_RUN_RPM` (600) no
  torque along the motion, only braking (a guard; with ζ 0.7 the damping already brakes above ≈ 20 rad/s).
- Tried first: ζ 0.3 with the damping clamped to 8 mNm and none in the band. Rest quiet, but a 60 mNm 200 ms push
  into the end wall bounced back through two detents, and a steady 45 mNm load overshot the 50 mNm peak and ran
  to the wall. Then ζ 0.7 faded in from the band edge, none inside: with no Coulomb friction ("sim friction 0") a
  ±3.2° limit cycle across the band (12 rpm, ±7 mNm); the smooth-speed damping inside the band ends it.
- Sim (native_sim, "sim friction 2", `demo log`): at rest i_q 8–11 mA p-p, torque ±0.4 mNm (old hold: 256 mA p-p);
  friction 0: drifts < 1° within the band, ±1 mNm, 9–13 mA. Steady 15 / 30 / 45 mNm: 5.1 / 8.6 / 13.4°, back into the
  band. `demo kick ±60 200`: exactly one detent per push both ways, into either wall and back to the end detent;
  ±150 mNm 100 ms: through all detents, stops on the end detent; 100 mNm steady: 21° into the wall, back to detent 3.
  Every rest within 2° of a detent. Host check of `knob_step()`: ±2.5° noise on the midpoint, 20 000 steps, no
  detent change and a constant torque; NaN position → 0 Nm. Not yet on the bench.

#### T1/T2/T3: front end on the bench, read path, detector (2026-12-08)

- **Front end built (user) without R_m:** 47 pF tap straight into the diode pump, 47 kΩ ∥ 47 nF, 1 kΩ to PA4. First
  attempt showed a copy of the housing steps at the output (−0.2 … 4.2 V, clamped only at the bottom): no working
  47 nF / second diode at the probed node; fixed by the user.
- **Scope (Hantek 2D72 read over USB, ×10 probe on N, 24 V, drive holding):** V_out 1.56–1.62 V released, flat within
  ±2 mV over 60 s (0.5 s means); firm grip 1.263 V (−19 %), light one-finger touch 1.43 V (−8.4 %), back to exactly
  1.560 V; a hand next to the housing −2.5 %. Ripple ≤ 50 mV pp (scope resolution), spikes ≤ 0.3 V pp. Prediction
  was 1.48 V / −10 % / −19…22 %: V_out is ≈ 10 % high, which is part tolerance or edge ringing pumped without R_m
  (not separated).
- **Housing swing reading not usable:** the ×10 probe showed 26.2–26.7 Vpp in three ≈ 8.8 V steps at a 24 V supply,
  more than a divider can give; back-calculated from V_out it is ≈ 22.7 Vpp. Probe compensation suspected, to be
  checked on a phase terminal (must read 24 Vpp). The 1 MΩ ×1 probe on N lowers V_out by ≈ 4 %.
- **Decision (user):** the demo set-up stays without R_m and without ESD parts; both are noted for a real
  implementation (HARDWARE.md, FEATURES.md).
- **Read path (T2.1):** PA4 = `aux-adc-channels` index 1. At the ADC, motor at −430 rpm in the speed demo: 2046 counts
  (1.649 V, no probe), 7.7 counts sd per sample, 1.1 counts sd on 20-sample means; r = 0.945 ± 0.002 on the 20 ms mean
  (with 2 V_f = 0.5 V assumed). Touch read + detector step: 27 µs wall minimum, ≈ 50 µs typical, 107 µs maximum,
  with one or more PWM interrupts (≈ 21 µs each) inside: about 6 µs of thread time, not measured directly.
- **Loop period is 1.21 ms, not 1 ms** (`k_msleep(1)` plus the loop body, rounded to 100 µs ticks; it was not 1 ms
  before either): a fixed 20-sample window would be 24 ms and leave 16 % of 50 Hz hum. The moving mean now covers
  20 ms at the measured mean step.
- **Detector (T3.1) differs from the plan in two points:** a moving 20 ms mean evaluated every step, not 20 ms
  blocks (a tap is 80–120 ms: time resolution); and the event is reported at the release of the second tap with a
  400 ms lock afterwards, because waiting 400 ms for a third tap contradicts the 150 ms latency target. Baseline up
  in 0.5 s, down in 5 s.
- **Tests:** `tests/touch` 10 cases (tap lengths and gaps × light/firm, single tap, grab, hover,
  3–6 taps, 12/24/30 V, 3 % hum, drift, gate, step 0.5–5 ms, stuck, non-finite) pass on native_sim; the sample on
  native_sim switches the application on a double tap sent with `demo touch 100` / `0`, not on a 2 s grab.
- **Open:** taps on the bench (T2.2), the detector on recorded traces, r against speed and bus voltage, battery
  operation (T1.3), ISR timing (T4.2), the guide PDF.

#### T2.2 first recording: double taps against a hand turning the rotor (2026-12-08)

- **Recording (60 s, `demo touch log`, zero-friction demo, 24 V, charger plugged in, user):** two light and two firm
  double taps, a 6 s grab, a hand hovering, then the rotor turned by hand. Loop step 1.32 ms while recording.
- **Taps:** 58–89 ms long, 110–140 ms apart, 6.2–7.3 % (light) and 8.4–9.4 % (firm) below the baseline: short taps do
  not reach the −19 % of a grip. All four double taps detected. Firm taps on the free rotor spin it up to
  17 rad/s. Grab: −16 %, no event. Hover: at most −1.8 %, the baseline follows (0.9464 → 0.9399), no touch.
- **Problem: three false double taps while turning the rotor by hand.** The hand grips again and again: 20 touches
  of 75–420 ms, 150–700 ms apart. With the first rules (tap ≤ 600 ms, gap ≤ 700 ms) the pairs 266 ms + 320 ms gap,
  92 ms + 690 ms gap and 84 ms + 700 ms gap counted.
- **Rotor motion does not separate them:** 26–58 rad/s while turning against up to 17 rad/s for a real tap on the
  free rotor, and taps must also work at 300 rpm (31 rad/s).
- **Fix: timing.** Tap ≤ 250 ms, gap ≤ 300 ms, and the first tap must start after 400 ms without any touch (this
  replaces the 400 ms lock after an event). The C code replayed on the recording: exactly the four double taps.
  Margins on this recording: real taps ≤ 89 ms / gaps ≤ 140 ms; the closest false pair needs both a 266 ms tap and a
  320 ms gap.
- **Limits:** one person, one application, one session. Two quick flicks of the rotor after a pause are a double
  tap by these rules. Slow double tappers (gap > 300 ms) are not detected.
- The recording is a regression test: `tests/touch` `test_recorded_taps1` (`trace_taps1.h`, 177 kB, generated by
  `scripts/touch_log.py header`); `test_hand_on_the_rotor` is the synthetic version.

#### Grounding the housing: housing voltage against touch signal (model, 2026-12-08)

Question (user): ground the housing through a resistor and read the voltage across it with an op amp. How accurate
can that be, and what does lowering the housing's common-mode voltage cost? **Model only, nothing measured:**
`scripts/housing_ground_model.py` (C_wh 450 pF, C_s 26 pF from r = 0.945, 24 V, 36 kHz, three V_bus/3 edges each way;
the body as 1 kΩ in series with 36 pF for a tap and 125 pF for a grip). **Assumed: edge time 50 ns, body resistance
1 kΩ.** Both decide the low-resistance rows and must be measured before anyone relies on them.

- **The touch signal is the housing's common-mode voltage.** Windings → C_wh → housing → (C_s + body) is a capacitive
  divider; a touch changes the housing voltage by ΔC/C_total. A resistor R to GND makes it a high-pass with corner
  f_c = 1/(2π R C_total) (C_total ≈ 476 pF): below f_c the housing is held, and the touch is gone there too. Every dB
  taken off the housing voltage at a frequency takes at least the same off the touch signal at that frequency.
- **The charge through R carries no touch information:** each edge moves C_wh · V_bus/3 = 3.6 nC through R, touched
  or not (≈ 72 mA peak at 50 ns). So an amplifier followed by averaging (a rectifier and low-pass, or the ADC mean)
  reads a constant once R·C_total is below the edge spacing: 0.0 % for a tap from 2.2 kΩ down. Only the spike's
  height and its decay time R·C_total still carry the touch, so the reading has to be a peak detector or timed.
- **The amplifier is not the limit.** The present front end already resolves 0.05 % of the reading on a 20 ms mean
  (1.1 of 2046 counts) against taps of 6–9 %. What grows with a lower R are errors no gain removes:

| R to GND | f_c | Housing peak / rms (floating: 11.3 / 8.9 V) | Tap / grip, peak reading | Tap / grip, averaged reading | Peak reading moves without a touch |
|---|---|---|---|---|---|
| 1 MΩ | 0.33 kHz | 11.4 / 8.9 V | as now | −7 / −21 % | 0.6 % with the edge spacing |
| 220 kΩ | 1.5 kHz | 11.8 / 8.9 V | as now | −7 / −21 % | 2.7 % |
| 47 kΩ | 7 kHz | 13.0 / 8.7 V | as now | −7 / −20 % | 13 % |
| 10 kΩ | 33 kHz | 13.0 / 6.6 V | −3.5 / −8 % | −4 / −13 % | 58 % |
| 2.2 kΩ | 150 kHz | 7.8 / 2.6 V | −2.3 / −1.2 % | 0 | 137 % |
| 470 Ω | 0.7 MHz | 6.8 / 1.1 V | −3.2 / −4.3 % | 0 | 58 % with the spacing, −4 % with the edge time |
| 100 Ω | 3.3 MHz | 4.7 / 0.46 V | −2.6 / −3.6 % | 0 | −15 % with the edge time |
| 33 Ω | 10 MHz | 2.3 / 0.21 V | −1.4 / −2.3 % | 0 | −26 % |
| 10 Ω | 33 MHz | 0.72 / 0.07 V | −0.3 / −0.7 % | 0 | −29 % |

  "Edge spacing": the three legs' edges 0.2 µs apart (holding) against 3 µs (running), i.e. the motor voltage.
  "Edge time": 50 → 70 ns. The model's peak reading is an ideal peak detector and shows −4.7 / −10 % in the 1 MΩ row
  where the bench has −7 / −19 % (the body's series resistance lets the housing overshoot for ≈ 40 ns, which the
  real pump does not follow), so read the peak column as relative between rows.
- **Three regimes.** (1) R ≥ 1 MΩ: nothing changes, the housing still swings ≈ 22 Vpp; the resistor only defines the
  DC level. 220 kΩ already makes the reading follow the motor voltage by 2.7 %, a third of a tap: **this corrects
  FEATURES.md ("≥ ≈ 220 kΩ changes nothing"): use ≥ 1 MΩ.** (2) 1–50 kΩ: the worst of both. The housing peak is not
  lower (each edge still makes a full spike; peak-to-peak rises to 26 V), only the rms falls, and the reading depends
  on the edge spacing by tens of percent. (3) ≤ ≈ 100 Ω, where the housing is finally held (< 5 V peak, < 0.5 V rms):
  the spike height is R · C_wh · dV/dt, C_total cancels. What is left of the touch (−0.3 … −2.6 % for a tap) is the
  body's resistance in parallel with R, ≈ −R/R_b, unmeasured and dependent on the skin contact, against −15 … −29 %
  from a 40 % change of the edge time (which moves with phase current direction, temperature and V_bus). Against the
  present circuit (tap 7 %, largest disturbance a hovering hand at 2 %) that is 30–100 times worse in signal over
  systematic error, and not usable as a button. A reading timed after the edge has the same problem: 1 % needs the
  edge time known to 0.01 · R·C_total (5 ns at 1 kΩ), and the edges move by the dead time with the current sign
  (the reason the shunt-sum method failed, "Experiment: motor housing as a touch button").
- **A capacitor to GND is the clean trade, not a resistor.** C_g from the housing to GND keeps the divider
  capacitive at all frequencies: housing voltage and touch signal both scale by C_total/(C_total + C_g) and no
  dependence on edge spacing or edge time appears (≤ 0.2 % in the model). 1 nF: 3.7 V peak (7.3 Vpp), tap −2.4 %,
  grip −7.8 %. 4.7 nF: 1.0 V peak, tap −0.7 %, grip −2.3 %. 10 nF: 0.5 V peak, tap −0.34 %. Hover scales with the
  tap; the 0.05 % noise, the V_bus normalisation and the diodes' 2 V_f (≈ 4 mV/K) do not. Estimate: ≈ 1 nF (10 dB
  less housing voltage) still works with the present diode pump (V_out ≈ 0.5 V, tap ≈ 15 counts against 1.1 counts
  of noise); 4.7–10 nF (21–27 dB) needs the op amp (buffer and precision rectifier, since 2 V_f is then a quarter to
  half of the swing) and leaves the tap at 7–14 times the noise, with drift the open risk. C_g must be C0G, with
  ≥ 1 MΩ in parallel for the DC level.
- **For EMC:** grounding does not remove the common-mode current, it gives the 3.6 nC per edge a short known loop
  (housing → bond → board GND → bridge) instead of a floating plate at 22 Vpp with a 450 pF source. Emission-relevant
  content sits from 150 kHz up; holding the housing there needs f_c ≥ ≈ 30 MHz, R ≤ ≈ 10 Ω, where no touch is left.
  If the housing must be bonded solidly: a separate insulated touch electrode, or own narrow-band excitation
  (PLAN.md, "Not chosen").
- **Open, to measure before a design decision:** edge time at the phase terminal, loaded and unloaded; the body's
  series resistance (housing step response with and without a touch at ≤ 100 ns/div); one bench point each with
  1 nF and 4.7 nF to GND (V_out, tap size, hover, noise); emissions with the housing floating against bonded.

#### Detector v2: the released level moves; local reference and current gate (2026-12-08)

- **User, live:** many false positives and negatives with the rules above. Two more recordings (`demo touch log` in
  10 s pieces without a gap, all five applications switched with the button): 163 s of play without a double tap
  (280 touches by the old detector), 81 s with 38 double taps the user counts as valid.
- **Valid taps:** 38–116 ms long, 96–149 ms apart, the weaker tap of a pair 4.8–9.6 % deep, |i_q| ≤ 150 mA, at least
  0.67 s between pairs.
- **Finding 1: the released level depends on the operating point.** Quiet stretches of the valid recording: spread
  (1 %–99 %) 1.5 % in the speed demo at −8 rad/s (periodic, 69 ms), 0.3–0.8 % holding, 3.0 % in the zero-friction
  demo; level per application 0.943–0.955. After a tap that pushed the free rotor the level stayed 2.1 % and 2.9 %
  lower: with the release at −2 % of a slow baseline the touch never ended (825 ms and 3.1 s "touches").
- **Finding 2: the pump output rises with the motor current.** Median ratio against |i_q| (20 ms means, play
  recording): 0.94 up to 150 mA, 0.97 at 400–500 mA, 1.02 at 700–900 mA (p98 1.05), both signs alike; V_bus 23.2–25.5 V
  meanwhile (normalised). A ratio above 1 is not a divider: the pump adds charge. Not explained yet; suspected: edge
  overshoot and ringing at hard commutation, which the pump rectifies without R_m (the reason R_m is in the design).
  Not tested with R_m fitted. The old baseline followed these bursts up within 0.5 s; the normal level afterwards
  was a −10 % "touch" for up to 10 s: false events and blind time. The rotor was at the 0.8 A limit for about a
  quarter of the play recording.
- **Detector v2** (`touch.c`): dips against a local reference (0.15 s), release also at 60 % recovery of the dip, a
  touch over 230 ms becomes the reference; tap 30–180 ms, gap ≤ 220 ms, 500 ms quiet before the first tap; nothing
  evaluated at |i_q| ≥ 0.25 A (i_q smoothed over 10 ms in main.c), and quiet time needed again afterwards; after an
  application switch a first tap counts at once. Touch at −3 %, release at −1.5 %.
- **Result (the C code on the recordings, also as tests):** play 0 events (8 without the current gate); valid 36 of
  38, missed are a pair with a 3.5 % tap and one with a 27 ms tap; first recording: its 4 double taps, none from the
  hand turning. The same counts for tap ≤ 130–180 ms × gap ≤ 180–220 ms × quiet 0.4–0.5 s; touch at −2.5 % finds
  38 of 38 but gives one false event in the play recording.
- **Limits:** one person, one session, 24 V, charger plugged in. No double tap while a hand loads the rotor above
  0.25 A (and not at speeds or loads that need it). The traces are 1 MB of test source
  (`tests/touch/src/trace_*.h`).
- **Live trial of v2 (user):** "works much better now"; no counts taken.
- **Open:** the same with R_m 22 kΩ fitted (does the current dependence go away?); 12 / 30 V; battery; the
  acceptance counts of the plan (T4.2).

#### Detector v2, third valid recording: double taps in a row (2026-12-08)

- **User, live with v2:** "works much better", still a few missed double taps. A third recording of valid double taps
  only (56 s, 45 pairs, all five applications): v2 found 39.
- **Missed:** four pairs that started 428–460 ms after the previous double tap (the 500 ms quiet time), one pair
  whose first tap was 3.7 % deep, and one single dip without a visible partner (26.3 s).
- **Quiet time:** 0.4 s finds the four, 0.35 s brings back a false event of the hand-turning recording. So the
  500 ms stay, and after a detected double tap the next one may start after 300 ms (`TOUCH_QUIET_EVENT_S`): the same
  counts for 0.2–0.35 s there and 0.4–0.5 s for the general quiet time.
- **Threshold:** touch at −2.5 %, release at −1.2 %, tap ≥ 20 ms. With the tighter timing of v2 this no longer gives
  the false event in the play recording that −2.5 % gave before; −2 % gives the same counts. The scope's hover
  figure was −2.5 %; in the ADC recording a hovering hand reached −1.8 %, slowly (the reference follows).
- **Result (C code, also as tests):** play 0 events; valid 38 of 38; valid3 44 of 45; first recording 4 real, 0
  false. `trace_valid3.h` added (the recording's last 25 s without taps cut): 1.2 MB of traces now.
- **Live trial (user):** "works well now"; no counts taken.
- **Next (user):** R_m 22 kΩ will be fitted; then record again and re-check thresholds and the 0.25 A gate.

#### R_m 22 kΩ fitted: first measurements (2026-12-08)

- **User:** the 22 kΩ series resistor is fitted (front end now as designed; still no ESD parts). After power-up the
  demo was in an under-voltage fault (24 V switched on after the board booted); restarted with `demo app 1`.
- **Hands off, speed demo at −8 rad/s (15 s, `demo touch log`):** 1965 counts (1.583 V; without R_m 2046 counts,
  1.649 V at −44 rad/s): −4 %, ratio 0.908 (was 0.945). Noise 1.9 counts sd per sample (was 7.7), 0.48 counts on 20 ms
  means (was 1.0). Ratio on the 20 ms mean 0.9073–0.9088, a spread of 0.16 %; without R_m in the same demo at the same
  speed the spread was 1.5 % with a 69 ms period.
- **Speed steps without a hand (`demo pot` 800 / 200 / 800 …, ±61 rad/s, |i_q| ≤ 146 mA: the ramp keeps the current
  low):** ratio 0.9063–0.9094 over the whole run (0.3 %), no touch flagged, no event.
- **High current without a hand: sounds with the motor stopped** (`sound play freewheel` at 300 / 800 / 1400 mA,
  excitation on the d axis): ratio 0.9118 / 0.9118 / 0.9122 (means over ≈ 0.6 s each). No dependence on the current
  up to 1.4 A. Without R_m the ratio was 8 % higher at 0.8 A, but that was measured in RUN with a hand blocking the
  rotor; the like-for-like check (play recording with R_m) is still to do.
- **Reading:** consistent with the suspected cause (edge overshoot and ringing rectified by the pump without R_m):
  the level dropped, the per-sample noise fell to a quarter, and the dependence on angle and current is gone in these
  tests.
- **Open:** play and valid recordings with R_m; re-tune thresholds, the 0.25 A gate (may no longer be needed for the
  level, still useful against a hand on the rotor) and replace the traces in `tests/touch`.

#### R_m 22 kΩ fitted: recordings and thresholds (2026-12-08)

- **Play recording (142 s, all five applications, no double tap, ≈ 70 touches, firmware as committed):** no event.
  With a hand blocking the rotor at 700–900 mA the ratio is 0.762 in the median and at most 0.805, never above the
  released 0.908: the rise of 8 % at 0.8 A without R_m is gone, what remains at high current is the hand itself.
- **Valid recording (122 s, all five applications; user: one accidental grab, two slow double taps that should not
  count):** 65 pairs of dips ≤ 0.22 s apart. Firmware (−2.5 % / −1.2 %): 57 events, none wrong; the grab (27.3 s,
  0.4 s long, 571 mA) and a pair 0.36 s apart (66.8 s) gave none, as intended. The second slow pair cannot be told
  apart in the recording (candidate: 15.85 / 16.36 s, first dip only 2 %). In the 8 misses one tap is only
  1.7–2.5 % deep (the other 1.7–5.6 %). Pairs 0.43–0.47 s after the previous one are found.
- **Threshold sweep on both recordings (events in play / valid):** −2.5 %: 0 / 57; −2 %: 0 / 59; −1.75 %: 0 / 60;
  −1.5 %: 1 / 64; −1.25 %: 1 / 65. The false event at −1.5 % is two dips of 2.4 and 1.8 % 0.22 s apart with a hand
  at the housing (zero friction); two of the valid pairs are just as shallow, so depth cannot separate them.
  **Chosen: touch at −2 %, release at −1 %** (0.25 % of margin to the last clean setting; 59 of 65).
- **Current gate:** 0.25 A and 0.5 A give the same counts; without the gate 2–3 false events in the play recording
  (hand turning the rotor). The gate stays at 0.25 A: no longer needed for the level, still needed against the hand.
- **A stale replay library cost a detour:** the host replay first showed 43 events against the firmware's 57; it was
  built before the last detector change. Rebuilt from the sources it matches the firmware event for event.
- **Tests:** the four traces recorded without R_m are replaced by these two (`trace_play.h`, `trace_valid.h`);
  14 cases.

#### Lower threshold, shorter gap (2026-12-08)

- **User:** works well with −2 %; dry fingers are missed now and then, and the earth return (24 V adapter without
  earth pin) can be worse elsewhere. How low can the threshold go?
- **Noise is not the limit:** hands off (idle, speed steps, sounds up to 1.4 A) the detector flags no touch at all
  down to −0.75 % (lowest tried); the 20 ms mean has 0.025 % of noise, the level moves by 0.3 %.
- **The hand is:** the one false event of the sweep (play, 100.3 s, zero friction) appears at every threshold from
  −1.5 % to −0.75 %: two real contacts of 2.4 and 1.8 %, 65–110 ms long, 187–215 ms apart, a hand spinning the rotor.
  In the play recording such rhythmic touches come 195–400 ms apart; in the valid recording the gap inside a pair is
  43–165 ms at every threshold (earlier recordings 96–149 ms).
- **Chosen: touch at −1.25 %, release at −0.6 %, gap ≤ 190 ms (was 220).** Play: 0 events; valid: 65 of 65, none on
  the grab or the slow pair (−1 %: 64, −0.75 %: 67 with one false event even with the shorter gap). Flashed.
- **Margin:** the lightest valid taps are 1.6–2.5 % deep, firm ones 8–13 %: the lightest survive a signal 25 % weaker,
  firm taps one six times weaker. The timing margin is the thin one: 25 ms above the slowest valid pair, 5 ms below
  the fastest play pair.
- **Tests:** synthetic cases follow (gap 180 ms counts, 200 ms does not; two moves of 0.9 % do not count);
  `trace_valid.h` now gives 65 events.

#### Loaded housing: four wires through one core (reasoning, 2026-12-08)

Question (user): keep the present circuit, load the housing much more and add an op amp: can the housing's
common-mode voltage come down and the touch stay usable, as with impedance matching? And the current that then
flows: is it harmless if the return wire runs with the three motor leads? **Reasoning and estimates only, nothing
built or measured.** Values as in "Grounding the housing" (C_wh 450 pF, C_s 26 pF, 24 V, tap 36 pF, grip 125 pF).

- **Reading at the housing, the trade is fixed.** With Y_s the winding-to-housing admittance, Y_L the load and Y_t
  the touch: housing voltage V = V_s · Y_s / (Y_s + Y_L + Y_t), touch contrast ΔV/V ≈ −Y_t / (Y_s + Y_L). Both go
  as 1/(Y_s + Y_L): five times less housing voltage is five times less contrast. An op amp holding the housing at
  virtual ground is the limit Y_L → ∞: no housing voltage, and the touch in parallel with a short.
- **Impedance matching** maximises the absolute change of the load current (at Y_L = Y_s), with half the voltage and
  half the contrast. Signal energy is not the limit here (volts and milliamps are available): the limit is what
  moves the reading without a touch, so contrast counts and it is best at high impedance.
- **A current transformer around the three motor leads** (PLAN.md, "Not chosen") reads the whole common-mode
  current I = V_s · Y_s · Y_p / (Y_s + Y_p), Y_p = everything from the housing to GND. Lightly loaded the contrast is
  ≈ Y_t / Y_p, better than the voltage reading by Y_s / Y_p; heavily loaded I → V_s · Y_s whatever the touch. Same
  trade, steeper.
- **With the housing's return wire through the same core the trade changes.** The load current goes out on the
  three leads and back on the fourth wire and cancels. The core sees only what returns outside the cable: the touch
  (body → earth → board GND) and the housing's stray capacitance, as in a residual-current device. Contrast is then
  Y_t / Y_stray and does not depend on the load. The load still scales the amplitude: touch charge = housing swing
  × body capacitance.
- **Estimates per V_bus swing (three edges):** C_g 1 nF to GND, housing 7.3 Vpp: tap ≈ 260 pC, grip ≈ 840 pC.
  C_g 4.7 nF, 2.1 Vpp: tap ≈ 75 pC, grip ≈ 255 pC. Baseline: at most C_s × swing (≈ 190 / 54 pC) if all of C_s
  returns outside the core, so a tap more than doubles the reading (B: −7 %). On a 20-turn secondary a tap is
  ≈ 13 / 4 pC: an amplifier is needed, the diode pump's 2 V_f is out of reach.
- **Limits.** (1) Cancellation: ≈ 10.8 nC per swing goes out and back; a residue of 1 % (108 pC) is more than a tap
  at 4.7 nF and 40 % of one at 1 nF, and it scales with the load. It depends on where the wires sit in the core,
  most at the edge frequencies. (2) Stray capacitance to earth: a housing on or near earthed metal reads as a touch
  (as in every method). (3) The touch current must close outside the core: the same AC earth path as B; floating on
  a battery the signal shrinks. (4) Every other GND connection of the motor must go through the core too or be
  removed: on the bench the AS5600 board (≈ 150 pF from the windings to GND). (5) A solid bond instead of C_g leaves
  no housing voltage, so no touch current.
- **EMC:** with the return wire in the motor cable the edge current (C_wh · dV/dt) returns in the same bundle: net
  cable current and loop area near zero, as with the PE or shield of a drive cable. The return must reach the
  bridge's GND with low inductance and not through the ADC's reference ground, and must be a low impedance at the
  edge frequencies (C_g, not 22 kΩ).
- **Decision (user, 2026-12-08):** the four-wire core is the only valid alternative to circuit B; reading at a
  loaded housing (resistor or capacitor with an op amp, virtual ground) and the three-lead current transformer are
  not ideal. This replaces the advice in "Grounding the housing" for a housing that must be held (separate
  electrode, own excitation). FEATURES.md, Hardware; PLAN.md "Not chosen" and T6. Circuit B stays in the demo.
- **Open:** first test as in T6 (existing core, return wire threaded through, C_g 1 nF then 4.7 nF, secondary on the
  scope touched and released); patent check for this variant (PLAN.md, IP rule).

#### T4.1 guide PDF, T5.1 docs (2026-12-11)

- **Guide PDF regenerated** (`scripts/gen_demo_pdf.py`, reportlab installed outside the repo): one page, the
  double tap is in, the twist is gone (checked in the PDF's text).
- **Docs:** THEORY.md "Touch on the motor housing" with `img/housing-touch.svg` (divider, common-mode excitation,
  diode pump, normalisation, detector rules as in `touch.h`); HARDWARE.md drawing now shows R_m; BRINGUP.md stage
  17 (scope on N, ADC level, with and without R_m, record before tuning); FEATURES.md: circuit A and own excitation.
- **Left for the bench:** T1.2 (node P, ripple, housing swing with a checked probe), T1.3 (earth cases), T2.2
  recordings (spinning, stator taps, 12 / 30 V, battery), T4.2 acceptance and `ps timing`. DESIGN.md gets the v4
  decisions after that.

#### T4.2 preparation: ISR timing and the touch cost in motor_demo (2026-12-11)

- **Why:** the budget criterion is the ISR (`ps timing`, < 80 %) and ≤ 10 µs for the touch read and detector per
  step. motor_demo had no `ps timing`, and the touch cost was one wall-time figure for read + detector: its
  minimum of 27 µs always held a PWM interrupt (≈ 21 µs of a 28 µs period), so it said nothing about the thread
  cost.
- **Change (sample only, driver and ISR untouched):** `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` in the nucleo
  board conf, `ps timing` as in motor_basic. `demo touch` times the ADC read and the detector step separately
  (`k_cycle_get_32`), last / min / max since the previous call; each is shorter than the ≈ 7 µs gap between two
  interrupts, so its minimum is the uninterrupted cost. The loop resets the statistics itself on a flag from the
  shell (single writer).
- **Checked:** motor_demo on native_sim and touch tests (also ASan/UBSan) pass, nucleo build ok, format /
  checkpatch / GCC analyzer clean. `pmsm.touch.build` on nucleo stays skipped (flash overflow from the trace
  headers, as before).
- **Bench (24 V, charger, hands off, 5 s windows per application):**

  | | speed | position | multiturn | knob | zero friction |
  |---|---|---|---|---|---|
  | ISR run mean / max, µs | 20.5 / 20.8 | 21.5 / 21.8 | 21.5 / 21.8 | 21.5 / 21.8 | 21.5 / 21.8 |
  | share of the period (max) | 75 % | 78 % | 78 % | 78 % | 79 % |
  | end max after the peak, µs | 22.6 | 23.6 | 23.7 | 23.6 | 23.6 |

  `late` 0 everywhere. v3 (LOG.md, "Rebased on feature/sound") was 21.2 / 21.7 µs (78 %) at 0 rpm: unchanged, as
  expected (the touch runs in the thread). Windows that contain an application switch (stop, sound, restart)
  reach 24.1–24.2 µs (87 %), end 26.0 µs (94 %), late 0: the switch, not the touch, and above the 80 % rule. Open:
  which part of the switch (offset calibration, excitation, HFI lock); check in motor_basic.
- **Touch cost:** ADC read 4.6–4.7 µs (min; mostly waiting for the conversion), detector step 5.0–5.2 µs. Total
  ≈ 9.8 µs: within the 10 µs budget, with little margin. The step is ≈ 200 instructions (6 float divisions, the
  16-sample mean with a modulo); warm (called twice in a row) 4.4 µs, so it is not the cache.
- **Measuring it:** the real step's wall minimum is ≈ 27 µs: the ADC read ends next to the PWM interrupt, so the
  step right after it always holds one. `irq_lock()` does not help: the ADC interrupt is zero-latency. `demo touch
  cost` runs the step on a copy of the state for 200 loop steps and takes the minimum; in the speed and position
  applications (ISR 20.5 µs) the ≈ 7 µs gap fits it every time, in the others (21.5 µs) only sometimes, and the
  command says so when no step was clean.

#### T4.2 double taps in all five applications (2026-12-11)

- **Setup:** firmware f279836, 24 V, charger plugged in, one person (user), `demo touch log` per application (a
  double tap is only marked while it records, no switch). Taps on the rotor only: **the stator is not accessible
  on this bench** (user), so the plan's "half on the stator" is not tested. The user did the taps and the light /
  firm mix by feel; the counts below are the pairs visible in the recordings, checked against the user's count in
  application 1 (17).
- **Results** (host replay of each recording = the firmware event for event):

  | Application | Double taps | Detected | Missed: why | False events |
  |---|---|---|---|---|
  | 1 speed | 17 (7 at 44 rad/s, 10 holding) | 16 | second tap held 211 ms (> 180 ms) | 0 |
  | 2 position | 18 (16 holding, 2 in moves) | 17 | in a move: see below | 0 |
  | 3 multiturn | 20 (holding) | 20 | — | 0 |
  | 4 knob | 9 valid + ≈ 16 within 0.5 s of a knob turn | 9 of 9 | the others by design: see below | 0 |
  | 5 zero friction | 20 (still, and coasting up to 64 rad/s) | 19 | started 0.49 s after a spin (quiet time 0.5 s) | 0 |

  Taps 41–244 ms long (detector's measure), 3.2–11.7 % deep, 55–163 ms apart. A push of the rotor above 0.25 A
  (multiturn 347 mA, knob turns 230–314 mA) never counted.
- **Position moves shift the level.** At ≈ 100 rad/s (a position move) the released ratio drops by 3.5 %
  (0.904 → 0.872) and comes back at the end of the move, no hand involved. The detector takes the drop as a touch
  (≥ 230 ms: the new reference). A double tap in a move was missed once (the drop and the first tap merged into
  one 352 ms touch) and found once (drop + first tap as one 149 ms tap, then the second). Suspected cause: at high
  modulation a leg's down and up edges come within a few µs, near R_m·C_m (T2.2 had "check r against duty"). Not
  seen at 44 rad/s (application 1) or 64 rad/s coasting (application 5). **User:** acceptable, "if we miss one so
  what"; no change. Risk: a move start followed by a single tap within 190 ms could count as a double tap; not
  seen.
- **Knob: double tap right after a turn.** From 61 s the user went double tap, a knob turn ≈ 0.25 s later, the next
  double tap 0.19–0.46 s after the turn. A turn is a touch over 180 ms or pushes above 0.25 A; either resets the
  quiet time, and a first tap needs 0.5 s of it (0.35 s gave a false event on the hand-turning recording,
  "Detector v2, third valid recording"). Every pair ≥ 0.5 s after the previous touch was found. **User:** count it
  as 9 of 9, by design.
- **Latency:** the event comes in the step where the detector sees the second tap released (by the −0.6 % level or
  60 % recovery of the 20 ms mean), i.e. ≤ ≈ 20–30 ms after the finger lifts; not measured against the finger.
- **Open for T4.2:** 5 min false-event runs per application (hover, grab, turning, app switches, pot sweeps),
  12 / 30 V, battery. Recordings kept outside the repo (scratch), not added to `tests/touch` (the nucleo build of
  that test already overflows flash).

#### T4.2 false events: speed and position (2026-12-11)

- **Runs** (`demo touch log`, no double tap, no button; hands off, hover at 1 cm, a long grab, turning the rotor by
  hand with fast swings, pot sweeps): application 1 164 s until a fault (126 s evaluated, 3 touches), application
  2 91 s (67 s evaluated, 11 touches, i_q up to the 0.8 A limit, 47 rad/s). **No event** in either, firmware and
  host replay alike. The rest of the evaluation time is the 0.25 A gate while the hand turns the rotor.
- **User:** the other three applications are not run, "feels reliable enough already"; with the play recordings
  of 2026-12-08 (142 s in all five applications, no event) this closes the false-event row for the demo.
- **Under-voltage fault after a fast swing (application 1, not the touch).** The hand drove the rotor backwards
  against the speed loop at its 0.8 A limit; the motor fed back into the bus: 20 ms mean 27.3 V, then down below
  the 20 V limit when the swing reversed (mean 21.8 V; the dip itself is shorter than a record), `motor status`
  fault 0x4 under-voltage. Restarted with `demo app 1`. The bench supply does not sink current and the bridge has
  no brake chopper: FEATURES.md, "Regenerative braking / DC-bus over-voltage chopper control". Motor-thread `late`
  398 at that point: ≈ 6 per start (known, the start holds the motor lock), over the many switches of the day.

#### v4 closed (2026-12-11)

- **User:** skip the unnecessary parts of the plan and the alternatives, the present circuit works. Skipped: T1.3
  (earth cases), the rest of T1.2 (node P, ripple, housing swing), the stator, 12 / 30 V, battery and latency rows of
  T4.2; T6 (four wires through one core) dropped. Goal, decisions and IP rows moved to DESIGN.md, "v4".

## Follow-up: HF angle correction and detent feedforward (P4.4, 2026-12-05)

Goal: take out of the estimate what is repeatable (HF axis error) and then as much of the detent as the
estimate allows (the 24-per-period slot cogging was thought unreachable: ±6° el of HF error is ±144° of
its phase). Everything measured on the bench (`samples/hfi_bench` against the calibrated AS5600) before it went
into the device.

#### P4.4 library

- `foc_cycle_cfg` gets an HF angle correction: δ = k_cross·i_q + offset + Σ (a cos nθ + b sin nθ) at the
  injection axis (up to `FOC_HFI_MAP_MAX` = 4 orders); the PLL locks to the HF axis minus δ. Sim
  (`test_hfi_cycle.c`): with the plant's cross-saturation (9.25° el/A) the angle under load is +0.49 / +0.39 /
  +0.73° el off instead of +4.19 / +7.68 / −6.56° el; a map shifts the lock by exactly −δ(θ̂).
- `foc_seq`: detent table up to 8 orders ≤ 64; each order fades from full weight at 22.5° of its phase per step
  to none at 45° (no aliasing at the 1 kHz step: n = 24 at 14 → 28 rpm); also applied in current (torque) mode.
  `foc_seq_fit_start/stop` collect i_q − i_ff against the angle in the step (the identification now lives in the
  library, not in the bench sample).
- **Timing** (ISR at 36 kHz, period 27.8 µs): without correction run mean 21.2 / max 21.8 µs (79 %). The
  map evaluated per cycle with a sin/cos per order: 23.1 / 27.0 µs, **3 late** — over budget, and the UART
  dropped characters. One sin/cos and complex powers: 24.0 / 24.5 µs (88 %). Tabulated at init (129 points,
  linear interpolation at the axis): **21.9 / 22.4 µs (81 %)**, late 0. So the table it is, which also makes
  the number of orders free in the ISR.

#### P4.4 bench: the HF error is a 6th harmonic

- `zs errmap <rpm> <s>`: speed mode both ways, every ~2 ms the estimate error (PLL − encoder) fitted against
  the PLL angle (orders 1 2 3 4 6 12 24) and against the mechanical angle (1 2 11 22), i_q and the lag
  behind the ideal ramp against the electrical angle.
- At 2 rpm, 1.5 V injection: **n 6: 5.8–6.0° el** (sin), n 12 ≈ 1.2–2.4° el (its value depends on the
  indexing angle while the 6th is in), n 2 ≈ 0.9°, n 4 ≈ 0.6°; mechanical orders ≤ 0.5°; the same in both
  directions. At 4.5 V injection the same map (n 6 6.0°): not dead time (that would scale with 1/V_h), a
  saliency harmonic of the motor. So it is the "position-dependent HF axis offset" of P2.2b, now resolved:
  the 1.6° mech estimate floor was mostly this one line.
- `zs hfimap apply [orders]` adds the last errmap to the map; three passes (each restart, re-measure, apply):
  map offset +0.37°, n 6 (+0.22, +6.36), n 12 (+0.22, +0.12), n 2 (−0.92, −0.11), n 4 (−0.34, −0.56) ° el.
  Residual all orders ≤ 0.23° el at 1.5 V, ≤ 0.27° el at 4.5 V.
- Estimate spread in `zs slow` (deg mech p-p, encoder residual and noise included): 1.4–1.5 → **0.38–0.48**
  (4.5 V).
- Cross-saturation (9.25° el/A from P2.x) not yet checked on the bench: no load rig in the errmap; kept at 0
  in the DT values.

#### P4.4 bench: the slot cogging is small

- With the corrected angle the fit sees **no 24-per-period line**: i_q at 2 rpm 0.23–0.5 mNm (encoder-indexed
  too, so not an estimate artefact), and the lag ripple at 10 rpm (where the loop does not follow it) is
  0.04–0.05° mech at n 24, which by J ω² is ≈ 1 mNm at most. The 5 mNm `FIT1036_COGGING24` of Z1.1 (read from
  bin 24 of a 120-point map, "could also be 24 per turn") is not 24 per electrical period; the sim keeps it as a
  pessimistic case. Lag ripple per mechanical turn: ≤ 0.02° (n 1, 2, 11), 0.14° at 22/turn (= n 2 el).
- Detent (5 rpm, 4.5 V, map on, plus one `refine` pass): n 2 (−21.9, −30.4) mA = 5.9 mNm, n 4 (8.6, 6.5) mA =
  1.7 mNm, n 6 < 0.5 mNm (dropped). Repeatability between identifications ≈ ±10 mA on n 2.
- Lag spread in `zs slow`, deg mech p-p at 1 / 5 / 30 rpm:

  | | 1 rpm | 5 rpm | 30 rpm |
  |---|---|---|---|
  | as before (1.5 V, nothing) | 1.97 | 3.07 | 3.41 |
  | detent n 2, 4 only (old `zs detent`) | 1.41 | 2.57 | 2.58 |
  | HF map (4.5 V) | 0.48 | 1.39 | 2.13 |
  | HF map + detent n 2 4 6, refined | **0.41** | **1.36** | **1.90** |

  What is left at 5–30 rpm is the loop's ("control") spread, broadband: the periodic content in electrical
  and mechanical orders sums to ≈ 0.3°. It is HF angle noise through the loop, not detent.
- Sim (`test_position.c`): the i_q fit gets 0.7 of the plant's n 24 in one pass at 2 rpm; at 1–2 rpm the
  cogging ripple stops the rotor in each slot, friction becomes synchronous and biases the fit (0.65–1.2× at
  0.5–2 rpm). Tried and dropped: a torque balance with the acceleration from the angle (double difference, and
  per harmonic from the position ripple): the estimate does not resolve the 24th-order ripple (0.95–3.8×, sign
  flips). A second pass with half the difference gets the sim close; more passes overshoot.

#### P4.4 device

- DT: `hfi-angle-offset-millidegrees`, `hfi-angle-harmonics` (triplets `<n a b>` mdeg el; not `…-map`, which
  devicetree reserves for nexus maps), `hfi-cross-saturation-millidegrees-per-amp`, `detent-feedforward`
  (triplets in µA). The bench values in `fit1036.h` / `FIT1036_DT_CORRECTIONS`, used by motor_basic and
  motor_demo on the nucleo.
- motor_demo with them: starts, holds (26 mA of detent feedforward at rest, torque command 0), motor-thread late
  count unchanged after start. A 15 mNm kick in "zero friction" ran on at ≈ 400 rpm: that app's own behaviour
  (no deceleration by design), not the correction.

#### P4.4 motor_demo: knob midpoint and zero-friction table

- **Knob click at the midpoint.** The detent profile was flat at ±15 mNm (`DEMO_KNOB_MID_NM`) up to the
  hysteresis 3° past the midpoint, where the present detent changed and the torque jumped by 30 mNm in one
  step: it felt like a broken bearing ball. Now the torque is a function of the angle alone and passes
  zero at the midpoint along a quarter-sine ramp of ±6° (`DEMO_KNOB_MID_RAMP_DEG`); past the midpoint the
  next detent's profile pulls, so the hysteresis only keeps the bookkeeping from chattering. Host sweep of
  `knob_step()` both ways in 0.08° steps: largest torque step 0.39 mNm (was 30). The rotor can rest only
  within ~0.5° of the midpoint (friction 2 mNm against the ramp), where noise and cogging tip it.
- **Zero friction slowed after a hard twist.** The friction table was measured before the HF angle map. New
  curve (speed mode, 2 s means of the `demo log` 10 ms records, both directions within 0.3 mNm): 6.0 mNm at
  10 rpm … 17.3 mNm at 961 rpm. Against the old table: +1.1 mNm at 10–52 rpm, −1.5 mNm at 82 rpm (old
  bump), and the old dip at 938 rpm (15.8 mNm) was ≈ 1.4 mNm low. The hold pushes back with at most
  1 mNm before it calls the deviation a hand, so above ~900 rpm the rotor lost the hold and decelerated;
  after running slowly the learnt residual (+≈ 1 mNm from the low-speed error) happened to cover the dip.
  With the new table, fresh (residual 0): 40 mNm kick to 876 rpm, then held at ≈ 815 rpm (residual
  −0.1 mNm); 15 mNm kick held at 320 rpm (residual +0.25 mNm).

#### P4.4 cogging at low speed: whole-turn refinement and per-turn terms (2026-12-06)

Goal: the cogging still felt in the knob demo. All numbers at 4.5 V injection with the HF map, measured on
`samples/hfi_bench` against the encoder; "residual" is the i_q the loop needs at 1 rpm beyond the feedforward,
fitted against the encoder angle over whole turns both ways (`zs ripple 1 62`), in mNm.

- **Averaging identifications is useless**: `zs detent … avg 4` scatters by ≈ 0.1 mA per coefficient. Correction to
  "Repeatability between identifications ≈ ±10 mA on n 2" above: those were identifications in different
  configurations (injection level, map), not repeats.
- **Static map fails**: `zs cogmap` (position steps, i_q at rest) gives 6 mNm residual, worse than none of the
  dynamic fit: at rest the 2.7 mNm static friction (stick-slip) is in every point.
- **Whole-turn refinement** (`zs ripple 1 62 apply`, adds the residual to the electrical feedforward): 8.0 mNm rss
  without feedforward, 1.0 after the 5 rpm identification + refine, **0.1–0.2 after two whole-turn passes**. Over a
  quarter turn the refinement over-fitted (0.2 → 3.9 mNm elsewhere): 22 per turn (= n 2 el) and the 24-per-turn
  slot line are not orthogonal over a short window, so the slot line leaked into n 2. The refined values agree
  within 0.7 mA over three sessions: n 2 (−27.2, −32.9), n 4 (15.4, 8.6), n 8 (−0.8, 1.7), n 12 (1.6, −1.5) mA,
  now `FIT1036_DETENT_FF_UA`. The previous header values left 1.42 mNm (n 2 0.88, n 4 1.09).
- **Per-turn lines** (`zs scan`, fit against the encoder's mechanical angle): 24/turn 2.4 mNm, 48 2.0–2.3, 72
  2.1–2.5, 96 1.1–1.8, 25 1.4, 23 0.6, 46 and 26 0.2–0.3; 120 and 144 negligible. The slot line and its
  harmonics per turn, plus the 23 / 25 sidebands of the magnet spread. Not periodic in the electrical angle, so
  the electrical feedforward cannot reach them (the "no 24-per-period line" above was right; the Z1.1 encoder line
  was 24 per turn).
- **Per-turn feedforward** (`foc_seq_set_detent_mech()`, orders up to 256 per turn, `zs mech <rpm> <turns>
  [refine] <orders>`: fit at 3 rpm, refine at 1 rpm, one turn each way): two sessions within 0.2 mA. Residual per
  line after it: **0.01–0.18 mNm** (from 0.6–2.5); whole residual 0.08–0.23 mNm rss. `zs slow` lag spread 1 / 5 rpm:
  0.41 / **0.70**° mech (was 0.41 / 1.36): at 1 rpm the estimate floor (0.42) is all that is left.
- **Frame.** Sensorless, the mechanical angle is known only up to a whole electrical period: θ_m = pos + mech_off
  with θ_m·pp ≡ θ_e. It is carried across stop/start (the rotor moves < ½ period while stopped); after
  `foc_seq_init()` (power-up) it is off by k·2π/pp, k unknown. Without placing, the terms at a wrong k doubled
  the 24/turn line (4.9 mNm, bench), so the terms now stay off until placed (`mech_placed`).
- **Alignment** (`foc_seq_mech_align_start/stop()`): a sweep both ways at constant speed; per step the i_q beyond
  the electrical feedforward is correlated (means removed, both low-passed by the same 10 ms filter) with the
  stored terms shifted by each of the pp candidates; the best wins. Sim (24 + 25 per turn in the plant, knocked by
  k = 3): 45° each way is ambiguous (k 9: within ±45° a 25 looks like a 24 one candidate over), 90° picks k 3 at
  3–20 rpm (r 0.46–0.51 against 0.41 next). Bench (hfi_bench, restart after moving 100 / 230°): k 3 at 3 rpm
  (r 0.38), k 10 at 10 rpm (r 0.54); per-turn lines back to ≤ 0.18 mNm both times. motor_basic: three power-ups
  after moves of 70 / 150 / 260° picked k 3 / 8 / 5, an immediate second alignment k 0 each time (r 0.39–0.48),
  and after stop/start k 0 (frame carried).
- **CPU**: the first version evaluated the terms for every candidate (11 × 8 sin/cos per 1 ms step); with the ISR at
  81 % the shell thread starved and the bench hung in `zs mech align` (no fault: every halt in `foc_sincos`). Now one
  sin/cos per order and a table rotation per candidate (8 sin/cos + 88 MAC). The sim has no CPU budget: a bench-only
  failure.
- **Device**: DT `detent-feedforward-mech` (µA triplets, `FIT1036_DETENT_FF_MECH_UA` in `FIT1036_DT_CORRECTIONS`),
  `motor_align_detent()` and `motor align [deg] [rpm]`. motor_demo places the terms once after power-up (90° each
  way at 10 rpm, ≈ 4.5 s, then back to the start); bench boot: "per-turn detent placed (k 6, correlation 46 %)".

#### Knob wall: speed observer (2026-12-06)

The knob's end walls hissed: audible and felt as a fine buzz against the wall. Measured on motor_demo (knob, `demo log`
10 ms records: i_q min/mean/max), the "hand" a constant `demo kick` torque into the wall (no hand inertia or damping,
so harsher than a real hand), new bench commands `demo damp <%>` and `demo obs <Hz>`:

| | i_q p-p in 10 ms | rotor sd |
|---|---|---|
| at rest in a detent | 3.8 mA | 0.003° |
| detent slope (30 mNm), damping on / off | 29 / 4.6 mA | 0.055 / 0.018° |
| wall (80 mNm), damping on | **802 mA** | 0.69° |
| wall, damping off | 538 mA | 25° (bounces out) |

- Not angle noise through the spring (0.86 Nm/rad × 0.003° ≈ 0.05 mNm) but the damping: it ran on the 1 ms angle
  difference through a 3 ms low-pass, noisy and late. The wall needs the damping (without it, it bounces), but with
  that speed the stiff wall (30 Hz on the rotor inertia) is close to a limit cycle. The sim does not reproduce it (wall
  stable, 23 mA sd): the known sim-vs-bench gap at high loop gains (FEATURES.md).
- **Speed observer** in `foc_seq` (`bw_obs_hz`, DT `speed-observer-hz`, `foc_seq_set_observer()`,
  `motor_set_observer()`, `motor_status.observer_speed`): angle, speed and a disturbance (hand, friction, in A of i_q),
  the model J dω/dt = K_t (i_q − i_det + d) predicted over the step with the current given in it, corrected by the
  position. Gains by exact discrete pole placement (all three at e^(−ω ts); sympy): g1 = 1 − p³,
  g2 = 3 (1 − p)² (1 + p) / (2 ts), g3 = (J/K_t) (1 − p)³ / ts². Euler gains were unstable from ≈ 80 Hz. The
  position is kept as its difference from `pos` (small numbers). Off (0) by default; the bench board 15 Hz.
- The knob damps on `observer_speed` directly (no extra filter). Bench, wall at 80 mNm: observer 10 / 15 / 20 / 30 /
  50 / 80 Hz → 11.8 / 14.1 / 20–21 / 35 / 56 / 58 mA p-p (from 802), rotor sd 0.013–0.03° (from 0.69); 120 mNm:
  11.5 mA. Detent slope 29 → 5.6 mA. 15 Hz chosen: lower tracks the hand's push later. Flicked to the next detent
  (60 mNm for 150 ms): overshoot 9–11° → 3.2–3.5° (the damping now acts in time), resting noise unchanged.
- Speed loop on the observer: first try with the PI on the haptics gains (15–40 Hz), slow steps (0.36–0.5 s);
  see "Speed loop on the observer" below for the separate gain set that fixed it.
- Sim `test_observer_wall` (the wall in torque mode): i_q sd 23.4 → 11.8 mA with the observer at 30 Hz.

#### Zero-friction table re-measured (2026-12-06)

After the whole-turn refinement and per-turn detent feedforward the zero-friction demo slowed near the top speed
again. Speed-mode means of both directions, 10–945 rpm (23 points, `fric_rpm`/`fric_nm` in motor_demo): the curve
below 800 rpm moved by < 0.3 mNm, but there is a narrow bump of **+1.8 mNm at 860 rpm** (±15 rpm, four repeats),
now mapped point by point. ≈ 870 rpm is the voltage-limited ceiling at 12 V. Kicks hold at 265, 443, 486, 474, 801,
825, 865 and −771/−833 rpm with residual within ±0.25 mNm; 4 mNm kicks do not break the rotor away (static
friction), an opposing kick stops it.

#### Speed loop on the observer (2026-12-06)

The PI on the haptics observer (15 Hz poles) was quiet but slow (above). Now a second gain set for while the speed or
position loop runs: core `foc_seq_cfg.bw_obs_loop_hz`, `foc_seq_set_observer_feedback(s, hz)` (0 = off, the PI on the
angle difference as before), DT `speed-loop-observer-hz`, `motor_set_observer_loop()`, shell
`motor observer <hz> <loop-hz>`. Torque mode (the haptics) keeps `speed-observer-hz`. hfi_bench: `zs obs <hz> [loop
hz]`, `zs filter [hz]`, `zs gains` now applies live, `zs noise <s>`.

- **Baseline mistake**: hfi_bench ran the speed PI on the *unfiltered* difference, while the board uses the 70 Hz
  low-pass (`position-speed-filter-hz`). The first comparisons ("hold i_q 2–2.6× lower, sd median 16 → 9 mA,
  35 Hz fits") were against that and do not hold. hfi_bench now has `bw_wfb_hz = 70` by default; all numbers below are
  against the filtered difference. The paired position-demo test exposed it: no improvement where the bench promised
  2×.
- hfi_bench, six rest positions, hold i_q p-p in 10 ms (speed / position / loop observer Hz): 25/20/0 10.7–18.1
  (77 at one start), 30/24/0 13.3–23.7 (+25 %), 30/24/60 10.9–19.3 (±5 % of the baseline). The 251° oscillation
  is gone with the filter either way.
- Lag spread at 1 / 5 / 30 rpm (deg mech, 2–4 runs): 25/20/0 0.47–0.55 / 1.31–1.46 / 1.74–1.90; 25/20/60
  0.55–0.62 / 1.49–1.69 / 2.15–2.33; 28/22/60 0.50–0.54 / 1.29–1.34 / 1.82–1.89; 30/24/0 0.46–0.52 / 0.87–0.98 /
  1.91–1.94; 30/24/60 0.42–0.54 / 1.02–1.15 / 1.68–1.77. 40 Hz loop poles lag more (2.0 at 5 rpm).
- Steps 28/22/60: 30° in 57 ms, 90° in 98–100 ms, overshoot 0.4–0.7°, as the baseline.
- **Position demo** (motor_demo app 2, the product case; `demo log` i_q p-p in 10 ms, median of five pot positions,
  three paired runs in changing order): 25/20/0 13.8–14.7 mA, 25/20/60 11.1–12.4, 28/22/60 12.9–13.6, 30/24/60
  14.4–16.4, 30/24/0 19.6. The demo does not rank like hfi_bench at 30 Hz.
- Chosen for the bench board: **28/22/60**: quieter than the baseline in the demo, the same lag and steps. 25/20/60
  is quieter still (−18 %) but lags 10–15 % more; 30/24/60 lags less (5 rpm 1.4 → 1.1°) but hisses more in the
  demo. Knob (torque mode, 15 Hz observer) unchanged. (Correction: the "wall 6.4 mA p-p" first written here was a
  4 mNm push with the observer off, `wall.py` default; the wall at 80 / 120 mNm is 10–15 / 10–11 mA, as before.)
- Sim `test_observer_step` (both settings) passes; `test_hold_noise` compares filter on/off and does not apply to
  the loop on the observer.

#### Knob: firmer detents (2026-12-06)

The knob's switching felt smooth, but the detents themselves too weak. Cause: no torque within
`DEMO_KNOB_DEAD_DEG` (2°) of a detent, then a soft spring (peak 50 mNm 16° further out, ≈ 5 mNm/°): the rotor
stopped anywhere in that play. Bench (motor_demo knob, observer 15 Hz, steady `demo kick`, mean angle from the
detent; flick = 60 mNm for 150 ms to the next detent):

| | dead 2°, peak 0.2 | dead 0.5°, peak 0.2 | **dead 0.5°, peak 0.15** |
|---|---|---|---|
| deflection at 12 / 25 mNm | 3.7 / 7.4° | 2.5 / 5.4° | **2.0 / 4.2°** |
| flick overshoot | 3.4–8.7° | 4.9–6.8° | **0.3–0.5°** |
| rest after a flick, from the detent | 2.8–3.1° | 1.3° | **0.2–0.5°** |
| i_q p-p at rest | 4.4 mA | 6.1 mA | 5.8 mA |

- The peak torque (the effort to switch) and the fall to the midpoint are unchanged. The damping scales with
  √k, so the stiffer spring also gets more damping: the flick no longer overshoots.
- Angle noise at rest is ≤ 0.03° sd, so 0.5° dead band still keeps the angle from driving anything there; rest i_q
  p-p 4.4 → 6 mA, inaudible. Wall unchanged: 10–15 mA p-p at 80 mNm, 10–11 at 120 mNm.
- Stiffer still, peak 0.135 / 0.12 at 50 mNm: buzz at rest under a light push (19–39 mA p-p, 0.12 up to 134 mA
  after a flick) and flicks that stop just short of the midpoint. 0.15 is the limit for the stiffness at rest.
- **Stronger click** instead: peak torque 50 → 65 mNm at 0.195 (15.6°), the same stiffness and damping at the
  detent (same NM / peak), a steeper fall to the midpoint level. Bench: rest and light pushes 4–8 mA p-p, no buzz;
  deflection 2.0 / 4.5° at 12 / 25 mNm; wall 7 / 11 mA at 80 / 120 mNm. A 60 mNm, 150 ms flick no longer crosses
  (falls back, rests within 1.2°); 90 mNm does.
- **Correction: buzz at rest depends on where the rotor stops.** The checks above sampled one or two rest points.
  A sweep (six flicks to rest, then 0 / +6 / −6 mNm pushes: 18 readings, i_q p-p in 10 ms) per variant
  (stiffness = NM / peak, Nm per unit):

  | NM, peak, dead band | stiffness | readings > 15 mA | worst |
  |---|---|---|---|
  | 50 mNm, 0.2, 2° (original) | 0.25 | 1 / 18 | 23 mA |
  | 58, 0.232, 0.5° | 0.25 | 3 / 36 | 43 mA |
  | 58, 0.21, 0.5° | 0.28 | 3 / 18 | 25 mA |
  | 58, 0.174, 0.5° (as 50 / 0.15) | 0.33 | 6 / 18 | 94 mA |
  | 58, 0.174, 1° | 0.33 | 7 / 18 | 67 mA |
  | 58, 0.174, 0° | 0.33 | 4 / 18 | 154 mA |

  The 50 / 0.15 version above is over the limit (it looked clean on few rest points). The dead band is not about
  angle noise: without it the damping on the observer speed runs through the centre and the rotor oscillates
  there. The spring's natural frequency at 0.33 (≈ 20 Hz on the rotor) is above the 15 Hz observer, which is the
  likely limit for the stiffness at rest.
- Chosen: **58 mNm, peak 0.232, dead band 0.5°**: the original stiffness, a stronger click (16 % more to leave a
  detent), less play (rests 1.4–1.5° off after a flick, was ≈ 3°). A 60 mNm, 150 ms flick no longer crosses.

## Follow-up: sound axis (2026-12-06)

- `motor_excite_start_at(dev, fn, user, offset)`: excitation axis = frozen d estimate + `foc_wrap_pi(offset)`, wrapped;
  non-finite offset → −EINVAL. `motor_excite_start()` = offset 0. `samples/common/sound`: `sound_play_at()`,
  `sound_axis_set()`/`_get()`, shell `sound play <name> [mA] [deg]`, `sound axis [deg]`.
- Tests (tests/motor, test_excite.c): `test_axis_offset` (axis − base = offset mod 2π for ±π/2, π, 3π, −7; NaN/Inf
  refused); `test_q_axis_offset_after_hold` (hfi configs: after a hold at 1 rad el, offset π/2 at 0.3 A 400 Hz gives
  q peak ≈ 0.3 A, d < 15 % of it). 94/94 pass on native_sim and native_sim/native/64 (ASan/UBSan).
- Bench (motor_basic, FIT1036, 24 V): `motor start 0`, `motor stop` (d axis from the HFI hold), then `sound play
  chime 300 <deg>` at 0, 30, 60, 90, 120, 150° el (180° = same axis as 0°). User first picked 90° (q axis).
- Second round with the five motor_demo sounds (speed, position, multiturn, knob, freewheel, 300 mA) per angle: 90°
  boosts some frequencies and sounds strange. In the first pass the rotor moved after angle 2 (30°): off d the
  alternating current pulls the rotor towards the nearest d axis (mean torque ∝ i²/f², large for the 150 Hz start
  of "speed"), the frozen axis went stale and the later angles were off. Repeated with a hold + stop before every
  angle: user picked **30°**, now `SOUND_AXIS_DEG_DEFAULT`. motor_demo holds and stops before every sound, so its
  axis is fresh. Open: d axis unknown after reset (FEATURES.md, "Equal loudness for every sound").
- motor_demo: `find_d_axis()` (start, `stop_still()`) before the sound at power-up and on a restart after a fault;
  at boot the axis was electrical 0 + 30°, an arbitrary angle from the rotor's d axis. Bench boot log: motor start
  (offset calibration) at 9 ms, sound at 181 ms (brief run ≈ 170 ms, as estimated), restart at 795 ms; no
  "not played". Before that all twelve tunes played once at 30° / 300 mA in motor_basic, each after a hold + stop.

## Follow-up: knob snap (2026-12-17)

#### Knob: torque turns at the hysteresis edge

- **Wish**: snappier detents, the torque turning round at once and with full force when the rotor leaves the
  hysteresis zone into the next detent. Reverses the smooth midpoint of "P4.4 motor_demo: knob midpoint" (a ±6°
  ramp through zero, chosen then because a 30 mNm step felt like a broken bearing ball).
- **Change** (`knob_step()`): the profile stays flat at −15 mNm (`DEMO_KNOB_MID_NM`) up to 3° past the midpoint
  (`DEMO_KNOB_HYST_DEG`); on the detent change a latch (`snap`) makes the new detent pull with the full 58 mNm
  (`DEMO_KNOB_NM`) until the rotor is within the peak distance of it, then the usual profile. Not a function of the
  angle alone any more: between the peak and the midpoint, arriving pulls 58 mNm, leaving resists 15–58 mNm.
  `DEMO_KNOB_MID_RAMP_DEG` removed.
- **Host sweep** of `knob_step()` in 0.08° steps: −15 → +58 mNm in one step at 43.0° (detent 0→1) and back at
  117.0° (detent 1→0 going down), no other step above the profile's slope.
- **Open (bench)**: the feel; overshoot past the new detent after the snap (≈ 4× the old mid-level energy; the
  600 rpm drive cut-off and ζ 0.7 limit it); whether the step is felt as a clean snap or as the old "broken ball".
- **Bench, first try**: the snap is right but a bit too hard. Snap torque now its own constant `DEMO_KNOB_SNAP_NM`
  = 40 mNm (the pull is max(40 mNm, profile) until the peak, so it still rises to 58 mNm there). Host sweep:
  −15 → +40 mNm at 43.0°.
- **Bench, second try**: 40 mNm still too hard; `DEMO_KNOB_SNAP_NM` = 30 mNm.

## v6: fixed-point core

### Plan (2026-12-15)

Plan reviewed with the user (PLAN.md, v6). Starting point: two earlier commits (`tmp/fixed-point.patch`, not
applied). Their numbers, kept as the reference to beat:

- Q32.32 in `int64_t`, one `foc.h` with a `foc_real` type: 10.0 k instructions per `foc_cycle_step` on a Cortex-M33
  without FPU vs 23.0 k soft float and 1.1 k with the FPU; core text 60 KB vs 18 KB.
- Per-unit Q3.28 in `int32_t` with bases from Kconfig (4 A, 32 V, 4000 rad/s): float build byte-identical in the
  sim, cost not measured.
- Both leaked the number type into the app (`motor_excite_fn`, trace samples, `hfi_bench`), which led to the
  two-core design.

### F0.2 Baseline (2026-12-15)

- **Builds:** nucleo_c542rc, branch `fixed-point` as on main after v4, Zephyr SDK 1.0.1, `-Os`. "Soft float" =
  `-DCONFIG_FPU=n` with the four `select FPU`/`FPU_SHARING` lines in `Kconfig` and `drivers/power_stage/Kconfig`
  removed for the build only (they force the FPU on; F2.1 replaces them with the Kconfig choice).
  `CONFIG_PMSM_RAM_TEXT=y` in both (default with the STM32 power stage).
- **Flash / RAM** (whole image, linker summary; module text = linked `.text*`/`.ramfunc` input sections per
  archive from `zephyr.map`):

  | | motor_basic FPU | motor_basic soft | motor_demo FPU | motor_demo soft |
  |---|---|---|---|---|
  | Flash | 108 620 B | 107 148 B | 123 192 B | 122 160 B |
  | RAM | 58 200 B | 59 096 B | 39 984 B | 40 888 B |
  | lib/foc text (core) | **17 348 B** | 19 480 B | 17 424 B | 19 552 B |
  | subsys/motor text | 8 174 B | 7 784 B | 7 408 B | 7 070 B |
  | power-stage driver text | 4 700 B | 4 764 B | 4 860 B | 4 924 B |
  | SRAM code (`.ram_text_reloc` + `.ramfunc`) | 9 216 + 1 728 B | 10 496 + 1 856 B | | |
  | soft-float routines linked (`nm`) | 29 sym, 7 492 B | 51 sym, 9 874 B | 29 sym, 7 492 B | 51 sym, 9 874 B |

  The soft-float image is ≈ 1–1.5 KB *smaller* in flash although the libgcc routines add 2.4 KB; probably the FPU
  context handling and hard-float libc/libm variants (not checked). RAM +0.9 KB = the larger relocated per-cycle code. The
  FPU build already links 18 soft-float routines (double: `__aeabi_dadd/dmul/ddiv`, `f2d`, `d2uiz`; float→int64
  `f2lz`/`f2ulz`; also `__aeabi_fadd/fsub`, from library code): the F-plan "no float" check must look at the fixed
  build only, these come from code outside the core (printing, int64 conversions).
- **Timing method:** samples/motor_basic, 24.2 V, no load, HFI hold / speed mode, 3 s windows, 144 MHz.
  `ps timing` from the unmodified build. Cycle counts from a scratch patch (not committed): DWT around
  `foc_cycle_step` in `on_sample`, and around each `foc_seq_step` in the motor thread minus the ADC-ISR run cycles
  in that window (counter pairs re-read until no ISR fell between them; the ISR entry/exit overhead is not
  subtracted, so the seq max is high by a few tens of cycles per preemption).
- **FPU build, 36 kHz:**

  | State | ISR run mean / max | end max | `foc_cycle_step` mean (min–max) | `foc_seq_step` min / mean / max |
  |---|---|---|---|---|
  | stop | 7.1 / 7.5 µs (27 %) | 9.3 µs | 273 cyc | 276 / 288 / 1131 cyc |
  | 0 rpm (HFI hold) | 21.8 / 22.0 µs (79 %) | 23.8 µs (86 %) | 2565 (2565–2571) = 17.8 µs | 1990 / 2117 / 2926 cyc (14.7 µs mean) |
  | 150 rpm | 21.8 / 22.0 µs (79 %) | 23.8 µs | 2568 (2562–2576) | 1664 / 1791 / 2663 cyc |
  | 400 rpm | 20.7 / 21.0 µs (75 %) | 22.8 µs | 2416 (2411–2420) | 1413 / 1537 / 2459 cyc |

  `late` 0 in every window. The patch adds ≈ 0.3 µs to the ISR mean. `foc_cycle_step` grew from 2374 (Z5.3,
  SRAM, 0 rpm) to 2565 cycles with the v3/v4 additions. The 1 ms step costs ≈ 1.5 % of the CPU. `motor status`
  showed `late 5` (motor thread periods missed) after the runs in both builds, from the start; not followed up.
- **Soft float, 36 kHz: does not run.** With the motor stopped the core never leaves the ADC ISR (sampled PCs in
  `__aeabi_fadd`, `__mulsf3`, `__nesf2`, `fmaxf`, `duty_to_ccr`); the shell is starved.
- **Soft float, 4 kHz PWM** (scratch overlay, `pwm-frequency-hz = <4000>`), motor stopped only:
  ISR run mean / max 25.1 / 28.3 µs (FPU: 7.1 / 7.5), `foc_cycle_step` 739 cyc (733–812; FPU 273),
  `foc_seq_step` 340 / 346 / 747 cyc (FPU 276 / 288 / 1131). Of the 18 µs added to the stopped ISR only 3.2 µs
  (466 cyc) are the core; ≈ 15 µs are outside it: the driver's float sample conversion and duty path, and the
  float in `timing_record` itself (F1 makes the driver integer).
- **Soft float, 4 kHz, `motor start 0` (user's go): over-current trip** 1 ms after the offset calibration, bridge
  off by the fault path, `motor stop` cleared it. In that window one interrupt ran 330 µs (`foc_cycle_step` max 44 936
  cyc = 312 µs, 132 % of the 250 µs period, `late` 6 ISRs, `late` 63 motor-thread periods): the start path of the
  core in soft float is longer than a 4 kHz period, so duties went stale. Whether that or the 4 kHz current
  ripple (HFI 1.5 V over 250 µs on L_d 0.47 mH ≈ 0.8 A swing) tripped it is not known. Not retried: a running
  soft-float ISR measurement on this motor would need a PWM period of several 100 µs, outside what the current
  loop and HFI are designed for. The running-motor soft-float numbers need a different method (see the open point
  in PLAN.md F0.2).
- **On-target benchmark** (scratch app, FPU build only): plant (double) + `foc_seq_step` + `foc_cycle_step` with the
  tests/sim HFI settings at 36 kHz, interrupts locked, DWT around the two calls. `foc_cycle_step` stop 259, HFI
  start 2300 mean (2209–2516), RUN 0 / 150 rpm 2366 / 2369 cycles (max 2383); `foc_seq_step` 259 cycles. Close to
  the drive for the cycle step (2565 at 0 rpm, the board's DT settings differ), but the sequencer costs 6–8 × less
  than in motor_basic (1537–2117): the bench config leaves out what the board config enables. The double plant
  makes it slow (≈ 1 min per simulated second). Not kept as the reference: the fixed build runs in the real drive,
  so it is compared with the drive numbers above with the same instrumentation.
- **Soft float dropped as a comparison (user):** the target comparison is float (FPU) vs fixed. The PLAN.md
  acceptance rows, the target decision and F9.1 now compare float (FPU) vs fixed only (user, 2026-12-15).
- **Instrumentation for later comparisons** (F8): DWT around `foc_cycle_step` in `on_sample`; around each
  `foc_seq_step`, minus the ADC-ISR run cycles accumulated in `timing_record` in that window (both counters re-read
  until no ISR fell between them), printed by a scratch shell command; ≈ 0.3 µs on the ISR mean. Not committed.


### F1 Power stage in raw units (2026-12-15)

- **API** (`power_stage.h`): samples are ADC counts, currents `int16_t` with the offset removed, bus voltage
  `uint16_t` (no offset, so unsigned: 65535 counts); duties Q16 `uint16_t`, duty = value / 65536, 32768 = 0.5. Q16
  with 65536 = 1 (not 65535) so 0.5 is exact and lo = 65536 − max_duty is symmetric; the top value 65535 is
  1 − 2⁻¹⁶. `power_stage_info`: `ts_ns`, `dead_time_ns`, `current_lsb_ua`, `vbus_lsb_uv`, `max_duty` (Q16),
  `duty_delay`. The info is integer too (not only the hot path): the STM32 driver computed `ts` in float at init,
  which would link soft float into the fixed build. `ts_ns` rounds (36 kHz: 27 778 ns for 27 777.8, 8 ppm).
- **Scales as integers:** IHM16M1 current count 3.3 V / 4096 / (1.528 · 0.33 Ω) = 1597.8 µA → 1598 (+0.01 %), bus
  12 890.6 µV → 12 891 (+0.003 %). Both well below the parts' tolerances. Computed by the same macros at compile
  time (`include/pmsm/power_stage_scale.h`, `PMSM_ADC12_*`, `PMSM_PS_*_LSB_*`), so the fixed scales (F2) and the
  driver use one formula.
- **STM32 driver:** no float left outside `power_stage_stm32_timing()` (thread side): offsets `int32_t` counts,
  calibration mean rounded to the nearest count, limit 1 A as counts at compile time, duty → CCR
  `(d · ARR + 2¹⁵) >> 16`, shortest-window search on Q16, timing end time recorded in CPU cycles (Q16 cycles per
  timer tick) instead of float seconds in the ISR; ADC trigger lead and `ts_ns` with 64-bit integer math.
  `select FPU` removed from `PMSM_POWER_STAGE_STM32`. `power_stage_stm32_read_aux()` still returns a float ratio
  (thread, motor_demo only): left for F8.4.
- **Integer offsets:** the calibrated offset is a whole count, so a fractional offset leaves up to half a count
  (0.8 mA on the IHM16M1) of DC error; before it was kept in float. 0.025 % of the 3.27 A full scale, below the
  2 mA noise. tests/power_stage `sense_noise`: mean tolerance + 0.5 LSB for that (the only tolerance change).
- **Sim power stage:** samples are always quantised now (counts need a step): `current-lsb-microamps` default
  0 (= none) → 1000 µA, new `vbus-lsb-microvolts` (default 1000 µV). Raw counts saturate at the `int16_t` /
  `uint16_t` range. The power-stage sim tests compare against the plant within half a count.
- **Float core / motor:** one multiply per value (`i_lsb`, `v_lsb` set at init), duties via `foc_duty_q16()`
  (`foc.h`: round to nearest, NaN → 0.5, saturating; tests in `test_svpwm.c` and `test_nonfinite.c`). The duty
  history and observer keep the float duty, the bridge gets the Q16 one.
- **Q16 duty effect (sim):** `tests/sim` now applies its duties through Q16 as the drive does (`drive.c`,
  `sim.c`). Duty step 2⁻¹⁶ → at most 0.5 · 24 V / 65536 = 0.18 mV per phase, 0.07 mA through R_s 2.53 Ω before the
  current loop's integrator removes it; 1/20 of one ADC count. On the STM32 the compare register (ARR 2000 at
  36 kHz) quantises 32 × coarser anyway.

### F2 Build option and scales (2026-12-15)

- **Kconfig:** choice `PMSM_FOC_FLOAT` (default) / `PMSM_FOC_FIXED` under `PMSM_FOC`; only the float choice selects
  `FPU`/`FPU_SHARING` (the STM32 power stage no longer does, F1). CMake builds `lib/foc` or `lib/foc_fixed`.
- **Scales** (`include/pmsm/scale.h`, integer constant expressions, no Kconfig): current base = 2048 counts of
  the motor's power stage (`PMSM_PS_CURRENT_LSB_UA`: IHM16M1 3.273 A; a count is 2⁻¹¹ base, so for that stage the
  sample conversion is a shift by 17), voltage base = `vbus-max-millivolts`, electrical speed base =
  `max-speed-rpm` × `pole-pairs` × 2 × 2π/60 (FIT1036 950 rpm: 2188.6 rad/s). Derived: T = 1/ω (ns), R = V/I
  (µΩ), L = R/ω (nH), ψ = V/ω (nWb; µWb would round 3.6 · 10⁻⁵). Conversions `PMSM_PU_*()` to Q3.28, rounded.
  For the bench motor: R_s 0.28 pu, L_s 0.15 pu, ψ 0.70 pu, cycle time 0.061 pu at 36 kHz.
- **Several motors:** each base is the maximum over all `pmsm,motor` nodes, as an integer constant expression:
  `sizeof` of a union with one `char[value]` member per node (the preprocessor cannot fold a maximum over a
  `DT_FOREACH` list).
- **BUILD_ASSERT** per motor node, the message names the node path and the property to change: R_s, L (also the
  d/q inductances), ψ (i.e. ψ·ω_base against the voltage base), trip current, PWM period against 8 bases; and on
  the bases themselves (non-zero, current base < 2³¹ µA). Gains are checked where the core builds them (F4/F5:
  `foc_q_gain` covers 2⁻⁶²…2³⁰, so the check is on the per-unit results, not the format).
- **Sim LSB and F2:** the earlier plan text took the sim current base as `current-lsb-microamps` × 2¹¹; with the
  new 1 mA default (F1) that is 2.048 A for tests/motor (trip 3 A = 1.46 pu, fits). The base is a scale, not a
  limit: Q3.28 holds ±8 bases.
- **Host tests** `tests/scale` (native_sim, native_sim/native/64 with ASan/UBSan): two motors on two sim power
  stages; each base against a double reference from the overlay numbers, the maxima, the conversions, the
  IHM16M1 count values.

### F3.1 Q primitives (2026-12-15)

- `include/pmsm/foc_fixed.h`, `lib/foc_fixed/{q.c,tables.c}` (tables from `lib/foc_fixed/gen_tables.py`), tests
  `tests/lib/foc_fixed`: Q3.28 `foc_q` with symmetric saturation (±INT32_MAX; INT32_MIN accepted as input, never
  returned), rounded SMULL-and-shift multiply, `foc_q_div` (one 64-bit division, not for the per-cycle path),
  truncated `foc_q_sqrt`, `foc_q_mag` (sum of squares in 64 bits).
- `foc_ang` `uint32_t` angle; sin/cos from a 257-entry quarter-wave Q2.30 table (1 KB) with linear
  interpolation: max error 4.71 · 10⁻⁶, sin² + cos² − 1 ≤ 5.9 · 10⁻⁹, exact at quarter turns.
- atan2 by CORDIC (28 iterations, input normalised to [2²⁸, 2²⁹), `int32_t` only, no division): max error
  2.57 · 10⁻⁸ rad for vectors ≥ 2⁸ counts.
- Radian → angle needs the fraction of 2³⁴/2π (= 2 734 261 102.306): the earlier patch's integer constant alone
  was off by up to 0.91 LSB, now ≤ 0.5 LSB.
- Gains as mantissa + shift (`struct foc_q_gain`, value m · 2⁻ˢʰ, sh 1..62), built by integer long division
  (`foc_q_gain_ratio`); see PLAN.md decisions.
- Cortex-M33 `CONFIG_FPU=n` build: `q.c` 802 B text, tables 1140 B; the library objects reference no soft-float
  routine (only `__aeabi_uldivmod`). 15 test cases on native_sim and native_sim/native/64 (ASan + UBSan).
- **tests/sim with Q16:** `drive.c` (the whole drive, as motor.c runs it) applies Q16 duties: all its tests pass
  unchanged. `sim.c` (the ideal current-loop/observer harness) stays unquantised: with Q16 there,
  `sim_observer.test_duty_pairing` (history duty == applied duty, exact), `test_constant_speed` (speed error
  < 10⁻³ rad/s), `test_delay_mismatch` (< 10⁻⁵), `test_wrong_direction_preload` and
  `sim_current.test_step_standstill` (|i_d| < 10⁻⁶ A) fail: they check the algorithms to round-off on purpose, so
  they keep the exact duty.
- **F1.3 tests and bench (commit 96601bc, checked in a clean worktree):** tests/motor, tests/power_stage and all
  samples on native_sim and nucleo_c542rc: 14 configurations, 0 failed. nucleo_c542rc motor_basic (FPU build):
  flash 106 880 B (F0.2: 108 620), RAM 58 520 B (58 200). `ps timing`, 24.2 V, 36 kHz, 3 s windows:

  | State | ISR run mean / max | end max | F0.2 run mean / max |
  |---|---|---|---|
  | stop | 6.92 / 7.29 µs | 9.10 µs | 7.1 / 7.5 µs |
  | 0 rpm (HFI hold) | 21.99 / 22.20 µs (80 %) | 24.01 µs | 21.8 / 22.0 µs |
  | 150 rpm | 22.00 / 22.24 µs | 24.67 µs | 21.8 / 22.0 µs |

  `late` 0. Stopped: 0.2 µs faster (integer offsets and duty, no float in `timing_record`). Running: +0.2 µs
  (≈ 30 cycles, +1 %): the count → A/V multiplies and three float → Q16 conversions with clamping in
  `foc_duty_q16()`, against the driver's float work that went away. Accepted as within the run-to-run spread of
  the earlier measurements (F0.2 patched vs unpatched build differed by 0.3 µs). `motor status` `late 6` (motor
  thread) as in F0.2.

### F7 Motor glue split (2026-12-15, commit ea6d8c4)

- `subsys/motor/motor.c` is the kernel glue (device, thread, timer, lock, cmd/status double buffers, excitation
  and trace switching, the number-free `motor.h` functions); no arithmetic, no `foc_*` call. The numeric part,
  `motor_float.c` (`CONFIG_PMSM_FOC_FLOAT`): DT values and gains, `foc_cycle`/`foc_seq`, sample conversion and Q16
  duties, the excitation current loop, the rotor-still check, every `motor.h` function with numbers.
- Interface `subsys/motor/motor_num.h` (the only build switch: `foc.h` or `foc_fixed.h`): opaque
  `struct motor_num`/`motor_num_cfg` per build, instances `MOTOR_NUM_INST(n)`/`MOTOR_NUM_CFG(n)`; interrupt:
  `motor_num_cycle`/`_trip`/`_trace`/`_excite`; thread: `motor_num_step`/`_stop`/`_init`; glue services
  `motor_lock`, `motor_status_latest`, `motor_excite_arm`, …. The glue copies `foc_cmd`/`foc_status`, so both
  cores keep these type names and the `FOC_STATE_*`/`FOC_FAULT_*` names.
- Shell: `motor_shell.c` (table, devices, states, faults, errors, trace recording) + `motor_shell_float.c`
  (parse/print numbers), `motor_shell.h`.
- nucleo_c542rc motor_basic: flash 106 880 → 106 336 B, RAM 58 520 → 58 144 B, SRAM code (`__ramfunc`)
  2048 → 1664 B; per-cycle path (`on_sample` + excitation) 1292 → 902 B, one extra call per interrupt
  (`on_sample` → `motor_num_cycle`, ≈ 10 cycles, not measured).
- `pmsm.motor.hfi` exceeded twister's 60 s under load average 23 (also before F7; 30 s alone): tests/motor
  timeout 300 s.

### F5.1 Fixed sequencer and harmonics (2026-12-15)

- `lib/foc_fixed/seq.c` (9.6 KB text, flash), `harm.c` (0.8 KB): integer port of `lib/foc/seq.c`, written anew (the
  earlier patch's seq.c kept float settings). Same API names as `foc.h`. Units: electrical per-unit speed,
  `foc_pos` positions in electrical angle units (64 bit, adds wrap modulo 2⁶⁴), accelerations as speed change per
  step, durations in steps; `ts` and the rotor model `k_acc = pp · K_t · I_b · t_s / (J · ω_b)` as `foc_q_gain`
  (replaces J and ψ). The motor glue converts mechanical milli-SI (F8).
- Integer details: braking curve from the integer root of the exact Q56 sum (h² rounded to Q3.28 first lost
  precision: the profile undershot and crept back), `exp(−x)` by series, observer in steps, polarity timing in
  64 bit, pole pairs capped at 65535. 64-bit divisions only at init and in the 1 kHz step.
- Bugs the tests found: gains from angle units must carry the 2²⁸ scale; signed overflow in the PI limits at
  extreme `i_max`.
- Tests (`tests/lib/foc_fixed`: `test_seq.c` 21, `test_harm.c` 5, `test_seq_edge.c` 3; bases I 2 A, ω 2000 rad/s,
  pp 11, 1 ms): landing, ramps and the I/f ramp exact (float: 10⁻⁴ rad); measured speed 10⁻⁴ rad/s (float 10⁻³);
  looser: harmonic fit 5 · 10⁻⁵ pu (float 10⁻⁴ A), acceleration feedforward 10⁻⁴ relative (float 10⁻⁶ A
  absolute; the acceleration is quantised). New: polarity test, observer convergence, turn-counter wrap,
  extreme values for every setting and status field. The mechanical alignment result is only covered by the
  sim drive (F8). Separate fixed tests, not shared bodies (the shared adapter came later, F3.2).
- nucleo_c542rc `CONFIG_FPU=n`: no soft-float routine from seq.c/harm.c.

### F3.2, F4, F6 Fixed per-cycle core and shared tests (2026-12-15)

- `lib/foc_fixed/{transforms,svpwm,pi,gains,foc,observer,pll,hfi,cycle}.c` mirror `lib/foc` (file and function
  names). `foc_cycle_cfg` all per unit: time as t_s · ω_base, bandwidths as 2πf/ω_base (must stay < 8 pu: with
  the 2 kHz observer, ω_base > 1600 rad/s), `max_duty` Q16, `omega_avg_angle` a `foc_ang`, new
  `omega_avg_n_max` (speed-average window in cycles; the core does not know the time base, the caller sets it
  from 6.4 ms / t_s; 0 = 128). `foc_cycle_step` returns `struct foc_duty_q16` directly.
- Gains integer-only from per-unit parameters: current K_p = L · bw, K_i t_s = R · bw · t_s; PLL K_p = 2 bw,
  K_i t_s = bw² t_s; observer pole via `foc_q_exp_neg` (int64 Q30). Gains with a negative mantissa or a shift
  outside 1..62 become 0 (`pi.c`, `hfi.c`).
- No division per cycle: 1/x by Newton (`foc_q_recip`); the only 64-bit division in the `foc_cycle_step` call
  graph is in `fill_status` while a POLARITY window is open. The q-axis limit and |e| use `isqrt64` with a
  24-entry 1/√ table, three Newton steps and an exact correction (replaced a bit-by-bit 64-bit loop).
  `foc_q_sat` checks the high word against the sign of the low word; `foc_q_gmul` rounds with one variable
  64-bit shift. No soft-float call in the nucleo `CONFIG_FPU=n` disassembly.
- **Cost** (qemu-arm cortex-m33, -Os, instructions per `foc_cycle_step`, mean of 100): RUN 2650 fixed vs 1084
  float; HF_LOCK with HFI 3080 vs 1346 (3910 before the sqrt/sat/gmul work). The float step takes 2565 cycles on
  the board for 1346 instructions (≈ 1.9 CPI); at 1.2–1.5 CPI for integer code the fixed step would be
  3700–4600 cycles, 1.4–1.8 × the FPU build; the 3 × budget holds up to 2.5 CPI. Board measurement in F9.
  Size: `foc_cycle_step` 4984 B fixed vs 3272 B float; per-cycle parts ≈ 16.0 KB fixed (incl. 2.1 KB `q.c` and
  tables) vs 9.1 KB float. RAM_TEXT list: q.c tables.c transforms.c svpwm.c pi.c foc.c observer.c pll.c cycle.c.
- Observer EMF error up to 1.4 · 10⁻⁴ V on 13 V: two table rotations per step (half-period rotation).
- **Shared tests (F3.2):** `tests/lib/foc/include/foc_test_core.h` picks `foc_test_float.h` or `foc_test_fixed.h`
  (test bases 10 A / 24 V / 4000 rad/s). Shared bodies: transforms, svpwm, PI, current loop, observer, PLL; new
  scenarios `pmsm.lib.foc.fixed`, `.fixed.sanitize`, `.fixed.build` (`CONFIG_FPU=n`). Float-only files: gains,
  harm, seq, hfi, cycle, nonfinite (the fixed core has its own in `tests/lib/foc_fixed`: `test_cycle.c` with two
  closed loops on a salient plant model `fx_plant.h` — sensorless RUN at ±600 and 300 rad/s within 0.03 rad,
  1 %, 0.02 A; HF lock at standstill within 0.03 rad — `test_hfi.c`, `test_gains.c`, and `test_extreme.c`, the
  counterpart of `test_nonfinite.c`: INT32_MIN/MAX, ±full scale, ±1 LSB, angle wraps, bad gains, random fuzz
  of the cycle). Float tolerances unchanged. Fixed-only tolerances:

  | Test | Float | Fixed | Why |
  |---|---|---|---|
  | transforms | 10⁻⁶…10⁻⁵ | 10⁻⁵ (park aligned 10⁻⁴ A, round trip 2 · 10⁻⁵) | sine table 4.8 · 10⁻⁶ |
  | svpwm vmax, back to αβ, duty → αβ | 10⁻⁵ / 10⁻⁴ V | 2 · 24 V / 65536 = 0.73 mV | Q16 duty |
  | svpwm centring / overmodulation | 10⁻⁶ / 0.95 | 1/65536 / Q16 limit 0.949997 | Q16 duty |
  | PI | — | values / 16, same 10⁻⁶ | ±10 outside Q3.28 |
  | current: measured Park / advance | 10⁻⁵ A / 10⁻⁴ rad | 10⁻⁴ A / 10⁻³ rad | sine table, Q16 |
  | current: large reference | 100 A | 50 A | range |
  | observer EMF | 10⁻⁴ V | 3 · 10⁻⁴ V | table rotations |
  | observer duty history step | 1.0 | 0.125 | Q16 range |
  | PLL low-EMF error | 10⁻⁶ | 10⁻⁵ | — |

- Results: tests/lib/foc + tests/lib/foc_fixed, 9 configurations (native_sim, native_sim/native/64 with ASan +
  UBSan, nucleo_c542rc build `CONFIG_FPU=n`), 486/486 cases.
- For F8: `foc_fixed.h` reuses the `foc.h` names, and `plant.h` includes `foc.h`: a fixed-build file must not
  include both (the plant needs its own types).

### F8.2, F8.4 Sim drive and motor_demo in both builds (2026-12-16)

- **tests/sim:** the eight drive-based suites (faults, startup, speed noise, HF injection cycle/start/robust, low
  speed, position) now talk to `drive.h` only (`drive_start()`, `drive_cc_t` …) and run on both cores; the fixed
  drive (`drive_fixed.c`) converts the SI settings to per unit and samples the plant in ADC counts (1.598 mA,
  1 mV) as the sim power stage does. `sim.c` and its five suites (current loop, observer, speed loop, plant,
  saliency) use the float building blocks directly and stay float-only (CMake picks the sources); the fixed
  equivalents are covered by the shared bodies in `tests/lib/foc` and by `tests/lib/foc_fixed`. `sim_motor` moved
  to `drive.c`.
- Fixed results: 47/47 cases on native_sim and under ASan/UBSan; float unchanged (94/94 incl. the float-only
  suites, no tolerance touched). Fixed-only tolerances:

  | Test | Float | Fixed | Why |
  |---|---|---|---|
  | steady speed (faults, startup) | 10⁻³ rad/s | 3 · 10⁻² rad/s (`DRIVE_WM_TOL`) | ADC counts: the speed ripples ±0.016 rad/s around an exact mean (49.99989 rad/s over 0.2 s at 50); the float drive samples unquantised (±3 · 10⁻⁴) |
  | per-turn detent alignment, lag spread after the new frame | < before compensation (l0) | < misaligned frame (l2) | the spread scatters by ~0.1° (float: l0 0.83°, l3 0.82°); fixed l0 0.75°, l1 0.73°, l2 0.94°, l3 0.87°. The exact frame check (10⁻⁴ rad, k = 3) passes in both |

- Bugs found: `drive_fixed.c` converted counts with `counts · 2¹⁷` in `int`: INT16_MIN (a NaN sample) overflowed
  to 0 and hid the over-current trip (`test_nan_reading`); then a left shift of a negative value (UBSan). Now
  `foc_q_sat((int64_t)counts · 2¹⁷)`, as `motor_fixed.c`.
- **motor_demo:** `demos.c` rewritten in integers (demos.h units: mrad, µrad/s inside, µNm, nNm for the residual
  friction, µs, knob angles in mdeg, ppm). Sines of the knob profile from an odd fifth-order fit of
  sin(π/2 · u) in Q30 (error 1.04 · 10⁻⁴); the raised cosine as 1 − sin²; damping constants 2√(kJ) at init
  (integer square root; the π of the detent spring cancels against degrees). `main.c` is integer in both builds:
  `mv_to()` / `mv_from()` / `tq_from()` convert at the `motor_value` boundary (the only per-build code); pot in
  ppm, touch path in counts / µV / mV / µA, logs and `demo show` printed without `%f`
  (`CONFIG_CBPRINTF_FP_SUPPORT` only in the native_sim conf, as before).
- New `tests/demos` (6 cases, native_sim + ASan/UBSan): knob torque at rest across all detents and both walls,
  up and down, against the v4 float formula in double: largest error 9.9 µNm of 58 mNm; detent bookkeeping
  identical; c_detent, c_wall within 10⁻³; damping at 5 rpm within 10 µNm; speed map ±1 mrad/s; friction table and
  the zero-friction hold; every input at the int32 extremes.
- Sim (native_sim, the same shell script on both builds: pot 800 in speed, app 2 pot 300, app 3 pot 900, knob +
  kick 40 mNm, zero friction + kick 20 mNm): the same commands (61.045 rad/s, −2.356 rad; multiturn 62.835 vs
  62.831 rad: the base is the rotor position at entry), positions held within 0.2°, both hold 999 rpm after the
  kick with 4.09–4.11 mNm.
- nucleo_c542rc motor_demo: float (FPU) flash 119 824 B, RAM 40 096 B; fixed (`CONFIG_FPU=n`) flash 125 020 B,
  RAM 46 696 B; no soft-float routine in the fixed image (`nm`).
- Twister (2026-12-16, all of `tests` and `samples`, native_sim + native_sim/native/64 + nucleo_c542rc builds):
  tests/lib, scale, power_stage, touch, demos 570/570; tests/motor + samples 178/178; tests/sim 94 float + 94
  fixed. Lint clean (format, checkpatch, analyzer); the reformat touched WIP files of F3–F8.

### F9.2 Bench, fixed build at 20 kHz (2026-12-16)

- nucleo_c542rc + IHM16M1 + FIT1036, 24.2 V, `CONFIG_PMSM_FOC_FIXED=y`, `CONFIG_FPU=n`, overlay
  `pwm-frequency-hz = <20000>; max-duty-permille = <950>`. motor_basic (with `CONFIG_LOG_MODE_IMMEDIATE`, RAM
  95.6 %): HFI start, polarity test, `motor pos 360` reached and held 360.0° within 0.3 s, `pos -720 300`,
  `pos 3600` exact, `speed 500` 488–501 rpm, back to rest. The earlier "−1000 rpm in position mode" did not
  recur. `motor speed 3000` stays at 1000 rpm: the nucleo overlay's `max-speed-rpm = <1000>` (the float build
  clamps the same).
- `late` grows by 21 per `motor start`: `power_stage_calibrate_offsets()` (256 PWM periods plus 1 ms polling)
  runs under the motor lock and the motor thread misses those periods; the code is shared by both builds. Not a
  fault (STOP, nothing to control); could be excluded from the count later.
- motor_demo fixed (flash 125 020 B, RAM 46 696 B): per-turn detent placed (k 4, correlation 51 %); speed;
  multiturn ±62.832 rad held within 0.1°; knob: a 120 mNm / 150 ms kick ends at detent 3 (end wall), 1.4° off;
  zero friction: a 15 mNm kick, then held at 884–890 rpm, residual friction learnt within ±51 µNm.
- `ps timing` (motor_demo, fixed, 20 kHz, RUN): ADC interrupt mean 35.8 µs, max 36.3–37.7 µs (72–75 % of
  50 µs), late 0. Float (FPU) at 36 kHz: 22.0 µs (F1.3): 1.63 ×. The first call after boot warns (cycle counter
  was off) and its mean is invalid.
- Container note: the ST-LINK VCP was attached after the devcontainer started; `/dev/ttyACM0` was missing although
  `/sys/class/tty/ttyACM0` existed (`mknod /dev/ttyACM0 c 166 0`). The pyOCD C5 pack was not installed
  (`pyocd pack install stm32c542rct6`).

### F9.1 Sizes and stopped-state timing (2026-12-16)

- **Flash / RAM** (nucleo_c542rc, default 36 kHz DT, linker summary; fixed = `CONFIG_PMSM_FOC_FIXED=y`,
  `CONFIG_FPU=n`):

  | | motor_basic float | motor_basic fixed | motor_demo float | motor_demo fixed |
  |---|---|---|---|---|
  | Flash | 106 132 B | 111 672 B | 119 824 B | 125 020 B |
  | RAM | 58 152 B | 64 784 B (98.9 %) | 40 096 B | 46 696 B |

  RAM +6.6 KB in both: per-cycle code copied to SRAM, `.ram_text_reloc` 9 216 → 14 848 B, `.ramfunc` 1 664 →
  2 400 B (`motor_fixed.c` hot part 1 618 B vs 902 B), bss +0.3 KB. motor_basic fixed at 98.9 % RAM is the build
  that bus-faulted at boot with deferred logging in F9.1 (no stack left); `CONFIG_LOG_MODE_IMMEDIATE` fits.
- **Core text** (functions in the core archive, `nm -S`): float 17 768 B, fixed 25 858 B (+1 264 B tables in
  rodata): **1.46 ×, acceptance "fixed ≤ float" missed.** Largest differences: `foc_cycle_step` 4 984 vs 3 272,
  `foc_seq_step` 4 328 vs 3 816, `foc_obs_step` 1 924 vs 504, `foc_current_step_ab` 796 vs 276, `foc_pi_step`
  396 vs 120, `emf_error` 688 vs 252, `omega_avg` 700 vs 388, plus helpers the float core gets from the FPU
  (`foc_q_gain_ratio`, `gmul64`, `foc_q_atan2`, `isqrt64`: ≈ 0.9 KB). Cause: every add, subtract and multiply
  saturates inline (64-bit sum or product, compare of the high word, the symmetric-range check), and every gain
  multiply has a variable 64-bit shift; the float core is one instruction per operation.
- `foc_q_add` / `foc_q_sub` with `__builtin_*_overflow` (ADDS + branch instead of a 64-bit sum and
  `foc_q_sat`; same results, incl. −FOC_Q_MAX for INT32_MIN): core 25 858 → 25 132 B (−726 B), motor_basic RAM
  −240 B. Tests unchanged and passing (tests/lib, tests/sim, tests/motor, native_sim + ASan/UBSan).
- **Stopped state, fixed, 20 kHz** (F0.2 instrumentation, scratch patch): `foc_cycle_step` 260 cycles (float
  FPU 273), `foc_seq_step` 266 / 270 / 381 min / mean / max (float 276 / 288 / 1131); ISR run 7.37 µs mean
  (float 7.1 µs at 36 kHz). Running-state numbers not taken: the 24 V supply was off (vbus 0.12 V,
  under-voltage fault at `motor start`). From F9.2: running ISR 35.8 µs fixed (20 kHz) vs 22.0 µs float.
- Decisions (user): core text ≤ 1.5 × float (acceptance row changed); the fixed build runs at 20 kHz via
  `samples/motor_basic/boards/nucleo_c542rc_fixed.overlay` (fixed nucleo scenarios of motor_basic and motor_demo).
  The F9.1 boot fault with deferred logging (fixed motor_basic, 20 kHz) no longer occurs (RAM 98.3 %, booted and
  `motor status` answered); root cause not identified.

### F9.1 Running-state step cycles (2026-12-16)

- Same scratch instrumentation as F0.2 (DWT cycles around `foc_cycle_step` / `foc_seq_step`, `ps timing` run time),
  motor_basic, 24 V, motor unloaded, 1 s windows. Float measured at 20 kHz (like for like) and at its 36 kHz default.

  | | stopped | 0 rpm (HFI) | 150 rpm | 400 rpm (observer) |
  |---|---|---|---|---|
  | `foc_cycle_step` float | 302 | 2 826 | 2 829 | 2 653 |
  | `foc_cycle_step` fixed | 266 | 4 493 (1.59 ×) | 4 491 (1.59 ×) | 4 145 (1.56 ×) |
  | `foc_seq_step` mean float | 269 | 1 938 | 1 707 | 1 465 |
  | `foc_seq_step` mean fixed | 254 | 3 354 (1.73 ×) | 3 183 (1.86 ×) | 2 915 (1.99 ×) |
  | ISR run float 20 kHz | 7.6 µs | 24.4 µs (49 %) | 24.4 µs | 23.2 µs |
  | ISR run fixed 20 kHz | 7.6 µs | 35.8 µs (72 %), max 36.3 | 35.7 µs | 33.3 µs |
  | ISR run float 36 kHz | 7.6 µs | 24.4 µs (89 %) | 24.4 µs | 23.2 µs |

- Fixed costs ≈ 1.6 × float per cycle (saturating 64-bit products and variable gain shifts vs single FPv5
  instructions, see "F9.1 Sizes"); the ISR as a whole 1.47 × (the ADC/driver part is shared). At 20 kHz the fixed
  build leaves 28 % of the period, at 36 kHz it would not fit (35.8 µs > 27.8 µs). The 1 ms step: fixed max 4 123
  cycles, about 3 % of a millisecond. Stopped state equal (no math runs).

### F9.2 motor_demo fixed on the bench, 24 V (2026-12-16)

- Fixed motor_demo (20 kHz overlay; flash 124 292 B, RAM 46 344 B): all five applications start and hold
  (speed, position 0.0°, multiturn, knob detent 0, zero friction residual 0 µNm). ISR run 33.4 µs mean, max 35.4 µs
  (71 %), end max 37.3 µs, late 0 in every application. Float motor_demo (36 kHz): 22.0 µs, max 25.1 µs (90 %).
- Touch: read 38 µs / detector 11 µs per 1 ms step (float 29 / 58 µs, ISR preemption differs); loop step
  1.33 ms mean (float 1.47 ms, `k_msleep(1)` on 1 ms ticks: both expected).
- **False double tap** at an application switch: fixed 2 in 20 switches (`demo app`/`demo next`, nobody touching), float 0 in
  20. `touch.c` is shared integer code, so the difference is in the input: likely the start transient at 20 kHz
  PWM (HFI and offset calibration excite the housing differently from 36 kHz). Not fixed (low priority, user
  2026-12-16); a real double tap by hand still to be tried. Candidate fix: gate the detector for the restart time
  after a switch (as it is gated after a detection). In FEATURES.md.

### F10 Close (2026-12-16)

- v6 goal, results and decisions moved to DESIGN.md ("v6 goal", "Decisions (v6)"); the v1 "Numerics" row points
  there. PLAN.md marked done and kept as the record. Open: double tap by hand in the fixed build; false double tap at
  a switch in the fixed build (FEATURES.md).

### F9.2 Double tap by hand, fixed build (2026-12-16)

- Fixed motor_demo at 20 kHz, 24 V, user tapping the housing: the counter in `demo touch` went 7 → 8 over ≈ 25 double
  taps (one detected, app 1 → 2); a few earlier ones switched (3 in 1 min while the console was recorded). Float in v4:
  81 of 84. Together with the false taps at a switch ("F9.2 motor_demo fixed"): **the housing touch does not work
  in the fixed build.** Not investigated (user: note it in FEATURES.md); suspect the front end level at 20 kHz
  (pump output ∝ f_PWM before the inversion) and thresholds tuned at 36 kHz. No `demo touch log` taken.

### v6 review: series taken over step by step (2026-12-16)

- The seven unpushed v6 commits (F8.2 … F10, touch note) were applied one at a time, each built and tested before
  the next (tests/sim float + fixed 148/148 incl. demos and touch; tests/lib, sim, motor on native_sim + ASan/UBSan
  912/912 after the `foc_q_add/sub` change; fixed nucleo builds of motor_basic and motor_demo: 20 kHz overlay
  applied, no soft-float symbol).
- **Bug, `demos.c` knob damping:** `c · wd / 1000 · 700 · pct` in `int64_t` overflowed for a large `inertia`
  with `demo damp 300` (UBSan: −1.0 · 10¹⁸ · 700). The FIT1036 (J 24 000 nkg m²) had a margin of 2.4 ×. Now
  `c · wd / 10⁶` first (< 4.7 · 10¹²), the percentage clamped to 0..1000; `tests/demos` `test_knob_damping_extremes`
  (inertia INT32_MAX, damp 300, int32 speeds: torque opposes the motion) fails on the old code, passes now.
- **`motor_fixed.c`:** `ang_q()` / `ang_m()` serve the excitation only; without `CONFIG_PMSM_MOTOR_EXCITE` they
  were "defined but not used" (twister error). Inside the `#if` now; build-only scenarios
  `pmsm.sample.motor_basic{,.fixed}.noexcite` (the fixed one errored before the fix).
- **`power_stage_scale.h`, general hook:** `PMSM_PS_CURRENT_LSB_UA()` / `PMSM_PS_VBUS_LSB_UV()` knew the sim
  compatible and fell back to the STM32 shunt formula for any other: an out-of-tree stage only worked because its
  property names matched the STM32 ones. Now chosen by property for any compatible: `current-lsb-microamps` /
  `vbus-lsb-microvolts`, else the 12-bit shunt set, else an undeclared identifier naming the properties stops the
  build. `tests/scale` `test_ps_lsb_any_driver` with two `vnd,` test bindings (both forms).
- Housing touch, fixed build: not reproduced. On the bench today the PA4 pump output reads 0–1 counts in the float
  build at 36 kHz too (r = V_d / V_bus = 209 · 10⁻⁴, motor at 270 rpm, 24.2 V): the front end gives no signal now,
  so the float/fixed comparison at 20 kHz without a hand was not possible. Expected from the front end alone at
  20 kHz: k = R_L f C_m 0.080 → 0.044, v_out −43 %, ratio noise ≈ 1.75 × (FEATURES.md item stands).

## v8: speed-up of both cores (2026-12-20)

Review of two earlier drafts (`tmp/fixed-opt-v8.patch`: fixed core, `tmp/float-opt.patch`: float core and ISR glue),
taken over step by step on branch `fixed-point` after verification; each step built, tested and measured before the
next. User rule: optimise wherever control is not visibly affected; Claude decides and commits.

### Method

- **On-target core benchmark** (scratch app, not committed): the sim drive (`tests/sim/src/drive.c`, plant +
  core + sequencer, FIT1036 salient plant, HFI config; plant with one substep) on nucleo_c542rc at 144 MHz, core in
  SRAM (`CONFIG_PMSM_RAM_TEXT`), DWT cycles around `foc_cycle_step` / `foc_seq_step` / `foc_speed_step` via
  `--wrap`, IRQs locked per call. Deterministic: same input every run. Phases: stop, HFI hold at 0 rpm, 150, 400,
  −150 rpm (HF path), v1 drive at 150 and 400 rpm (align/I/f/observer, no HFI). Drive at 20 kHz in both builds.
- **Bit-exactness**: FNV hash of every duty, θ̂, ω̂, |ê| per phase; a change counted as exact only with all hashes
  unchanged.
- **Bench** `ps timing` with the motor running: not possible, the 24 V supply was off (vbus 0.04 V). Stopped-state
  ISR measured instead (motor_basic, both builds).

### Review findings on the drafts

- **O1 gain multiply** (v8): `foc_q_gmul_sh` allows sh + extra = 63, where the fast path shifted an `int32_t` by 32
  (undefined). Fast path limited to sh 31..62; `test_gmul_exact` extended to 63.
- **O1 size**: both paths inline at every gain site cost 1.2 KiB SRAM text; fixed motor_basic no longer linked (RAM
  overflow 560 B, 1 024 B with O7), fixed core text 1.56 × float (limit 1.5 ×). Now only the sh 31..62 path inline,
  the general path one function in `q.c`; the eight per-cycle sites with gains ≥ 1/8 (EMF normalisation, HF error,
  HF schedule, speed average; found with a call-site histogram on the host) use `foc_q_gmul_big()` (general formula
  inline). Result: faster than the all-inline draft (HFI hold 3 816 vs 3 835 cycles) and smaller than the baseline.
- **O2/O3** (fixed square roots): gain only ≈ 40 cycles (1 %), kept (error ≤ 3e-6, +134 B). They flipped
  `tests/sim` `test_over_current`, which injected exactly `i_trip`: the sign of the ±1 mA no-load phase current
  decided the trip. Now 1.1 · `i_trip` (both cores; a test input, not a tolerance).
- **O4** (speed average in the thread): kept as drafted. Checked: lock-free ring read (14-entry margin, retry), the
  window refinement, behaviour in STOP (value held as before; zeroed on the first step after a restart). Status and
  trace now see ω̂_f updated per sequencer step; the HF schedule uses a value ≤ 1 ms old.
- **O7** (shared sin/cos): exact; float −50 cycles, fixed HF path ±0 (its sin/cos is a cheap table lookup), Clarke
  once −140 on the fixed v1 path.
- **Float C1–C7, I1–I3**: verified as drafted (C1: `foc_sincos` gives the same result below π/4; C2: `step_mix`
  always runs `emf_error`; C3: rings index the same entries; C5: `foc_wrap_pi` rounds, so one wrap is enough; I3:
  enable pins start inactive and `enable` masks the ADC interrupt). The draft left fixed `sample_current()` in flash
  for lack of RAM; with the RAM now free it went to SRAM — and exposed the boot fault below.

### Main stack overflow at boot (fixed build)

- Fixed motor_basic with `sample_current()` in SRAM halted at boot: `K_ERR_STACK_CHK_FAIL` in thread `main` (PSPLIM
  guard; garbage PC in the frame). Boots with `CONFIG_LOG_MODE_IMMEDIATE`. Same symptom as v6 "F9.1 boot fault with
  deferred logging", root cause not found then.
- Cause: device init runs on the main thread's stack (1 024 B). `motor_num_init()` held copies of `foc_cycle_cfg` and
  `foc_seq_cfg` (508 B frame) under `foc_cycle_init()`. High-water mark (stack pre-filled, 2 KiB): **1 056 B**.
  Depends on inlining, so unrelated changes made it come and go.
- Fix: each configuration in its own non-inlined function. Fixed 1 056 → **848 B**, float **624 B**. Both builds of
  motor_basic and motor_demo boot.

### Before/after

`foc_cycle_step`, mean cycles per call (on-target benchmark, 20 kHz drive, 144 MHz; max within +30 of the mean):

| Phase | Fixed base | Fixed after | Saved | Float base | Float after | Saved |
|---|---|---|---|---|---|---|
| stop | 223 | 233 | −10 | 245 | 251 | −6 |
| HFI hold 0 rpm | 4 103 | 3 578 | 525 (12.8 %) | 2 360 | 1 983 | 377 (16.0 %) |
| 150 rpm (HF blend) | 4 197 | 3 581 | 616 (14.7 %) | 2 362 | 1 985 | 377 (16.0 %) |
| 400 rpm | 3 954 | 3 343 | 611 (15.5 %) | 2 296 | 1 914 | 382 (16.6 %) |
| −150 rpm | 4 206 | 3 591 | 615 (14.6 %) | 2 362 | 1 985 | 377 (16.0 %) |
| v1 150 rpm | 3 591 | 2 852 | 739 (20.6 %) | 1 895 | 1 520 | 375 (19.8 %) |
| v1 400 rpm | 3 599 | 2 853 | 746 (20.7 %) | 1 895 | 1 520 | 375 (19.8 %) |

Step by step (HFI hold / 150 rpm / v1 150 rpm):

| Step | Fixed | Float | Exact |
|---|---|---|---|
| Base 3079c2a | 4 103 / 4 197 / 3 591 | 2 360 / 2 362 / 1 895 | — |
| O1 gain fast path (all inline) | 3 872 / 3 955 / 3 335 | — | yes |
| O7 shared sin/cos, Clarke once | 3 876 / 3 957 / 3 195 | 2 307 / 2 310 / 1 817 | yes |
| General gain path out of line, `_big` sites | 3 857 / 3 947 / 3 222 | — | yes |
| O2/O3 fixed square roots | 3 816 / 3 908 / 3 184 | — | ≤ 3e-6 |
| O4 speed average in the thread | 3 578 / 3 581 / 2 852 | 2 152 / 2 155 / 1 660 | window exact |
| C1–C4, C7 float redundancies | — | 2 018 / 2 020 / 1 521 | yes |
| C5, C6 | — | 1 983 / 1 985 / 1 520 | ≈ 1 ulp |

- Thread side (once per ms): `foc_speed_step` float 624, fixed 995 (0 rpm) – 1 284 cycles; `foc_seq_step` float
  245–284 → 260–293, fixed 309–314 → 341–349 (general gain path now a call from flash into SRAM). Net CPU: at
  20 kHz the average moved out of 20 cycles × ≈ 250–330 per ms.
- Expected bench ISR at 150 rpm, from the saved core cycles (not measured, no 24 V): fixed 35.8 → ≈ 31.5 µs (20 kHz,
  63 % of the period), float 24.4 → ≈ 21.8 µs (36 kHz, 78 %). Fixed at 36 kHz (27.8 µs) still does not fit.

Stopped-state ISR, `ps timing` mean (nucleo, 1 s windows):

| | Base | After |
|---|---|---|
| motor_basic float (36 kHz) | 7 104 ns | 6 139 ns (−13.6 %) |
| motor_basic fixed (20 kHz) | 7 250 ns | 6 194 ns (−14.6 %) |
| motor_demo float / fixed | — | 5 729 / 5 646 ns |

Sizes (nucleo_c542rc; fixed with the 20 kHz overlay and `CONFIG_FPU=n`; core text = `lib/foc*` archive):

| | Base | After |
|---|---|---|
| Core text float / fixed | 17 792 / 26 396 B (1.48 ×) | 19 090 / 26 778 B (1.40 ×) |
| motor_basic float flash / RAM | 106 124 / 58 152 B | 107 412 / 58 528 B |
| motor_basic fixed flash / RAM | 110 944 / 64 432 B | 110 792 / 63 368 B |
| motor_demo float flash / RAM | 119 892 / 40 096 B | 121 164 / 40 472 B |
| motor_demo fixed flash / RAM | 124 360 / 46 344 B | 124 192 / 45 280 B |

- Fixed motor_basic links no soft-float routine (`nm`). Float RAM +376 B: inlined PI and sin/cos in SRAM.
- Tests: `scripts/lint.sh` all steps (format, checkpatch, GCC analyzer, twister on native_sim,
  native_sim/native/64 with ASan/UBSan and nucleo_c542rc builds): 1 016 of 1 016 cases pass, tolerances unchanged.

Open: bench `ps timing` with the motor running in both builds (24 V off on 2026-12-20).

### Bench, motor running, 24 V (2026-12-21)

- nucleo_c542rc + IHM16M1 + FIT1036, 24.2 V, motor unloaded, AS5600 encoder connected. Builds as in "Before/after"
  (motor_basic with deferred logging: both builds boot). Base = 3079c2a built from a worktree, same bench.
- `ps timing` run mean (1 s window, after the start transient), motor_basic:

  | | stopped | 0 rpm (HFI) | 150 rpm | 400 rpm | −150 rpm |
  |---|---|---|---|---|---|
  | float 36 kHz, F9.1 base | 7.6 µs | 24.4 µs (89 %) | 24.4 µs | 23.2 µs | — |
  | float 36 kHz, after | 6.1 µs | 21.0 µs (77 %) | 21.0 µs | 19.8 µs | 21.0 µs |
  | fixed 20 kHz, F9.1 base | 7.6 µs | 35.8 µs (72 %) | 35.7 µs | 33.3 µs | — |
  | fixed 20 kHz, after | 6.2 µs | 31.1 µs (63 %) | 31.1 µs | 28.8 µs | 31.2 µs |

  Max within +0.4 µs of the mean, late 0 in every window. Saved −3.4 µs float, −4.7 µs fixed at 150 rpm
  (expected from the core benchmark: −2.6 / −4.3 µs). Fixed at 36 kHz (27.8 µs) still does not fit.
- motor_demo, all five applications: float 19.2 µs, max 19.5 µs (70 %; base 22.0, max 90 %), fixed 29.2 µs, max
  29.6 µs (59 %; base 33.4, max 71 %), late 0. Knob kick 120 mNm / 150 ms ends at detent 3, 1.1–1.2° off; zero
  friction 15 mNm kick held at 620–830 rpm; position 0.0°.
- motor_basic: `pos 360` / `pos -720 300` reached exactly in both builds; speeds 0 / ±150 / 400 rpm held.
- **Control unchanged**, `motor trace 10` (core stopped before the SWD read; halting it while running faults the
  drive), PLL speed SD / i_q SD, after vs base:

  | | 0 rpm | 150 rpm | 400 rpm | −150 rpm |
  |---|---|---|---|---|
  | float base | 29–31 rpm / 4.7 mA | 21.4 / 43 | 44.9 / 28 | 21.3 / 37 |
  | float after | 29–30 rpm / 5.7 mA | 23.5 / 41 | 45.0 / 25 | 19.3 / 37 |
  | fixed base | 23.7 rpm / 4.4 mA | 19.5 / 41 | 47.4 / 24 | 17.5 / 39 |
  | fixed after | 16–20 rpm / 2–11 mA | 17.8 / 40 | 47.9 / 24 | 21.2 / 40 |

  Differences within the run-to-run spread (float 0 rpm repeated three times each: 29.2–31.0 vs 28.5–30.0 rpm; fixed after
  0 rpm three more times: 15.8–16.6 rpm, 2.2–2.6 mA, so the 10.8 mA was one outlier).
- Base float at 89 % ISR load drops shell input characters while the motor runs (`moto status`); the after build
  does not. Bench scripts type one character per 10 ms since.
- Fixed motor_demo, zero friction kick: a false double tap switched to app 1 in 2 of 10 kicks. Encoder connected
  (extra ground path, touch is reliable only without it, user 2026-12-21): not counted against v8.
- Encoder disconnected, fixed motor_demo: 0 false taps in 10 zero-friction kicks and in 20 `demo next` switches
  (nobody touching; double-tap counter unchanged). Double tap by hand: works (user). This closes the F9.2 open
  points "double tap by hand" and "false double tap at a switch" for the fixed build: the cause was the encoder's
  ground path.

## v7: split-rate cycle (branch v7-split-rate, 2026-12-16; rebased on main after v8, 2026-12-21)

### S0.1 Plan (2026-12-16)

- Plan agreed with the user: PWM and HF injection at the high rate, controller at half that rate in a software
  interrupt one priority below the ADC ISR (PLAN.md). Reference: fixed build at 40 kHz PWM / 20 kHz injection /
  20 kHz control instead of 20 / 10 / 20.
- HF signal: Δi = v_h · T_PWM / L, so it is 0.5 × the fixed build's today and 36/40 = 0.9 × the float build's at
  36 kHz, which works. v_h stays unchanged at first.
- Not chosen: 20 kHz PWM with peak and valley updates. With low-side shunts the valley has no current to sample.

### S0.2 Divider and placement (2026-12-16)

- User: support a general divider N. The split's placement was left to Claude: numerics in the cores
  (`foc_cycle_fast`/`foc_cycle_slow`, host-testable) and the deferred interrupt in the power-stage class (per MCU).
  `control-divider` is a DT property on the power stage. Injection stays at f_PWM / 2 for any N; the slow path
  demodulates all N differences of its window, so odd N works too. The observer uses the fundamental duty.

### S2 Cores: fast and slow path (draft, 2026-12-17)

- Both cores: `foc_cycle_fast()` (sample + tag into the window, OC/OV/UV checks, A/B write, pair taken at the
  window's end, late count, fault latch until acknowledged) and `foc_cycle_slow()` (the rest). `foc_cycle_step()`
  was refactored into helpers shared with the slow path (`enter()`, `measure()`, `track_hfi()`, `track_emf()`,
  `check_flip()`, `clamp_ref()`); `tests/sim` output of the unsplit float and fixed drives is identical to the
  v6 baseline, byte for byte: N = 1 is bit-identical.
- Window: N + 1 samples, each with the tag (pair, set, on) of the write `delay` + 1 periods before it. The slow
  path rebuilds the applied voltage and the HF signs from the last 4 pairs (`pm[]`) instead of an A/B mean in the
  duty history. HF: per period the sign-weighted difference in that pair's axis, summed (the error and the
  polarity measurement are ratios); `di_min` from T_PWM = T_c / N.
- Angle advance (1.5 N + delay) T_PWM (THEORY.md, "Split cycle"). With the unsplit 1.5 T_c the sim lost 0.014 rad
  of angle (a stale status: the status angle refers to the window's last sample, so `drive.c` takes the plant
  angle there).
- Shared tests `tests/lib/foc/src/test_split.c` (alternation, adoption at the window end, tags with the delay,
  overrun and LATE, fault latch and ack for OC/OV/UV/EXT, slow-path states, A − B = 2 v_h along the axis) pass in
  both cores; `test_nonfinite.c` (`foc_hfi_eps`, split with every bad input, a window with bad `n`, unknown tags
  and bad samples) and `test_extreme.c` (random settings, pairs and windows) pass under ASan/UBSan. One finding in
  the extreme test: a pair with duty 0 and a random sequence number is written as is; pairs only come from
  `foc_cycle_slow()`, so the fast path does not clamp (one less operation per period).

### S3 Sim and motor glue (draft, 2026-12-17)

- `tests/sim` split scenarios (`CONFIG_TEST_DRIVE_DIV`, plant at T_c / N): N = 2 float and fixed, N = 3 float.
  Changes, each because the split behaves differently by design, never for the fixed build's sake: cycle counts in
  PWM periods (`DRIVE_CYCLES`); `drive_until()` runs to the window's end (N = 3 showed an apparent 179° slip
  from the status before the flip); fault tests allow up to N − 1 periods to the FAULT status (the outputs go off
  in the period itself); startup allows 2N − 1 periods with the outputs off.
- HF noise in the split is larger at the same v_h: per window of N = 2 the error comes from 2 i₁ − i₀ − i₂ (√6 σ)
  for the signal one unsplit difference gives (√2 σ): √3. Measured in tests/motor at standstill: HF error rms
  0.042 (unsplit) vs 0.071 rad (split), ratio 1.70. Noise-free runs show no bias (slot fit −0.0381 for N = 1 and 2).
  Noise-limited tolerances in the split get `DRIVE_HF_TOL` (× 1.5) or a √3 factor; two statistics at 1–2 rpm are
  skipped above N = 2 (`DRIVE_SKIP_NOISY`). N = 3 fixed misses the speed target in `test_reversal_and_blend`: no
  fixed N = 3 scenario (N = 3 is not a reference configuration).
- Two motor tests checked one snapshot of a noisy value and passed by luck in the unsplit build too: standstill
  speed (samples ±0.3 rad/s, unsplit and split, the angle held within 1° el) and the HF error per trace sample
  (unsplit max 0.113 of 0.15). Now rms/mean over the window; `test_hold_zero_with_load_step` (sim) speed snapshot
  0.16..0.68 rad/s across cores and splits gets `DRIVE_HF_TOL`.
- Motor glue: `on_sample()` runs `foc_cycle_fast()` and, at a window's end, publishes the window and pends the
  deferred callback; `on_deferred()` runs `foc_cycle_slow()` and publishes pair, status and trace. Excitation stays
  in the fast path at T_PWM: its 2 kHz response at 40 kHz is 0.35 A of 0.5 (less peaking from the shorter delay;
  0.55 at 20 kHz). `tests/motor` split scenarios (40 kHz, N = 2) pass in both cores, with and without HFI;
  `test_late_fault` delays the deferred callback (`power_stage_sim_deferred_delay()`) and sees `FOC_FAULT_LATE`.
- SRAM: with `CONFIG_PMSM_RAM_TEXT` the relocated split code is kept even unreferenced (Zephyr's relocation names
  each section): motor_basic fixed on the C542 went from 64 432 B (98.3 %) to 3.8 KiB over. Now
  `CONFIG_PMSM_FOC_SPLIT` (default n): unsplit 64 752 B (98.8 %, +320 B: the pair history in `foc_cycle` and the
  refactor). Split (fixed, `nucleo_c542rc_split.overlay`) needs `CONFIG_PMSM_MOTOR_TRACE_SAMPLES=768`: 62 232 B
  (95.0 %), flash 116 184 B; no soft-float symbol in `nm`. motor_demo split: float RAM 44 440 B, fixed 51 312 B.
- STM32 deferred vector: TIM1_CC (39), `interrupts = <39 0>` with the zero-latency ADC interrupt. `ps timing`
  prints the deferred run time (wall clock, preemptions included) and overruns. Built, not yet on the bench (S4).

### Rework on main after v8 (2026-12-22)

The first v7 draft (2026-12-17, on v6) was redone commit by commit on top of v8 instead of being applied as is. Its
findings below were checked against the new code; numbers marked "draft" were measured there and not repeated.

- v8 changes the split had to follow: the speed average is in the thread (`push_angle()` in `track_emf()`/
  `track_hfi()`, `foc_speed_init()` next to `foc_fast_init()` in the motor glue and the sim drives, the slow path
  takes `omega_f` from the command like the unsplit cycle); `emf_mag()`; `sincos_of()` + `foc_current_step_sc()` in
  the slow path; `foc_hfi_cur()` (float) and `h[0]` (fixed); `hot_get()`/`hot_set()` in `motor.c`; the v8
  `MOTOR_HOT` `sample_current()` (fixed) is kept out of line, now with three callers. The v8 main-stack fix
  (`init_cycle()`/`init_seq()` `__noinline`) already covers the draft's boot fault.
- Carried in from the draft's first bench read (stopped, fixed split: deferred run 22 µs, 1.7 % overruns): the
  struct copy of `foc_win` and the compound-literal pair compiled to picolibc's byte-wise `memcpy()`/`memset()` in
  flash, ~12 µs per window. Here from the start: `win_copy()` copies the n + 1 used entries, the pair is set field
  by field.
- N = 1 bit-identical: `tests/sim` output (durations filtered) of both cores, refactored unsplit build against the
  v8 build before the refactor: 0 differing lines.
- Two test changes beyond the draft, both noise, not bias:
  - `tests/sim` `test_reversal_and_blend`: the 0 rad/s snapshot jitters with HF noise (unsplit +0.07..+0.14 rad/s,
    split −0.19..−0.31 against a bound of 0.3); fixed split failed at −0.307. Bound now 0.05 |target| +
    `DRIVE_HF_TOL` · 0.3.
  - `tests/motor` `test_reversal_and_blend` (HFI): one snapshot of status speed against the plant (split 4.02 vs
    5.20 rad/s, bound 1.0). Now 20 samples 10 ms apart: mean error within 0.3, rms < 1.0. Unsplit rms 0.42..0.49,
    split 0.56..0.65, |mean| ≤ 0.08 across runs.
- `power_stage_stm32_timing()` copied and reset the counters while the deferred interrupt could update them: now
  masks `def_irq` too (it masked only the ADC interrupt).
- Sizes on nucleo_c542rc (FLASH / RAM, B):

  | Build | unsplit float | unsplit fixed | split float | split fixed |
  |---|---|---|---|---|
  | motor_basic | 108 444 / 58 904 | 112 132 / 63 728 | 111 892 / 55 808 | 116 292 / 61 368 |
  | motor_demo | 122 008 / 40 824 | 125 380 / 45 640 | 125 464 / 44 896 | 129 548 / 50 448 |

  Unsplit RAM +376 / +360 B against v8 (the pair history in `foc_cycle`); split motor_basic uses
  `CONFIG_PMSM_MOTOR_TRACE_SAMPLES=768`.

### S4 Bench, motor running, 24 V (2026-12-22)

nucleo_c542rc + IHM16M1 + FIT1036, 24.2 V, unloaded. motor_basic and motor_demo, split overlay (40 kHz, N = 2,
TIM1_CC `<39 0>`) unless noted. `ps timing` means over a quiet window (no shell input), 144 MHz.

- **Fixed split 40 / 20 kHz does not fit with HFI.** Stopped: ADC run 6.8 µs, deferred 4.0 µs, over 0. `motor start`
  trips `FOC_FAULT_LATE` every time, within a few windows of entering HF_LOCK: deferred run 55.5 µs (wall clock) of
  a 50 µs window. A capture at the trip (temporary) showed the last pair answering window k while the fast path was
  at k + 2: three late windows in a row, the LATE logic working as designed. With the fault disabled (temporary
  `FOC_LATE_MAX`) the CPU saturates: the shell starves (board reset to stop it).
  - Slow-step cost, DWT with interrupts masked around `foc_cycle_slow()` (temporary), HF_LOCK/RUN, 85 k steps:
    mean **5 350 cycles** (37.2 µs; min 4 549, max 5 529), against **3 581** for the whole unsplit `foc_cycle_step()`
    at 150 rpm (LOG.md, "Before/after"). +49 %: the second `foc_svpwm()` (set B), `window()` (Clarke of N + 1
    samples, the tag/pair lookups, duty means), five general gain multiplies (`foc_q_gmul_slow_`: `k_div` = 1/N is
    above the inline range), the pair metadata. No call into flash on the HF path (disassembly: only
    `foc_hfi_reset()` at a reset and the 64-bit division in `fill_status()` during POLARITY, both as on v8).
  - Budget: 37 µs + two ADC preemptions (2 × 6.8..9.7 µs) + the start latency ≈ 53 µs > 50 µs. 36 / 18 kHz
    (temporary overlay): same, LATE at start (deferred 55.6 µs of 55.6). Needs either a cheaper slow path
    (≈ −1 000 cycles: one SVPWM plus a linear B set, `k_div` as a shift for N = 2^k, …) or a slower rate.
- **Fixed unsplit 20 kHz** (regression check of the refactor): 150 rpm run mean 31.7 µs (v8: 31.1), late 0; RAM
  63 728 B boots.
- **Float split 40 / 20 kHz works**, motor_basic:

  | | stopped | 0 rpm (HFI) | 150 rpm | 400 rpm | −150 rpm |
  |---|---|---|---|---|---|
  | ADC run mean | 6.4 µs | 6.5 µs | 6.5 µs | 6.5 µs | 6.5 µs |
  | deferred run mean | 4.3 µs | 30.2 µs | 30.2 µs | 28.6 µs | 30.2 µs |
  | deferred end max after pend | 16 µs | 43.2 µs (86 %) | 43.4 µs | 41.1 µs | 42.9 µs |
  | over (per quiet window) | 0 | 0 | 0 | 0 | 0 |

  Speeds held (0.9 / 158 / 397 / −150 rpm), `pos 360` and `pos -720 300` exact. Trace at 150 rpm (every 10 control
  steps): ω̂ SD 22.9 rad/s el, i_q SD 38.7 mA (v8 unsplit float: 23.5 / 41, LOG.md "Bench, motor running"). Own slow
  step ≈ 30 − 2 × 6.5 = 17 µs against 13.8 µs for the unsplit `foc_cycle_step()` (1 985 cycles).
- **Overruns while typing**: windows with shell input show `over` 1..76 and deferred end up to 54 µs. The UART
  interrupt is at priority 0 like the deferred one and delays its start (REVIEW_GUIDE R-28). No LATE trip (never 3 in
  a row), but not "must be 0". Fix candidate: the UART (and other priority-0 sources) at priority 1 in the overlay.
- **motor_demo float split**: all five applications run (speed, position 0.0°, multiturn, knob, zero friction):
  deferred 27.8 µs, end ≤ 43.7 µs, over 0 in quiet windows; ADC run max 19.3 µs while a switch sound plays
  (excitation in the fast path), late windows only around switches (no trip).
- **Float unsplit 36 kHz**: 150 rpm run mean 21.5 µs (v8: 21.0), late 0, RAM 58 904 B boots.
- The status counter `late` is the motor thread's missed periods (v1), not the split's late windows: those show as
  `over` in `ps timing` and as `FOC_FAULT_LATE`.

### S4 Per-function benchmark, fixed core (2026-12-22)

On-target benchmark as in v8 (LOG.md, "Method": the sim drive, HFI config, salient plant, 144 MHz, SRAM, IRQs locked
per call; scratch app, not committed), `CONFIG_TEST_DRIVE_DIV` 1 and 2 at the same controller period (50 µs), so
the gains are identical. The cycle.c helpers temporarily `noinline`, DWT around each call (≈ 10 cycles each).
Cycles per controller step at 150 rpm:

| Part | Unsplit `foc_cycle_step` | Split `foc_cycle_slow` | Δ |
|---|---|---|---|
| `enter()` | 180 | 175 | 0 |
| `window()` | — | 1 142 | +1 142 |
| `measure()` | 31 | 32 | 0 |
| `track_hfi()` (observer, PLL mix, HF error) | 1 730 | 1 728 | 0 |
| `foc_current_step_sc()` | 674 | 675 | 0 |
| `foc_svpwm()` | 420 | 867 (twice) | +447 |
| `fill_status()` | 89 | 92 | 0 |
| rest (unsplit: HF split, Clarke, Park, duty history, injection; split: A/B vectors, pair metadata) | 659 | 439 | −220 |
| total | 3 785 | 5 152 | +1 367 |

- Without the probes: 3 799 vs 5 095 (HFI hold 3 794 / 4 977, 400 rpm 3 602 / 4 667); fast path 237 per PWM
  period. The controller math (observer, PLL, current loop) runs once per window and costs the same in both.
- The +1 367: `window()` replaces the unsplit input stage (≈ +920 net) and the second SVPWM (+447).
  `window()` has no flash calls; it calls `duty_mean()` 3 times and `foc_q_gmul_slow_` twice (the 1/N gain).
  `foc_q_gmul_slow_` per step: 0.05 in both builds (wrapped count), so no gain fell off the inline path.
- Unsplit regression: 3 799 against v8's 3 581 in the same app (+218, 6 %); bench ISR +0.6 µs. Not explained yet.

### S4 Cheaper fixed slow path: tried (2026-12-22)

Same per-function app as above (scratch), DWT around `foc_cycle_slow()`, 150 rpm, 144 MHz, SRAM; baseline reproduced
exactly (4 977 / 5 095 / 4 667 at hold / 150 / 400 rpm). Target was ≈ −1 000 cycles (LOG.md, "S4 Bench").

| Change (divider 2) | hold | 150 rpm | 400 rpm | Kept |
|---|---|---|---|---|
| baseline `-Os` | 4 977 | 5 095 | 4 667 | — |
| `window()` grouped by pair (one Clarke + Park per pair, int64 sums) | 5 769 | 5 887 | 4 881 | no |
| `window()` v2: per-set duty differences and injection vector precomputed in `foc_pair_meta`, no `duty_mean()` | 4 915 | 5 032 | 4 527 | no |
| v2 + one SVPWM call for both sets (shared `foc_q_recip()`) | 4 951 | 5 068 | 4 549 | no |
| baseline, whole app `-O2` | 4 569 | 4 651 | 4 222 | — |
| v2, whole app `-O2` | 4 565 | 4 648 | 4 050 | — |

- Grouping: the generic-N loop holds ≈ 20 live 64-bit values; GCC spills them and copies the group structs
  (first build also called `memset` in flash for two compound literals: 6 609). With N = 2 a window usually
  holds two pairs anyway (the delayed tag), so there is nothing to share.
- v2 alone: `window()` 1 142 → 1 005 cycles, total −63 (meta writes and code alignment eat the rest; moving code
  shifts any function by ±20 cycles). At `-O2` it gains nothing with HFI.
- Shared reciprocal: no gain. `foc_q_recip()` costs little; most of `foc_svpwm()` is the inverse Clarke,
  min/max and three saturating duty scalings, which stay per set.
- CPI ≈ 2–2.5 over the slow step (≈ 400 instructions in `window()` for 1 005 cycles): the cost follows the
  instruction count of the saturating Q3.28 code, spread over the whole step (observer 516, PLL mix 908,
  current loop 971 incl. PI, SVPWM 2 × 423). No single part saves 1 000.
- ADC ISR (motor_basic fixed split, motor stopped, temporary DWT probes): ≈ 955 cycles per period. Flags 38,
  ADC reads 62, offsets/shortest window/break poll 137, callback 635 (fast path incl. sample conversion 213,
  window copy + pend 80 per period, outputs 122), duty shift 28, `timing_record` 55. Spread too; ≈ 1 500 cycles
  per window at divider 2 go to the ISR glue, twice that of the unsplit cycle.
- **Divider 3** (committed code, `-Os`): slow step 5 417 / 5 426 cycles (hold / 150 rpm), fast 227 per period.
  At 40 kHz: 37.7 µs + 3 × 6.8 µs ISR + ≈ 1.5 µs ≈ 60 µs of the 75 µs window (≈ 80 %), injection still 20 kHz,
  controller 13.3 kHz.
- Budget at divider 2 with the best result (`-O2`, 4 650 ≈ 32.3 µs): ≈ 47 µs of 50 µs at 40 kHz (94 %), of
  55.6 µs at 36 kHz (85 %). `-O2` for lib/foc_fixed alone not measured for RAM (motor_basic split at 94 % of
  64 KiB with `CONFIG_PMSM_RAM_TEXT`).

### S4 Split overhead against unsplit, second pass (2026-12-22)

Per 50 µs at 40 / 20 kHz the split did more work than the unsplit cycle at 20 kHz: two ADC interrupts (≈ 740
cycles of glue each) and a slow step of 5 095 cycles against one ISR and 3 799 (bench app, 150 rpm). CPI over
this code is ≈ 2–2.5 from SRAM (one SRAM on the C542; flash with ICACHE is worse in the drive: 6 680), so cycles
follow the instruction count.

| Change (fixed core, divider 2, 150 rpm) | Slow step |
|---|---|
| baseline | 5 095 |
| set B from set A: `foc_svpwm_hf()`, A by SVPWM, B = A − 2 Clarke⁻¹(v_h)/v_bus (A's common mode; one reciprocal) | |
| applied voltage of a pair = v_c (the current loop keeps v_c within `svpwm_vmax` − v_h, so A never clamps) | |
| `window()`: no per-sample duty means; saturating int32 sums (int64 ones spilled: 107 of ≈ 400 instructions were loads/stores) | 4 308 |
| per-sample axis for the HF steps again (one Park per HF sample) | 4 400 |

- Stages with probes (150 rpm): `window()` 654, both duty sets + pair data 728 (was 519 + 358 + 138), the
  rest as before (observer + PLL 1 833, current loop 785, `enter()` 228).
- HF steps summed in abc and turned once with the newest pair's axis (4 308): `sim_position.test_repeatability`
  trend 0.50° (limit < 0.5°; baseline 0.44°). With the per-sample axis: 0.33°, passes.
- `sim_low_speed.test_1rpm` asserts the stick-slip baseline (stuck > 30 %, lag > 3°); the committed split is at
  stuck 30 %, lag 3.23°, so any change can tip it either way.
- `sim_hfi.test_angle_map_shifts_lock`, error against the target at th0 = +0.40 / −1.00 / +1.30:
  unsplit float −0.48 / +0.04 / −0.53°, unsplit fixed −0.59 / −0.17 / −0.35°, split float +0.78 / −0.35 /
  +0.85°, split fixed committed +0.52 / −0.01 / +1.03°, with this pass +0.54 / −0.01 / +1.07° (tolerance
  1.05° split). **The split has a bias of ≈ +1.3° at standstill in both cores**, before this pass. Open.

### S4 Single-priority split, prototype (2026-12-22)

The slow step runs in the ADC interrupt (zero-latency, above every kernel interrupt) at the window's end, after
the duty is written; the next period's interrupt starts late (`CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` keeps the
deferred interrupt for comparison). The core is unchanged: a pair answering window w is taken at the end of
w + 1, so the step has a whole window. `ps timing` gains `late2` (two late interrupts in a row: a duty missed its
peak) and `lost` (ended after the second peak).

- Bench, motor_basic fixed, 40 / 20 kHz, 24 V, `motor start 0`: the CPU saturates in the ADC interrupt (halted
  in `foc_q_sin_quarter`, exception 48), the shell starves; reset. Slow step with glue on target (DWT, 3 s): 96 k
  windows at 30–40 µs, max 5 039 cycles (35 µs).
- ADC interrupt, average per period while running (DWT probes): flags 31, ADC reads 51, offsets / phase drop /
  break 114, fast path with conversion 291, outputs 111, duty shift 24, timing 59, plus entry and callback hops:
  ≈ 700–950 cycles a period, ≈ 230 of them the core.
- Window: 2 × ≈ 700 glue + 2 × 230 fast + ≈ 4 600 slow ≈ 6 400 cycles ≈ 45 µs of 50 µs; the zero-latency
  interrupt leaves the threads too little. The second interrupt's glue is the largest split overhead left.

### S4 Window callback: store-only periods, one step per window (2026-12-22)

As if the controller ran at f_PWM / N. In periods 1..N−1 the STM32 driver only stores the four raw ADC
values and writes the held pair's next set (no conversion, no checks: the hardware break is the instant
backup). At the window's end it picks each sample's drop phase from the sets written, takes the pending pair,
writes the duty, converts the N samples and calls one window callback. The core's new `foc_cycle_win()` does
one step on them: no fast path, no tags. The pair and set behind each sample follow from the pipeline (the
pair of window w's step is written in the last period of w + 1 and the first N − 1 of w + 2; a sample shows
the write `delay` + 1 periods before it). The checks run on the window's last sample only (`enter()`, as
unsplit). The HF steps are summed in abc and demodulated once, in the mean axis of the two pairs behind them.
The duties go straight into the pair (the fixed core's `foc_pair_meta.d` is gone).

- Bench (motor_basic fixed, 40 / 20 kHz, 24 V, DWT probes): odd-period interrupt **307 cycles (2.1 µs)**;
  window-end interrupt 6 109–6 394 cycles. Unsplit fixed at 20 kHz, the same probes: 4 848 cycles per
  interrupt (`ps timing`: 32.5 µs, 65 %).
- Stages per window, window step against the unsplit step (cycles): enter 218 / 140, inputs (`window_n` /
  `foc_hfi_split` + duty-to-voltage) ≈ 800 / 323, observer + PLL 2 039 / 1 893, current loop ≈ 810, both sets
  ≈ 750 / 662, status 133–277 / 136. Fewer pair lookups did not change `window_n`: its cost is the 64-bit
  Clarke / Park / mean arithmetic (≈ 300 instructions at CPI ≈ 2.5 from SRAM), as in every step.
- Motor running, no probes, `ps timing`: run mean 21.1–21.7 µs per period, so ≈ 43 µs per 50 µs window
  (≈ 87 %); end max 44.4 µs; `late2` 0, `lost` 0. HFI hold (polarity 0.927), 150 rpm (HFI weight 0.26) and
  400 rpm (EMF) run. The shell responds, but the UART drops characters while typing (REVIEW_GUIDE R-28):
  the bench script sends one character every 3 ms.
- A batch fast path (`foc_cycle_fast()` over the N samples in one call) changed nothing (617 against 589
  cycles stopped): the cost was the tag work itself, not the calls. Dropped.
- With the deferred scheme gone from the window build, `foc_cycle_fast()` / `foc_cycle_slow()` (≈ 2.2 KB) stay
  linked into SRAM (relocated code is kept); RAM 97.6 %.
- Excitation in window mode: it runs once per window and its duty applies a window later than unsplit, so
  more peaking at 2 kHz (0.69 A at 0.5 A reference, `test_excite.c` bound 0.75 there). The sim power stage
  reports the break at the window's end, as the STM32 driver does.
- Sim harness (`tests/sim`): emulates the driver side (stores, sets in turn, pair taken at the next window's
  end) and runs `foc_cycle_win()`.

### S4 Fast fixed-point arithmetic, CONFIG_PMSM_FOC_FIXED_FAST (2026-12-23)

The fixed core spends most of a step in saturating 64-bit sequences (SMULL, rounding add, a 3-instruction
range check, the INT32_MIN fix-up; ADDS + branch for sums). With the Cortex-M33 DSP extension
(`__ARM_FEATURE_DSP`): `foc_q_add/sub` by QADD / QSUB, `foc_q_mul`, Park and inverse Park by SMMULR / SMMLAR /
SMMLSR (the high word: 24 fractional bits, rounded) and SSAT 28 + ×16, Clarke as a chain of three such products
(no intermediate saturation). C versions with the same results on the host. Opt-in (accuracy: products to
6e-8 per unit; the saturated maximum is 15 LSB below FOC_Q_MAX).

| motor_basic fixed, nucleo, HFI hold / 150 rpm (`ps timing` run mean) | default | fast |
|---|---|---|
| unsplit 20 kHz, per cycle | 32.5 µs | 30.3 µs (−7 %) |
| split 40 / 20 kHz, per window (2 periods) | 43.4 µs | 40.6 µs (−6 %) |
| RAM (split build) | 97.6 % | 92.6 % |

- Allowing INT32_MIN (no fix-up after QADD / SSAT) gave 28.6 / 38.6 µs (−12 / −11 %), but the core negates
  computed values without `foc_q_neg()` (HFI, PLL, sequencer): UBSan found the first one at once in
  `tests/lib/foc_fixed` extreme tests. Kept the symmetric range.
- Tests: `pmsm.lib.foc_fixed.fast` (UBSan; the exact-rounding test skipped, 1-LSB tolerances to 16 LSB, the HFI
  error curve 2e-5 → 1e-4), `pmsm.sim.fixed.fast` (all pass, unchanged tolerances), `pmsm.sim.fixed.split.fast`
  (only the open split angle bias, `test_angle_map_shifts_lock`), `pmsm.lib.foc_fixed.fast.build`.
- Motor runs in both builds (HFI hold, polarity found, 150 rpm).

### S4 Split angle bias: HF noise (2026-12-23)

The two `pmsm.sim.fixed.split` failures (`test_angle_map_shifts_lock`, `test_hand_snap_back`) were not a bias of the
fixed core. Sim, 1.5 V injection, `DRIVE_SPLIT` 2 against 1, both cores:

- Map test: the error was read at one instant. Split − unsplit varied +1.4 / −0.4 / +1.3° over the three angles and
  scaled with 1 / v_h (3 V: +0.64°, 0.75 V: +2.5°), the same in float and fixed. Over a 20 ms mean: unsplit within
  0.08° of the expected lock, split within 0.24°. The test now takes that mean.
- Clamped rotor, 1 ms means of the angle error: unsplit 0.55°, split 0.79° (fixed) / 0.77° (float) rms. The √2 is
  physics: at 40 kHz the HF current step halves (v_h T_PWM / L) while the samples only double.
- Free rotor at hold (friction, detents): split sticks and slips. Fixed split limit-cycles ±0.4° mech at ≈ 5 Hz
  (rest 0.8–1.1° mech, fails < 1°), float split rests 0.0–0.3° (passes by margin; its step test already settled
  in 960 ms with −0.8° end). Hold i_q sd at 70 Hz: unsplit 13.7 mA, float split 20.3, fixed split 34.9. Speed
  scale (w_meas/w_m 0.993–1.000) and angle error under motion are the same in all four builds.
- With 3 V at N = 2 (the 20 kHz HF current): rests within 0.07° in both cores, fixed = float, hold i_q sd 11.7 mA.
- Change: `tests/sim/src/hfi_cfg.h` injects 1.5 V × N, the map test averages the error over 20 ms. Product default
  (binding 1.5 V) unchanged; open: N × v_h for the split overlays, to be checked on the bench.

### S4 Fixed split at 36 / 18 kHz, -O2; window build cleanup (2026-12-24)

Rates for the fixed split (user, 2026-12-24): 36 / 18 / 18 kHz, whole app at `-O2` (`CONFIG_SPEED_OPTIMIZATIONS`).
Not yet on the bench: no debug probe was visible (`pyocd list`: none).

- New `samples/motor_basic/boards/nucleo_c542rc_fixed_split.overlay`: 36 kHz, divider 2, max duty 910 ‰ (2.5 µs
  low-side window), no `interrupts`. Used by the `fixed.split.nucleo` scenarios of motor_basic and motor_demo,
  which add `CONFIG_SPEED_OPTIMIZATIONS=y`. `nucleo_c542rc_split.overlay` (40 / 20 kHz) stays for the float core.
- The STM32 driver's build assertion "control-divider > 1 needs interrupts" is gone: only the deferred callback
  needs the vector, and `power_stage_register_def_cb()` already returns -ENOTSUP without it.
- Dead deferred code: hidden `CONFIG_PMSM_FOC_SPLIT_DEFERRED` (y without a `pmsm,motor` or with
  `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED`); without it the cores leave out `foc_fast_init()`, `foc_cycle_fast()`,
  `foc_cycle_slow()` and their helpers (`FOC_NO_DEFERRED`), the motor glue its `motor_num_fast/window/slow()` and
  the `struct foc_fast` member. motor_basic fixed split (40 kHz, `-Os`): RAM 92.6 → 89.3 % (≈ 2.1 KiB); `nm`: only
  `foc_cycle_win` left. With `-O2`: 93.5 % (61 256 B), flash 53 %; motor_demo fixed split `-O2` 76.8 %; no
  soft-float symbols.
- Side effect: `slow_body()` (fixed) has one caller left; inlined, GCC's `-Wstringop-overflow` under ASan
  (`pmsm.motor.fixed.split.sanitize`) reported `p->d` as a 2-byte region (false positive). `slow_body()` is
  `noinline`, as it was out of line with two callers.
- R-28 candidate: `fifo-enable` on USART2 in both split overlays (8-byte RX FIFO, 87 µs per character at 115200
  against a window step of ≈ 40 µs above the UART). Open: whether that is the cause (bench).
- Tests: full twister (native_sim, native_sim/native/64, nucleo_c542rc builds) passes; the five long sim split
  scenarios timed out under the parallel load (rc −9) and pass alone (300 / 300 cases). Lint (format, checkpatch,
  sca) clean.
- Bench open: `ps timing` at 36 / 18 kHz `-O2` (expect ≈ 37 µs of 55.6, `late2`/`lost` 0), UART typing test,
  N × v_h (4.5 V against ≈ 6 V; hold i_q sd, angle noise; cap vbus-min / 4).

### S4 Bench: fixed 36 / 18 kHz -O2, UART, HF amplitude, float 72 / 36 (2026-12-24)

nucleo_c542rc + IHM16M1 + FIT1036, 24.2 V, unloaded, motor_basic unless noted; `ps timing` over ≈ 2 s windows.
The shell is driven by a scratch script that types one character every 3 ms, or pastes a whole line at the line
rate (one character every 87 µs), and checks the echo.

- **Fixed split 36 / 18 kHz, `-O2`** (`nucleo_c542rc_fixed_split.overlay`): run mean 18.9 µs per period (hold,
  150 rpm; 17.5 at 400 rpm), so ≈ 37.7 µs per 55.6 µs window (68 %); step max 36.7 µs, end max 38.5 µs;
  `late2` 0, `lost` 0 in every window. HFI hold (polarity 0.924), 148.7 / 399.8 rpm held, back to 0. Status
  `late` (motor thread) 6 since boot, not growing while typing. motor_demo fixed split: position app holds,
  18.0 µs per period, end max 36.7 µs, `late2` / `lost` 0.
- **UART (R-28): the cause was the CPU load at 40 kHz, not missing a FIFO.**

  | Build (fixed), shell typing while running at 150 rpm | 3 ms per character | pasted lines |
  |---|---|---|
  | 40 / 20 kHz `-Os`, no FIFO | 0 of 52 commands lose characters | 4 of 62 (`ps iming`, `motor gins`) |
  | 40 / 20 kHz `-Os`, RX FIFO | — | 0 of 124, but `lost` 1 in two timing windows |
  | 36 / 18 kHz `-O2`, no FIFO | 0 of 52 | 0 of 124 |
  | 36 / 18 kHz `-O2`, RX FIFO (committed overlay) | 0 of 52 | 0 of 124 |
  | unsplit 20 kHz (reference) | 0 of 42 | 0 of 124 |

  At 40 kHz the window step and the store-only interrupt leave gaps of ≈ 7 µs per 50 µs; a pasted burst then
  overruns the 1-byte RX register. At 36 kHz the gaps are ≈ 18 µs. The FIFO stays in both split overlays (free).
- **HF amplitude at N = 2.** N × v_h (9 V) is not allowed: the build asserts v_h ≤ vbus-min / 4 = 5.0 V. 1 kHz
  traces (`motor trace 18`, unsplit `20`), three per point, standard deviations:

  | Build (fixed) | v_h | hold i_q | hold hf_eps | hold ω_f | 150 rpm i_q | 150 rpm hf_eps |
  |---|---|---|---|---|---|---|
  | unsplit 20 kHz | 4.5 V | 4.1 mA | 0.78° el | 1.29 rad/s | 40.4 mA | 1.40° el |
  | split 36 / 18 kHz | 4.5 V | 2.8 mA | 0.88° el | 0.94 rad/s | 40.8 mA | 1.47° el |
  | split 36 / 18 kHz | 5.0 V | 2.1 mA | 0.78° el | 0.75 rad/s | 40.3 mA | 1.40° el |

  The bench split costs ≈ 13 % angle noise at 4.5 V, not the √2 of the sim (the sim has no other noise sources;
  on the bench the current-sense noise is shared). Hold i_q is lower split (the controller runs at 18 kHz against
  20, and the 1 kHz trace sees less aliasing). 5.0 V gives the unsplit angle noise; 150 rpm is the same in all
  three. Kept 4.5 V (product default): 5.0 V sits on the vbus-min / 4 limit and was not checked by ear.
- **Float split** (`nucleo_c542rc_split.overlay`, window callback): 40 / 20 kHz end max 34.5 µs of 50 µs (hold,
  ±150 rpm; 33.0 at 400 rpm), `late2` / `lost` 0; was 43.2 µs with the deferred interrupt. **72 / 36 kHz does not
  fit** (temporary overlay, max duty 820 ‰): stopped already 13.6 µs of the 13.9 µs period, running every window
  `lost`, −150 rpm not held (−222 rpm). 40 / 20 stays the float example. FPU stacking is inside these numbers
  (the window step runs at zero latency over float threads); not separated.

### S4 Bench by hand, fixed split 36 / 18 kHz (2026-12-24)

motor_demo fixed split (`fixed.split.nucleo`, 36 / 18 kHz, `-O2`), user at the bench: the housing double tap
switches applications as it should (S4.3); audible noise and bridge temperature OK (S4.2). S0.3 skipped (user):
the per-function benchmark (LOG.md, "S4 Per-function benchmark, fixed core") covers it.

### S5 Close (2026-12-24)

- v7 goal, results and decisions moved to DESIGN.md ("v7 goal", "Decisions (v7)"); power-stage contract there and
  THEORY.md "Split cycle" (diagram regenerated) describe the window callback, the deferred scheme as the prototype.
  PLAN.md marked done and kept as the record. Open: bridge temperature numbers (judged OK by the user); the excitation
  at T_c (FEATURES.md); the split overlay as the default fixed nucleo overlay (FEATURES.md).

## v5: winding resistance and temperature (2026-12-11)

- 2026-12-11 (W0.1): Plan reviewed with the user (PLAN.md). The square-wave HF response is not used as the R
  sensor: 1 K is ≈ 0.04 % of the HF signal, and the in-phase HF part includes eddy currents (Z1.2) and dead time. R
  comes from the low-passed fundamental voltage balance, with the HFI angle (independent of R) at standstill and RLS
  for R and ψ on the EMF observer. Reference: soaked ambient during development, climate chamber for acceptance.
- 2026-12-11: AS5600 re-mounted and `enc map` at 1 A redone by the user (`samples/hfi_bench/src/enc_cal.h`): offset
  29.186° → 32.409°, the second-harmonic cosine term 3.844° → −0.353°; all other terms ≤ 0.63°.
- 2026-12-11 (W0.2): IP search (web, not an FTO; PLAN.md, "IP / patents"). Active claims found all need something
  the plan does not do: a current or HF injection for R (TI US9413282, GM US8866428, ABB US7969112, ebm-papst
  US11183959), an encoder angle with joint L_d/L_q RLS (US12395106), dead-time compensation from the motor angle
  (NSK US11097772), a speed-gated coolant thermal impedance (GM US8487575), ψ from winding temperature (Konica
  Minolta US9929686). Expired prior art covers the plan's core: R from the voltage balance with bridge-drop
  compensation (Daikin US7265954), dead-time compensation from the current sign (Denso US5903128), thermal model
  with a Kalman update from a resistance-derived temperature (Square D US7570074). Consequence: the optional
  one-sign i_d excitation needs an FTO against TI US9413282 before it is designed.

#### Eddy saliency: HF sweep against the injection frequency

- 2026-12-14 (bench, method): `samples/hfi_bench` built with `pwm-frequency-hz` 8000 / 12000 / 20000 / 36000 (f_h =
  f_PWM/2), `hfi sweep <Vh> 0 0 100 36`, three sweeps each, 36 kHz repeated at the end. V_h·T_s = 72 µVs throughout
  (V_h 0.58 / 0.86 / 1.44 / 2.59 V), so the ripple current and the dead-time volt-seconds are about the same at every
  frequency. The sweep's L ignores the R drop; corrected with L = L_meas·tanh(x)/x, x = R·T_s/(2L), R = 2.53 Ω (DC).
  Dry run on native_sim (`salient.overlay`, no eddy currents in the plant): no trend in the corrected k_s
  (24–28 %, scatter from the moving simulated rotor).
- 2026-12-14 (bench, 24.2 V, rotor free at 80.0° el, moved ≤ 0.24° el): **no sizable eddy saliency.**

  | f_PWM | f_h | L_d µH raw / corrected | L_q µH raw / corrected | k_s raw / corrected | Axis vs enc d |
  |---|---|---|---|---|---|
  | 8 kHz | 4 kHz | 456 / 437 | 878 / 868 | 31.6 / 33.0 % | 5.1° |
  | 12 kHz | 6 kHz | 435 / 426 | 862 / 858 | 33.0 / 33.6 % | 5.2° |
  | 20 kHz | 10 kHz | 419 / 416 | 845 / 843 | 33.7 / 33.9 % | 5.3° |
  | 36 kHz | 18 kHz | 408 / 407 | 820 / 819 | 33.6 / 33.6 % | 5.3° |

  Repeat at 36 kHz: the same within 1 µH and 0.1 % k_s. L_d falls 7.0 % and L_q 5.7 % from 4 to 18 kHz, k_s changes by
  ≤ 1 point and not monotonically: consistent with eddy currents that screen both axes almost equally (inferred from
  the L drop, not measured directly). Saturation stays the main source of the saliency. 20 → 36 kHz PWM costs no k_s;
  L is 2–3 % lower at 18 kHz than at 10 kHz (the open `hfi sweep` item of "PWM 36 kHz").
- Interpretation: the rotor ring is a continuous steel cylinder, the same from every rotor angle, so its eddy currents
  lower L_d and L_q alike; the stator laminations probably do too. The magnets are separate pieces on the d axis:
  d flux drives one loop over the whole face, q flux reverses across the magnet and drives two smaller ones, so magnet
  eddies lower L_d more (the same sign as saturation). Small here: skin depth in NdFeB ≈ 4 mm at 18 kHz (typical
  ρ ≈ 1.4 µΩ·m) against magnets ≈ 5 mm wide (22 poles) and an estimated 1–2 mm thick. The larger drop of L_d has that
  sign, but 0.6 points of k_s is too close to the uncertainty of the R correction to attribute.
- Limits: one rotor position (k_s varies 22–36 % with position, Z1.2); an eddy effect already fully developed below
  4 kHz would not show; the R correction uses the DC value and matters most at 8 kHz (4 % of L_d), so the L trend is less
  certain than the flat k_s.

#### W2.1 plant: dead time, bridge, warm winding

- 2026-12-14 (W2.1): `lib/plant` gets the bridge resistance apart from the winding, R(T) of the winding, one thermal
  node (copper loss from the integrated i², so the ripple counts) and an inverter with dead time. With `t_dead` > 0
  the legs switch within the period and each edge is delayed or not by the leg current at that moment; with
  `t_dead` = 0 the cycle-averaged path is unchanged (every printed number of the existing sim suite is identical).
- Check against the bench (M5.2 dead time: 12.1 V, duties 50/47/53 %): sim 0.128 A and 0.495 V at the motor, measured
  0.13 A and 0.495 V, with t_d = 160 ns, 1.93 Ω + 0.6 Ω. A consistency check, not an independent one: the 0.6 Ω came
  from the same measurement (t_d from the scope edges).
- With HF ripple the two edges of a leg see opposite current signs near zero: 1.5 V injection at 20 kHz and 5 mA DC
  lose 0 V instead of 102 mV; at 0.5 A the full 102 mV. So the compensation (W3.1) needs the current at the two
  edges, not only the mean current.
- The error is V_bus·t_d/T_s: 39 mV at 12.1 V / 20 kHz (M5.2), but 138 mV per leg at 24 V / 36 kHz (calculated), 184 mV
  along the current vector, 15 % of R·i at 0.5 A ≈ 48 K. 1 ns of t_d is then ≈ 0.3 K: t_d, known to ± 30 ns, has to be
  measured far better in W1.2.
- Not modelled: the high and low side of a leg have the same resistance (the shunt is only in the low side, so the
  real leg resistance depends on the duty), iron and friction heat.

#### W2.2 hot motor: what a wrong R costs the drive

- 2026-12-14 (W2.2): sim, 24 V, 20 kHz, winding + 40 K (ΔR = 0.30 Ω), controller with 2.53 Ω ("cold") or the true
  2.83 Ω ("hot"), imposed rotor speed except for the I/f start. Ideal inverter / with 160 ns dead time:

  | Case | Cold R | Hot R |
  |---|---|---|
  | 1: hold 1 A, \|ê\|/ψ in rad/s el (blend starts at 100) | 31.6 / 42.2, HF weight stays 1 | 0.7 / 10.7 |
  | 1: stop from 300 rpm in 10 ms at 1 A, max angle error | 6.4° / 7.4° | 4.1° / 6.6° |
  | 300 rpm, i_d = 0, i_q = 1 A, angle error | 1.10° / 1.08° | 1.09° / 1.07° |
  | 2: 300 rpm, i_d = +0.5 A, angle error | −2.4° / −3.9° | 0.3° / −1.2° |
  | 2: 300 rpm, i_d = −0.5 A, angle error | 3.0° / 4.4° | 0.4° / 1.8° |
  | 3: I/f start, 30 mNm friction, max error after handover | 5.7° / 7.5° | 1.4° / 2.7° |
  | 3: I/f start, 2 mNm friction | 7.8° / 10.3° | 5.2° / 13.7° |
  | 4: 0.8 A step, time to 90 % (no overshoot) | 0.65 ms | 0.55 ms |

  All I/f starts (8 angles × 3 friction levels) succeed in every variant.
- Reading: nothing the demo does (i_d = 0, HFI start) gets measurably better apart from ≤ 2.3° in an abrupt stop. The
  remaining 1.1° at 1 A is not R (the same with the true value). R̂ helps with i_d ≠ 0 and in the I/f handover, where
  the dead time costs about as much as the 40 K.
- Correction to the plan's "speed error ΔR·i_q/ψ": it is in \|ê\|/ψ (+8.9 % at 1 A, 300 rpm), not in the PLL speed, which
  is the angle's rate and exact in steady state (< 0.01 %).
- Recommendation: R̂ and T̂_w stay a measurement, W4.1 dropped until a use of i_d ≠ 0 (field weakening) or a motor with
  I/f start needs it. Decided (user, 2026-12-15): R̂ for the temperature only, not for the angle; W4.1 dropped.

#### W3.1 bridge model

- 2026-12-24 (W3.1, decisions): the compensation corrects only the voltage the R estimator sees, in the 1 ms thread;
  duties, observer and ISR unchanged (user). Float core first, fixed-core port before W4.2 (user; PLAN.md W3.5).
- 2026-12-24 (W3.1): `foc_bridge_dead_time()` (`lib/foc/bridge.c`): the dead-time voltage of one PWM period from the
  samples at both ends (i0, i1), the duties, the rotor axis and V_bus. Per leg: loss = V_bus·t_d/T_s·(g(i_rise) +
  g(i_fall))/2, g = clamp(i/i_dead) (node capacitance; 0 = hard sign), the whole pulse if shorter than the rise
  delay; the same edge rules as the plant. The current at each edge is rebuilt from the node waveforms: L·di/dt =
  v_node − (e + R·i0) − R·(i − i0), e + R·i0 constant over the period and solved so the current ends at i1, R to first
  order, L_d / L_q in the rotor frame, the edges walked in time order with their delays, two passes.
  `foc_bridge_drop()`: per-leg d·R_hs + (1 − d)·(R_ls + R_shunt), on-resistances with a board-temperature coefficient.
- Check against the switched plant (`tests/sim/src/test_bridge.c`): 24 V, 36 kHz, 160 ns, L_d / L_q 472 / 807 µH
  (linear), HF 2.59 V along d where used. Residual = plant's applied voltage minus Clarke(d)·V_bus minus the model,
  per period, per 72-period (2 ms) block, and along the current (what R sees). Naive = full V_dt with the sign of each
  leg's mean current. V_dt = 138 mV per leg.

  | Case (i_dead 20 mA) | Per period max | 2 ms blocks max | Naive blocks max | Along i: plant / model |
  |---|---|---|---|---|
  | Hold 0.5 A, 48 angles, no HF | 0.8 mV | 0.84 mV | 84.4 mV | −173.83 / −173.82 mV |
  | Hold, HF, DC swept −0.3 … +0.3 A on 12 axes | 3.7 mV | 1.75 mV | 179 mV | −128.99 / −128.78 mV |
  | 100 rpm, 0.5 A on q / with HF | 0.9 / 2.2 mV | 0.30 / 0.36 mV | 30 / 47 mV | −173.87 / −173.87, −173.27 / −173.26 mV |
  | 300 rpm, 0.5 A on q / with HF | 1.4 / 3.4 mV | 0.24 / 0.22 mV | 16 / 17 mV | −173.85 / −173.85, −173.18 / −173.17 mV |
  | 3 mA rms noise on i0, i1: 300 rpm HF / 100 rpm | 41 / 22 mV | 1.46 / 2.20 mV | | unchanged |

- Steps that got there (hold with HF, i_dead 20 mA, 2 ms block max): ripple from the switching pattern alone 9.1 mV;
  edges in time order with their delays and a second pass 8.5 mV; the R·i drop with the ±76 mA HF ripple inside the
  period (≈ 3 mA at the edges) 1.75 mV. Without HF the edge delays did most of it (9.3 → 0.9 mV). An earlier form
  took the HF voltage as input instead of i1; it cannot know that the period's own dead-time voltage alternates
  between the two HF half-periods, i1 does.
- **Hard sign (i_dead = 0)** stays chaotic near zero, in the plant as in the model: the leg with the lowest duty
  switches around the all-high zero vector, where the current is flat, so both its edges see the DC value and the
  ripple does not smooth it; a fraction of a mA decides the sign. 2 ms blocks up to 92 mV (one leg), the mean along
  i within 2.6 mV (1.9 % of V_dt, hold with HF). How soft the real edges are (i_dead) is a W1.2 measurement; if they
  are hard, the estimator has to gate out operating points where a leg's DC current is within the ripple of zero.
- Not modelled: the EMF changing within a period, saturation of L_d / L_q, a low-side pulse shorter than the dead
  time (the maximum duty prevents it). The plant still has one t_d and one bridge resistance for all legs; per-leg
  values and the duty-dependent drop are checked by algebra only. Cost: two walks of ≤ 6 edges, 14 evaluations of the
  node flux (no sincos); thread only.

#### W3.2 R estimator

- 2026-12-24 (W3.2, decisions, Claude; user to review): one estimator for both angle sources, on the fundamental
  voltage balance per PWM period, `foc_resist_period()` (`lib/foc/resist.c`). Per period: the voltage at the motor =
  Clarke(d)·V_bus + `foc_bridge_dead_time()` + `foc_bridge_drop()`, minus the flux change of the inductances
  (L_d / L_q at θ̂₀ for i₀ and at θ̂₀ + ω̂·T_s for i₁: the next PLL angle carries 0.8° of HF noise, estimated ≈ 84 mV per period
  through (L_q − L_d)·i), rotated to the mid angle: z_d = R·i_d, z_q = R·i_q + ωψ. R is then the winding and leads
  only (the bridge has its own tempco, T_pcb). Blocks of n_block periods (block means are exact for a model linear in
  i and ω); a block passes four gates (half its periods usable, |ī| ≥ i_min, range of |i| ≤ di_max, range of ω ≤
  dw_max) and updates a Kalman filter on (R, ψ), random walks. "RLS with forgetting" of the plan, as a Kalman filter
  with additive process noise: an unobservable direction (ψ at standstill) grows linearly to its prior instead of
  exponentially (no wind-up), and the variance is the output the plan asks for. No affine bias term (IP table, SKF).
- Input meant to come from the ISR as two consecutive periods per thread step (W4.2: a store of ≈ 12 words, the
  rest in the thread). Pairs, because an L error turns the ±2.6 V of the HF square wave into an error of alternating
  sign that a pair cancels.
- Sim (`tests/sim/src/test_resist.c`): closed-loop drive, 24 V, 36 kHz, HF 2.59 V, 160 ns dead time with i_dead 20 mA
  in plant and model, saturating L_d / L_q in the plant (the model linear), 2 mA sample noise, controller with the
  cold R, two periods per ms, 20 ms blocks, prior R = cold winding ± 0.2 Ω, ψ ± 5 %. Error as temperature,
  (R̂ − R_w) / (R_w0·α):

  | Case (0.5 A on q, stiff rotor) | Error | σ (filter) |
  |---|---|---|
  | Hold, cold / +30 K, 2 s | −0.11 / −0.14 K | 0.75 K |
  | +30 K, 0.5 s hold, then 100 rpm (HF blend), 2 s | +0.50 K | 1.39 K |
  | +30 K, 0.5 s hold, then 300 rpm (EMF observer), 2 s | −0.40 K | 1.47 K |
  | +30 K, ψ −3 %, 300 rpm without a hold | −30.3 K (ψ̂ +3.5 %) | 22.6 K |
  | the same, then i_q steps 0.25 / 0.5 A every 0.5 s | −1.33 K (ψ̂ +0.10 %) | 1.20 K |
  | +30 K, ψ −3 %, 1 s hold, then 300 rpm | +0.47 K (ψ̂ −0.07 %) | 1.08 K |

- Observability, as expected: at one (i_q, ω) point only R·i_q + ωψ is seen; started cold at speed, the filter splits
  the 30 K error between R and ψ by their prior variances (−30 K, ψ̂ +3.5 %). A hold (ω = 0) or a change of i_q / ω
  separates them; every start has the HF lock at standstill, and a load or speed change at speed does it too. For
  W1.1 / W4.3: score the speed runs after a hold under load, or with a load step.
- Gates: no current → every block "low current", R̂ unchanged, its variance grows; a ramp to 300 rpm in 0.1 s (69 rad/s
  el per block against dw_max 30) → those blocks "unsteady", R̂ unchanged (−0.01 K). A slower ramp (23 rad/s per
  block) passes the gate and stays within 0.6 K: the per-period flux term covers the transients the gate lets
  through.
- Not yet: the self-heating track (needs W3.3), a dead-time mismatch (t_d, i_dead) against the K budget (W1.2 values
  first), the hard-sign case (i_dead = 0), the fixed core (W3.5). Cost per period: one bridge-model call (two edge
  walks), two Park pairs, two sincos (the ω̂·T_s and ω̂·T_s / 2 turns); at two periods per ms negligible in the thread.

#### W2.2 test in the split scenarios

- 2026-12-24 (W2.2, split scenarios): `test_hot_motor.c` failed in `pmsm.sim.split` / `split3` (I/f handover 27.8°
  against < 20°, hold false EMF 52.8 rad/s against < 50, EMF angle with i_d = +0.5 A −6.9°). Not the split cycle: the
  PWM runs N times faster with the same 160 ns, so the dead-time voltage V_bus·t_d/T_PWM is N times the 20 kHz one.
  The test now scales t_d by 1 / N, so every scenario sees the 20 kHz dead-time voltage the table in "W2.2 hot motor" is about.
  The `*.split.sanitize` scenarios ran into the 900 s twister timeout in a full run (native split 790–890 s):
  `tests/sim` timeout 1800 s.

#### W3.3 thermal model

- 2026-12-24 (W3.3, decisions, Claude; user to review): `foc_thermal_predict()` / `foc_thermal_update()`
  (`lib/foc/thermal.c`). One node, C·dT_w/dt = P − (T_w − T_amb)/R_th, P = 1.5·R(T̂_w)·|i|² + p_w1·|ω| + p_w2·ω²;
  Kalman filter on (T_w, T_amb), the prediction exact for P held over the step, random walks on both (T_w: model
  error, T_amb: drift). Soaked start: T_w = T_amb = t0 with one fully correlated variance, so the first R measurement
  sets both. No speed gate, T_amb estimated, no coolant input (IP table, GM US8487575). ψ̂ not used.
- Input: **each block's own R measurement**, not R̂. R̂ is a random-walk filter: its errors are correlated from block to
  block and it lags (in the self-heating sim below R̂ is 5.4 K behind the winding at the end). `foc_resist` now gives
  `r_meas` / `r_meas_var`: the scalar measurement that takes the prior marginal of R to the posterior one
  (k = 1 − P_post/P_pri, z = R_pri + (R_post − R_pri)/k, var = P_pri·P_post/(P_pri − P_post)), independent of earlier
  blocks. Exact at standstill (the q equation then sees R alone), the marginal of R at speed. Nothing else in the
  estimator changes (the W3.2 numbers are the same).
- Synthetic (`tests/lib/foc/src/test_thermal.c`; reference node in double, C 10 J/K, R_th 20 K/W, τ 200 s: a guess for
  the FIT1036 until W1.3; measurements with 2 K noise every 20 ms or every 2 s while |i| ≥ 0.3 A; max error from 1 s
  after the first measurement):

  | Case | Heat (0.8 A, 300 s, +32 K) max | Cool (600 s, no measurements) max |
  |---|---|---|
  | Model right, every 20 ms | 0.40 K | 0.15 K |
  | Every 2 s, C ×1.2 / R_th ×0.8 | 2.15 K | 2.27 K |
  | C ×0.8 / R_th ×1.2 | 1.99 K | 3.70 K |
  | C ×1.2 / ×0.8 | 2.14 / 1.99 K | 2.80 / 4.26 K |
  | R_th ×1.2 / ×0.8 | 2.05 / 2.05 K | 1.73 / 1.93 K |
  | C ×0.8 and R_th ×0.8 (τ −36 %) | | 5.83 K (out of the 5 K target) |

  Ambient +10 K over 40 min, 0.6 A on/off every 2 min: T_w within 1.5 K, T̂_amb 2.2 K behind (amb_rate 0.05 K/√s;
  0.02 left it 4.6 K behind). Soaked 6 K above the start guess: one measurement (0.5 K) moves T_w and T_amb to
  within 0.3 K.
- Reading: with measurements, the model constants hardly matter (≤ 2.2 K, mostly the 2 s gaps); without, the
  cool-down error is set by τ = C·R_th. W1.3 has to get τ within ≈ 25 %, or the target fails between estimates.
- Closed loop (`test_self_heat` in `tests/sim/src/test_resist.c`): drive as in W3.2, hold 0.8 A, plant node 0.5 J/K
  / 20 K/W (τ 10 s so 4 s of sim heat it 12.6 K), the model with the same constants, mean |i|² of the two samples
  per ms. T̂_w within 0.22 K of the plant from 0.5 s on, σ 0.48 K. The 199 block measurements: mean −0.08 K, sd 2.23 K,
  but the stated σ is ≈ 3× that (rms z 0.34): the block noise (spread of z within a block) counts the HF's
  alternating errors, which the block mean cancels. Conservative, so the filters are slower than they could be,
  not wrong; a pair-wise spread would fix it (open).
- Not yet: the over-temperature derating and the wiring (W4.2), the fixed core (W3.5), the real C, R_th and speed
  loss (W1.3).

#### W3.5 fixed core

- 2026-12-24 (W3.5, decision, user): the v5 estimators in the fixed core use **int64 in the thread** (PLAN.md,
  decisions): Q3.28 for the states, int64 with 56 fractional bits for the variances (σ_R ≈ 1 mΩ is a 1e-8 pu²
  variance: 270 LSB in Q3.28), int64 µ°C for temperatures. The v6 rule against Q32.32 stays for the per-cycle path.
- 2026-12-24 (W3.5): `lib/foc_fixed/bridge.c`, `resist.c`, `thermal.c`, the float files' structure. Choices:
  - Bridge model: times within the period as fractions of it, the flux as ts / L (current per voltage and period)
    and R ts / L, so every intermediate stays inside ±8 pu; init rejects ts / L > 4. The board temperature in
    milli-°C, the coefficient in ppm/K. Q16 duties cannot say 1: a leg at 65535 switches (test case adapted).
  - Kalman products Q56 × Q28 need 128 bits: `foc_i64_muldiv()` (`q.c`, 32-bit halves and a 64-step division,
    rounded, saturating), checked against the host's `__int128` on native/64 (200 000 random and edge triples) and
    exactly on 32-bit native_sim where the product fits 63 bits. `foc_i64_add_sat()` where a term can saturate.
  - Block spread relative to the block's first value, squares clamped to ±0.5 pu and shifted by 10, so 1e5 periods
    fit int64. Products by an exact `m28()`: `foc_q_mul()` keeps 24 fractional bits under `FOC_Q_FAST`.
  - A first version took L / ts as a stored gain (≤ 8 pu); the `test_extreme.c` bases (L_q / ts = 12 pu) showed the
    limit; the flux difference now goes through int64 and is divided by ts.
- Tests: `tests/sim/src/est.h` (SI view; `est_float.c` passes through, `est_fixed.c` converts on the drive's test
  bases), so `test_bridge.c`, `test_resist.c` and `test_thermal.c` (moved from `tests/lib/foc`) run in
  `pmsm.sim` and `pmsm.sim.fixed` (and their sanitize scenarios). `test_bridge.c` uses its own SI helpers (Clarke,
  SVPWM by min/max injection): the numbers of the W3.1 table are unchanged in the float build. Fixed against float:

  | Suite | Largest difference |
  |---|---|
  | Bridge model, all 16 scenario lines | 0.01 mV (means along i), 0.13 mV rms per period (hard sign, chaotic) |
  | R estimator, 9 cases (hold, 100 / 300 rpm, ψ unknown, gates) | 0.05 K (100 rpm: +0.54 against +0.50 K) |
  | Self-heating closed loop | 0.01 K (−0.09 against −0.08 K) |
  | Thermal model, 16 lines | 0.06 K (C ×0.8 / R_th ×1.2 cool-down: −3.76 against −3.70 K) |

  The drop case with a duty of 1 needs 5 µV in the fixed build (24-bit FAST Clarke: 2⁻²⁴ · 30 V = 1.8 µV).
- `test_extreme.c`: every parameter and input of the three alone and all at once over the extreme set, under UBSan
  (native and native/64). Found two overflows before the fix: an int64 sum with a saturated variance (thermal) and
  the test's own `2 · psi0` in int.
- nucleo_c542rc, `motor_basic` fixed with `CONFIG_FPU=n`: the three objects reference no soft-float routine
  (`__aeabi_ldivmod` only, 64-bit integer division, thread). Text 2692 / 4122 / 1740 B (bridge / resist / thermal);
  not linked until W4.2 wires them. Not measured: cycles per call on the target.

#### W4.2 integration

- 2026-12-25 (W4.2, decisions, user): a pair of consecutive periods per thread step from the ISR (not every period
  into a ring); T_pcb a devicetree constant until W1.2 wires the NTC; a simple derating limit; both cores at once
  (PLAN.md, decisions).
- 2026-12-25 (W4.2, design, Claude; user to review):
  - **Recorder in the core** (`struct foc_rec` in `struct foc_cycle`, `foc_rec_request()` / `foc_rec_ready()`): the
    thread asks, the controller fills and publishes (store-release of `done`), and does not touch the record until
    the next request, so the thread reads it without a lock or copy. `foc_cycle_step()`: the three samples after a
    request, the duty of each period from the duty history (`foc_duty_hist_applied()`, what the observer gets), the
    current loop's angle at each period's start; a STOP/FAULT step restarts it (consecutive active samples only).
    Idle cost one load and compare per cycle. Split cycle (`foc_cycle_win()`, `foc_cycle_slow()`): the last two
    periods of the window the step just processed (N = 2: the whole window and the sample before it), duties from the
    pair history by the window's tags (the fixed core's `foc_pair_meta` now keeps the two Q16 duties: 12 bytes per
    pair), the angles back from the step's PLL angle at its speed, one PWM period each. Nothing in the fast path.
  - **`foc_temp`** (both cores, `lib/foc*/temp.c`): bridge model + resistance estimator + thermal model in one
    thread step: predict the thermal model by the step (the loss from the record's three samples, else from the
    status current), the record's two periods into the estimator, a block it takes into the thermal model, then the
    derating factor `(t_limit − T̂_w) / t_band`, clamped to [0, 1]. A NaN loss heats to the top (the thermal model's
    policy), so the factor goes to 0: the safe side.
  - **Derating**: `foc_seq_derate()` scales the sequencer's live `i_max` (every mode clamps to it: speed PI, position
    loop, current mode, detent feedforward); `i_start` and `i_pol` are not scaled (the start is short).
  - **Motor glue**: `CONFIG_PMSM_MOTOR_TEMP`; the devicetree in one integer struct (`struct motor_temp_dt`,
    `motor_num.h`), converted by each numeric part at init. Estimator tuning scaled from the motor instead of more
    properties: prior R ± 10 % of R_0, ψ ± 5 %, random walks 1e-3·R_0 and 1e-4·ψ per √s, 20 ms blocks (40 periods at
    1 ms), steady within `temp-min-current-milliamps` (100 mA) and 30 rad/s el, v_floor 2 mV; thermal start σ 5 K,
    w_rate 0.1 K/√s, amb_rate 0.05 K/√s (the W3.3 values). Thermal model start = `board-temperature-millicelsius`
    (soaked at boot), `motor_temp_reset()` for another one.
  - L_d / L_q of the flux term: the HFI inductances, else `inductance-nano-henries` for both. First version used
    `DT_INST_PROP_OR`, which returns the binding's default 0, not the fallback: the bridge model rejected L = 0 and
    the whole estimate was off (motor test).
- Sim, `tests/sim/src/test_temp.c` (the W3.2 drive: 24 V, 160 ns, cold R in the controller, +30 K winding), the
  periods from the recorder, one request per ms, a record in every ms (1500 of 1500, also split):

  | Case, R error | float | fixed | split float (N = 2, PWM 36 kHz) |
  |---|---|---|---|
  | Hold 0.5 A | +0.15 K | +0.13 K | −0.34 K |
  | 300 rpm 0.5 A after a hold | +0.85 K | +0.88 K | −0.12 K |
  | Stop 0.1 s, restart; derate 5 K under the limit | +0.21 K, 0.478 | +0.20 K, 0.479 | −0.15 K, 0.515 |

  Against W3.2's ≤ 0.5 K (hold) and ≤ 1.5 K (speed) with the plant's own duties: the recorder's alignment of
  samples, duties and angles is right in both cores. Split: first run with the sim's split convention (PWM at
  2 × 36 kHz, controller at 36 kHz): hold +0.05 K, 300 rpm **+1.85 / +2.10 K** (float / fixed). The angle error
  was the same as unsplit (0.02 rad), so not the recorder: at 72 kHz the dead time is twice the voltage share
  (276 mV per leg at 24 V) and the bridge model's residual doubles. With the PWM kept at 36 kHz (controller at 18 kHz):
  −0.34 / −0.12 / −0.15 K. The test now runs every scenario at 36 kHz PWM. **Open**: the model residual at high PWM
  frequency matters for a 40 kHz bench split build (W1.2 measures t_d and i_dead there).
- Motor device, `tests/motor/src/test_temp.c` (align-if scenario, the plant split into 1.93 Ω winding + 0.6 Ω bridge,
  α 0.393 %/K, the winding held at a temperature, 40 rad/s under 0.25 / 0.5 A load steps every 0.5 s, estimate
  started soaked at 25 °C):

  | Winding | T̂_w (float / fixed) | R̂ vs plant | ψ̂ / ψ | blocks in 4 s |
  |---|---|---|---|---|
  | 55 °C | 53.57 / 53.56 °C | −0.3 % | 1.000 | 362 |
  | 65 °C (limit 70, band 10) | 64.10 / 64.08 °C, derate 0.59 | −0.3 % | 1.000 | 180 |

  At one load (no steps, no hold) R and ψ did not separate (R̂ 2.39 against 2.16 Ω, ψ̂ −2.8 %), as W3.2 predicted for
  the back-EMF observer; the thermal update then hardly moves (r_meas_var large). On the HFI demo every start holds
  first. The fixed build first read 44 °C: `tau_ms` converted mJ/K × mK/W with 1e6 instead of 1e3 (225 ms instead
  of 225 s), so the model pulled T̂_w to the ambient between blocks.
- Not yet: `ps timing` and code size on the target (W4.3), the NTC (W1.2), C and R_th of the FIT1036 (W1.3;
  `FIT1036_THERMAL_*` are estimates), heat from the excitation (sounds) in STOP is not counted (status current 0).

#### W4.2 full test run

- First full twister run (all scenarios, three platforms): 16 of 72 configurations failed, every one in the new tests:
  - `motor_shell::test_temp` (all align-if scenarios) read 25.3 °C instead of 25.0: the earlier suites had run the
    motor, the test assumed a fresh boot. It now starts with `motor temp reset 25`.
  - `motor_temp` in the six HFI scenarios: R̂ 2.115 / 2.152 Ω against 2.158 / 2.233 Ω (55 / 65 °C), T̂_w 47 / 53 °C,
    so −8 / −12 K; `test_boot` found R̂ ≠ R_0. The suite alone passes (saliency only: 53.2 / 64.1 °C; noise only:
    50.9 / 63.3 °C): the HFI suites before it run the salient, noisy plant at low speed for seconds and leave R̂ off
    with a small variance, and `motor_temp_reset()` only reset the thermal model. Fix: `foc_temp_reset()` (both
    cores) restarts the R/ψ estimator too, prior r_ref (1 + α (T − t_ref)) with σ and rate in proportion (factor
    0.5..2), ψ̂ at ψ_0; `motor_temp_reset()` calls it. After: HFI 53.70 / 64.16 °C (R̂ −0.4 / −0.2 %), align-if
    54.07 / 64.11 °C.
  - `pmsm.sim.split.sanitize` was killed at the 1800 s timeout in `sim_temp` (native split 1291 s in the same run,
    790–890 s in LOG.md, S-steps). `sim_temp` alone takes 20 s native split (hold 7, speed 7, stop/derate 6 s).
- Soft-float check, fixed nucleo builds (motor_demo, motor_basic split, motor_demo split): no `__aeabi_f*`/`__aeabi_d*`.
- Second full run (after the fixes): 71 of 72 pass. `pmsm.sim.split.sanitize` again killed at 1800 s, this time in
  `sim_position` (after `sim_temp` had passed); `pmsm.sim.fixed.split.sanitize` passed at 1796 s, native split 1542 s.
  Cause of the growth from 790–890 s not isolated (machine load with 8 jobs vs the new suites). `tests/sim` timeout
  raised to 3600 s (user, 2026-12-25).
