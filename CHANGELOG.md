# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Winding resistance and temperature in the motor device (v5, W4.2), `CONFIG_PMSM_MOTOR_TEMP`: the controller
  records two consecutive PWM periods per thread step on request (`struct foc_rec`, `foc_rec_request()`; the per-cycle
  path a few stores in three cycles, the split cycle from its window in the slow step); `foc_temp_step()` in the
  motor thread runs the bridge model, the resistance estimator and the thermal model on them. `motor_get_status()`
  reports R̂, T̂_w (and σ), T̂_amb, ψ̂ / ψ and the derating factor; `motor_temp_reset()` (`foc_temp_reset()`) restarts soaked at a room
  temperature, the R̂ prior at that temperature; shell `motor temp [reset <°C>]`, a line in `motor status`, a line in the motor_demo's `demo show`.
  New devicetree properties (winding R_0, T_0, α; bridge dead time, on-resistances, shunt, board temperature;
  thermal capacity and resistance; `temp-limit-millicelsius` / `temp-band-millikelvin`), `FIT1036_DT_TEMP` for the
  reference motor. Optional derating: `foc_seq_derate()` scales the q-current limit linearly to 0 over the band
  below the limit. Both cores; motor_basic and motor_demo enable it.
- The v5 estimators in the fixed core as well (W3.5): bridge model, resistance estimator and thermal model, same
  names and structure as the float core; states per unit Q3.28, variances int64 with 56 fractional bits,
  temperatures int64 in µ°C; no soft float (64-bit integer division, thread only). New helpers
  `foc_i64_muldiv()`, `foc_i64_add_sat()`, `foc_i64_sqrt()`. The sim tests of all three run on both cores through
  `tests/sim/src/est.h`.
- Winding temperature in the float core (v5, W3.3): `foc_thermal_predict()` / `foc_thermal_update()`, a one-node
  thermal model (copper loss from R(T̂_w)·|i|², optional speed-dependent loss) with a Kalman filter on winding and
  ambient temperature, updated from a resistance measurement; soaked start. `foc_resist` now also gives each block's
  own R measurement (`r_meas`, `r_meas_var`), independent of earlier blocks, as the thermal model's input. Not wired
  into the motor subsystem yet.
- Winding resistance estimator in the float core (v5, W3.2): `foc_resist_period()` takes single PWM periods (duties,
  samples at both ends, angle, speed, V_bus, board temperature), corrects the voltage with the bridge model, removes
  the inductance flux, averages blocks and updates a two-state Kalman filter on R and ψ (random walks) from the
  q equation, and from the d equation when the angle does not depend on R (HF weight 1). Gates: usable periods, mean
  current, steady current and speed. Passive: no excitation of its own. Not wired into the motor subsystem yet.
- Bridge model in the float core (v5, W3.1): `foc_bridge_dead_time()` gives the dead-time voltage of one PWM period
  per leg from the leg current at each edge (switching pattern, edge delays, HF and PWM ripple, L_d / L_q, first-order
  R), from the samples at both ends of the period; `foc_bridge_drop()` the on-resistance and shunt drop with a board
  temperature coefficient. For the resistance estimator; the drive's duties are unchanged.

- Plant model (sim): dead time per leg, bridge resistance apart from the winding, winding resistance over temperature
  with a thermal node (`plant_params.t_dead`, `.r_bridge`, `.alpha`, `.c_th`, `.r_th` ..., `plant_rw()`). The default is
  the ideal inverter at constant resistance, as before. `dead-time-ns` of `pmsm,sim-power-stage` is now simulated,
  not only reported.

- `CONFIG_PMSM_FOC_FIXED_FAST`: fixed core with QADD / QSUB / SMMULR / SSAT (24 fractional bits in products,
  C fallback with the same results): 6–7 % less CPU on the nucleo, about 3 KiB less SRAM. On by default; n keeps
  the exact 28-bit products.

### Changed

- Fixed split example at 36 / 18 kHz, `-O2`: `samples/motor_basic/boards/nucleo_c542rc_fixed_split.overlay`
  (motor_basic and motor_demo `fixed.split.nucleo` scenarios); `nucleo_c542rc_split.overlay` (40 / 20 kHz) is
  for the float core. Both enable the console UART's RX FIFO.
- Window build without the deferred split: `foc_fast_init()`, `foc_cycle_fast()` and `foc_cycle_slow()` are only
  built with `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` when a `pmsm,motor` uses the core (hidden
  `CONFIG_PMSM_FOC_SPLIT_DEFERRED`): about 2 KiB less SRAM. The STM32 power stage no longer requires
  `interrupts` for `control-divider` > 1 (only the deferred callback needs it; -ENOTSUP otherwise).
- Split cycle (`control-divider` N > 1) runs as if at f_PWM / N: new power-stage window callback
  (`power_stage_register_win_cb()`, `power_stage_set_pair()`, `struct power_stage_pair`, `POWER_STAGE_FLAG_SET_B`;
  STM32 and sim drivers) and `foc_cycle_win()` in both cores. Periods 1..N−1 only store the raw samples (STM32:
  2 µs); current checks on all N samples, the bus on the last. Fixed 40 / 20 kHz runs on the nucleo (≈ 87 % CPU). The deferred scheme
  stays behind `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED`. `ps timing` gains `late2` and `lost`. Fixed core:
  `foc_svpwm_hf()`, `foc_pair_meta.d` removed.
- Faster per-cycle code (v8, LOG.md "v8"): `foc_cycle_step` at 150 rpm (HF injection) on the nucleo 4 197 → 3 581
  cycles fixed, 2 362 → 1 985 float; stopped ISR 7.1 → 6.1–6.2 µs. Bit-identical except the speed average timing,
  the fixed square roots (≤ 3e-6) and two float changes of about 1 ulp.
- The 60° speed average runs in the thread (both cores): new `struct foc_speed` / `foc_speed_init()` /
  `foc_speed_step()`, called before every `foc_seq_step()`; the ISR only stores the PLL angle. Callers of the core
  without the `pmsm,motor` device must add the call and copy the result into `foc_status.omega_f`; the sequencer
  passes it to the cycle as the new `foc_cmd.omega_f`. `FOC_OMEGA_AVG_MAX` 256 → 240.
- New: `foc_current_step_sc()`, `foc_sincos_small()`, `foc_hfi_cur()` (float); `foc_q_gmul_big()`,
  `foc_q_gmul_sh_big()`, `foc_q_inv_mag()`, `foc_q_sqrt_approx()` (fixed). `foc_pi_step()` is inline.
- `motor_trace_start()` / `motor trace`: one sample every `div` controller steps (the same as PWM cycles unless
  `control-divider` > 1).
- `samples/motor_demo`: application logic (`src/demos.c`), touch detector and `src/main.c` in integer arithmetic
  in both builds; `demos.h` units mrad, mrad/s, µNm, µs, pot in ppm. `demo show` and `demo log` print without
  floating point (same columns and units).
- Power-stage API in raw hardware units (v6, F1), so drivers need no floating point: samples are ADC counts
  (`int16_t` currents with the offset removed, `uint16_t` bus voltage), duties Q16 `uint16_t` (value / 65536);
  `power_stage_info` gives `ts_ns`, `dead_time_ns`, `current_lsb_ua`, `vbus_lsb_uv` and `max_duty` in Q16
  (was float `ts`, `dead_time`, `max_duty`). `power_stage_clamp_duty()` works on Q16. Applications that use the
  power stage directly convert with one multiply; `foc_duty_q16()` / `foc_duty_from_q16()` in `foc.h`.
  New `include/pmsm/power_stage_scale.h` (count values from the devicetree). The STM32 driver no longer selects
  the FPU.
- `pmsm,sim-power-stage`: samples are always quantised: `current-lsb-microamps` defaults to 1000 (was 0 = no
  quantisation); new `vbus-lsb-microvolts` (default 1000).

### Added

- Split cycle (v7): power-stage property `control-divider` N (1..8, default 1) runs the controller every N PWM
  periods in a deferred interrupt one priority below the ADC interrupt, while sampling, fault checks and the HF
  injection (f_PWM / 2) keep the PWM rate. Needs `CONFIG_PMSM_FOC_SPLIT=y`; on the STM32 power stage also
  `interrupts` (a spare vector, e.g. `<39 0>` = TIM1_CC on the C542). Cores: `foc_cycle_fast()`,
  `foc_cycle_slow()`, `foc_fast_init()`, `foc_fast_trip()`, `foc_hfi_eps()`, `foc_cycle_cfg.div`, fault
  `FOC_FAULT_LATE` (the controller missed 3 windows in a row). Power stage: `power_stage_register_deferred()`,
  `power_stage_pend_deferred()`, `power_stage_info.control_div`; STM32 timing `def_*` (shown by `ps timing`);
  sim `power_stage_sim_deferred_delay()`. Example `samples/motor_basic/boards/nucleo_c542rc_split.overlay`
  (40 kHz / 20 kHz, float). N = 1 behaves as before. The window callback (Changed) replaced the deferred interrupt as
  the default; fixed reference 36 / 18 kHz (`nucleo_c542rc_fixed_split.overlay`).
- Fixed-point build (v6): Kconfig choice `CONFIG_PMSM_FOC_FIXED` for Cortex-M without FPU. A second
  core (`include/pmsm/foc_fixed.h`, `lib/foc_fixed/`, per-unit Q3.28 on bases derived from the devicetree);
  `motor.h` keeps its functions with `motor_value` = `int32_t` milli-SI units (torque µNm). `motor_basic` and
  `motor_demo` build and run in both; `tests/lib/foc`, `tests/sim`, `tests/motor` have fixed scenarios. On the nucleo the fixed
  build runs at 20 kHz PWM: `samples/motor_basic/boards/nucleo_c542rc_fixed.overlay`. Known limit: the motor_demo
  double tap (housing touch) does not work in the fixed build (`docs/FEATURES.md`).
- `tests/demos`: the motor_demo applications against double-precision references.
- `include/pmsm/power_stage_scale.h`: `PMSM_PS_CURRENT_LSB_UA()` / `PMSM_PS_VBUS_LSB_UV()` work for any power-stage
  driver, chosen by property instead of compatible: `current-lsb-microamps` / `vbus-lsb-microvolts`, else the 12-bit
  shunt properties (`adc-vref-millivolts`, `current-sense-micro-ohms`, `current-amp-gain-permille`,
  `vbus-gain-permille`), else a build error naming them. Out-of-tree stages no longer rely on the STM32 fallback.
- `samples/motor_demo`: a double tap on the motor housing switches the application, like the button. Needs the
  housing touch front end on PA4 (`docs/HARDWARE.md`); detector in `src/touch.c`, tests in `tests/touch`. Shell
  `demo touch` (state), `demo touch log <s>` (1 ms recording, `scripts/touch_log.py`), `demo touch <permille>`
  (simulated touch without the front end, native_sim). Principle in `docs/THEORY.md` (diagram
  `docs/img/housing-touch.svg`), bring-up in `docs/BRINGUP.md` stage 17; the printable guide shows the double tap in a picture.
  On the nucleo, `ps timing`; `demo touch` shows the cost of the ADC read and of the detector step separately,
  `demo touch cost` the detector step without the PWM interrupt.

- Docs: the README is a short signpost; its physics and control sections moved to `docs/THEORY.md`, the
  integration guide to `docs/INTEGRATION.md`. New: `docs/API.md` (map of the API, contexts, devicetree, Kconfig,
  shell), `docs/EXAMPLE_BOARD.md`, `docs/CONTRIBUTING.md`, `docs/REVIEW_GUIDE.md` (walk-through for reviewing the
  code base, with review points) and `docs/Doxyfile` (`doxygen docs/Doxyfile`).

- Speed observer (rotor model with disturbance, three poles) for haptics and as the speed/position loops'
  feedback: `speed-observer-hz`, `speed-loop-observer-hz`, `motor_set_observer()`, `motor_set_observer_loop()`,
  `motor_status.observer_speed`, shell `motor observer <hz> <loop-hz>`; core `foc_seq_set_observer()`,
  `foc_seq_set_observer_feedback()`. The FIT1036 bench board uses 15 / 60 Hz with speed 28 Hz.
- Excitation with the motor stopped: `motor_excite_start()`/`motor_excite_stop()` (`CONFIG_PMSM_MOTOR_EXCITE`) run a
  separate d-current loop (`excite-bandwidth-hz`) from a per-cycle application callback, with the rotor still only;
  excitation state in `motor_status` and `motor status`; `motor_cycle_period()`. `samples/motor_basic`: arcade-style
  sounds through the motor (shell `sound list|play|stop`).
- Sound axis: `motor_excite_start_at(dev, fn, user, offset)` excites on an axis turned by `offset` (rad el) from
  the estimated d axis (`motor_excite_start()` is offset 0). `samples/common/sound`: `sound_play_at()`,
  `sound_axis_set()`/`sound_axis_get()`, shell `sound play <name> [mA] [deg]` and `sound axis [deg]`; sounds now
  play 30° el off the d axis (`SOUND_AXIS_DEG_DEFAULT`, chosen by ear on the FIT1036): louder than on d, more even
  than on q. `samples/motor_demo` runs the motor briefly (start, hold, stop) at power-up and on a restart after a
  fault, so the first sound plays on a known axis too.
- `samples/motor_demo`: each application has its own sound, played through the stopped motor on every switch
  (hold, stop, sound, restart); `doc/motor_demo.pdf`, a printable one-page guide (`scripts/gen_demo_pdf.py`).
  The synth is shared in `samples/common/sound`.
- Low-pass on the position loop's speed feedback against the audible hiss at hold: `position-speed-filter-hz`
  (default 0 = off), `motor_set_speed_filter()`, shell `motor filter <hz>`; run-time loop bandwidths
  `motor_set_gains()`, shell `motor gains <speed> <position>`; core `foc_seq_set_speed_filter()`,
  `foc_seq_set_gains()`.
- Sensorless position control for `zero-speed = "hfi"` motors: a position loop around the speed loop
  (`position-bandwidth-hz`, default 0.8 of `speed-bandwidth-hz`), online trapezoid profile,
  `motor_set_position()`, shell `motor pos <deg> [rpm]`, position fields in `motor_status`. Positions are
  relative to where the closed loop began. A held rotor pushed away by any distance returns; speed mode
  runs as a position ramp (no creep at low speed, holds position at 0), with `speed-mode-lag-degrees`
  against catch-up after a stall.
- Detent feedforward in the position loop: `struct foc_harm`, `foc_harm_fit` (Fourier fit against the
  electrical angle), `foc_seq_set_detent()`; identified at constant speed by `zs detent` in samples/hfi_bench.
- `samples/hfi_bench`: position tests against the encoder (`zs pos/hold/rep/step/slow`), `zs inertia`
  (inertia and friction from torque steps), `zs gains`, `zs detent`.
- Plant: detent torque harmonics, adjustable friction smoothing, unwrapped mechanical angle.
- Sensorless operation through zero speed for motors with saliency: square-wave HF injection along the
  estimated d axis, sample-pair split (no filters), normalised angle error into the PLL, blend with the
  back-EMF observer and injection fade (`foc_hfi`, `foc_pll_step_err`/`_mix`). Start path HF lock →
  one-sided polarity test → closed loop from 0 rpm; the speed may cross zero.
- `pmsm,motor`: `zero-speed` (`"align-if"` default, `"hfi"`), `d-`/`q-inductance-nano-henries`, injection
  voltage, blend and fade speeds, lock time and polarity test settings; `motor status` shows the HF level,
  weight and polarity result; trace fields for the HF error and weight.
- Plant: d/q saliency, d-axis saturation and cross-saturation with flux-linkage states; sim power stage
  with seeded current-sense noise and ADC quantisation.
- `CONFIG_PMSM_RAM_TEXT`: the per-cycle code runs from SRAM (default with the STM32 power stage).
- `samples/hfi_bench`: AS5600 reference encoder, HF response sweeps, zero-speed start statistics.
- Torque mode for `zero-speed = "hfi"` motors: `motor_set_torque()` (`foc_seq_set_current()`), fixed i_q with no
  speed or position loop, bumpless return to speed or position mode, no drive beyond `max-speed-rpm`;
  `motor status` shows "torque mode". `motor_status.position_speed`: the 1 ms speed of the position feedback.
- `pmsm,stm32-power-stage`: `aux-adc-channels` / `aux-adc-sampling-cycles` and `power_stage_stm32_read_aux()`:
  extra inputs (e.g. a pot) as software-started regular conversions that the injected current sampling pre-empts.
- `samples/motor_demo`: five applications chosen with the user button and driven by the IHM16M1 pot: speed, position,
  10-turn multiturn, a haptic 4-detent knob (80° apart, torque mode), and zero friction (torque mode with the measured friction curve as
  feedforward and a gated friction observer).

### Changed

- `samples/motor_demo` knob: snappier detents. The pull back holds 15 mNm up to 3° past the midpoint, where the
  torque turns at once to 30 mNm (`DEMO_KNOB_SNAP_NM`) towards the next detent, held until the rotor reaches that detent's
  peak (was a smooth ±6° ramp through zero at the midpoint). `DEMO_KNOB_MID_RAMP_DEG` removed.

- `samples/motor_demo`: the triple twist of the rotor no longer switches the application (`src/twist.c` removed);
  the double tap on the housing replaces it. The last column of `demo log` marks a double tap.

- `samples/motor_demo` knob: always in torque mode (no position-mode hold and its hand and hunting detection); no
  detent torque within 0.5° of a detent (peak 58 mNm), the present detent changes 3° past the midpoint, damping on the smooth speed
  near a detent, only braking above 600 rpm. At rest i_q noise 256 → 8 mA p-p (native_sim).
- HFI: the injection schedule uses min(|ω̂|, |ê|/ψ) and comes back at once (only the fade towards the
  back-EMF is rate-limited), so a rotor stopped abruptly from speed keeps its angle.
- FIT1036 inertia measured: 2.4e-5 kg·m² (was the estimate 6e-6); `samples/motor_basic` on nucleo_c542rc:
  `speed-bandwidth-hz` 25 (position 20 Hz).
- `samples/motor_basic` on nucleo_c542rc starts with HF injection (`zero-speed = "hfi"`).
- `samples/motor_basic` (and motor_demo) on nucleo_c542rc: HF injection 4.5 V (was 1.5) and the speed feedback
  low-passed at 70 Hz: i_q noise at hold 20 → 3.8 mA, the hiss is gone.

### Fixed

- Fixed build: boot fault of `motor_basic` on the nucleo (v6 "F9.1", unexplained then): the motor init overflowed
  the 1 KiB main stack (1 056 B). Now 848 B (float 624 B).

- Docs brought in line with the code: `pmsm,motor` binding example (measured inertia, bench limits), no
  "motor detent" shell command exists, all `motor` shell commands listed, trace sample size (28 bytes),
  `foc_cycle` doc comment attached to `struct foc_cycle` and describing the HF states and the schedule as coded,
  hfi_bench README lists the tuning and identification commands.

- `samples/motor_demo`: switching applications could overflow the 1 KiB main stack (UsageFault, system halted, shell
  silent); `CONFIG_MAIN_STACK_SIZE=2048` (peak use 1032 bytes).
- Shell `motor trace dump`: i_d and i_q were printed with a 4-decimal scale read past the end of a table (garbage).

## [0.1.1] - 2026-11-30

### Changed

- `samples/motor_basic`: the NUCLEO overlay runs at 24 V and 1000 rpm (`max-speed-rpm` 500 → 1000,
  `vbus-min` 9 → 20 V). On hardware, unloaded, 1000 rpm holds at 991–1020 rpm.

### Fixed

- README: the motor-model and PLL equations render on GitHub (`\operatorname` replaced by `\mathrm`).

## [0.1.0] - 2026-11-29

First release: sensorless PMSM field-oriented control as an out-of-tree Zephyr module, running on
`native_sim` and on nucleo_c542rc + X-NUCLEO-IHM16M1 + DFRobot FIT1036.

### Added

- Math core (`lib/foc`, `CONFIG_PMSM_FOC`): Clarke/Park, fast sin/cos, SVPWM with voltage-circle
  limit, PI with anti-windup, gains from motor parameters, and a non-finite input policy.
- Sensorless control: Luenberger back-EMF observer with duty-delay compensation, PLL (speed averaged
  over 60° electrical), startup sequencer (align → I/f → handover → closed loop), and per-cycle
  over-current, over-voltage and under-voltage faults.
- PMSM plant model with Coulomb friction (`lib/plant`, `CONFIG_PMSM_PLANT`) and closed-loop sim
  scenarios in CI: start-up, speed steps, load steps, faults.
- `pmsm,motor` device (`CONFIG_PMSM_MOTOR`): motor thread, lock-free cmd/status exchange, and the
  `motor start|stop|speed|status` shell commands.
- Power-stage driver class (`CONFIG_PMSM_POWER_STAGE`) with two drivers:
  - `pmsm,sim-power-stage`, which wraps the plant.
  - `pmsm,stm32-power-stage`: TIM1 centre-aligned PWM, ADC injected sampling of the phase currents
    and Vbus, TIM1 break input on the STSPIN830 EN/FAULT, and optional ISR timing measurement.
- Samples `motor_basic` and `power_stage_pwm`.
- FIT1036 parameter set, measured and defined once for C and DT.
- Docs: README (physics, control strategy, diagrams, integration guide), `docs/BRINGUP.md`, and
  `scripts/motor_trace.py`.

[Unreleased]: ../../compare/v0.1.1...HEAD
[0.1.1]: ../../compare/v0.1.0...v0.1.1
[0.1.0]: ../../releases/tag/v0.1.0
