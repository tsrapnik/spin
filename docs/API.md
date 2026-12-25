# API overview

What the library offers and where each part lives. The reference for every function, struct and field is the
Doxygen comments in the headers ([include/pmsm/](../include/pmsm/)); `doxygen docs/Doxyfile` (from the repository
root) renders them to `build/doxygen/html/index.html`. This page is the map: which header to read for what, which
context each call runs in, and the devicetree, Kconfig and shell surface.

For the physics behind the parameters see [THEORY.md](THEORY.md); for a step-by-step integration see
[INTEGRATION.md](INTEGRATION.md).

## Layers

```mermaid
flowchart TB
  APP["application / shell"] -->|"start · stop · set_speed · set_position · set_torque · get_status"| MOT
  subgraph PO["portable"]
    MOT["motor device<br/>pmsm,motor · thread + ISR glue<br/>include/pmsm/motor.h · subsys/motor/"] --> CORE["FOC math core<br/>include/pmsm/foc.h · lib/foc/<br/>plain C99, no Zephyr"]
  end
  MOT -->|"set_duty · sample callback"| PSD
  subgraph PM["per MCU"]
    PSD["power-stage driver<br/>include/pmsm/power_stage.h<br/>sim (plant) · STM32 TIM1 + ADC1"]
  end
  PSD --> HW["inverter + shunts"]
```

| Layer | Header | Code | Kconfig | Zephyr? |
|---|---|---|---|---|
| Math core | [foc.h](../include/pmsm/foc.h) | [lib/foc/](../lib/foc/) | `CONFIG_PMSM_FOC` (+ `PMSM_FOC_FLOAT`, default) | No: plain C99, float32, host-testable |
| Fixed-point math core | [foc_fixed.h](../include/pmsm/foc_fixed.h), scales [scale.h](../include/pmsm/scale.h) | [lib/foc_fixed/](../lib/foc_fixed/) | `CONFIG_PMSM_FOC_FIXED` | No: plain C99, per-unit Q3.28 `int32_t`, no FPU needed; one of the two cores is built |
| Plant model (sim only) | [plant.h](../include/pmsm/plant.h) | [lib/plant/](../lib/plant/) | `CONFIG_PMSM_PLANT` | No: plain C, double precision |
| Motor device | [motor.h](../include/pmsm/motor.h) | [subsys/motor/](../subsys/motor/) | `CONFIG_PMSM_MOTOR` | Yes: device, thread, mutex, shell |
| Power-stage class | [power_stage.h](../include/pmsm/power_stage.h) | [drivers/power_stage/](../drivers/power_stage/) | `CONFIG_PMSM_POWER_STAGE` | Yes: driver class |
| STM32 extras | [power_stage_stm32.h](../include/pmsm/power_stage_stm32.h) | `power_stage_stm32.c` | `CONFIG_PMSM_POWER_STAGE_STM32` | |
| Sim extras | [power_stage_sim.h](../include/pmsm/power_stage_sim.h) | `power_stage_sim.c` | `CONFIG_PMSM_POWER_STAGE_SIM` | |
| Motor parameter set | [motors/fit1036.h](../include/pmsm/motors/fit1036.h), [fit1036.dtsi](../dts/common/pmsm/fit1036.dtsi) | | | Header + DT macros |

Most applications use only the motor device. The math core is usable on its own (the bench sample
`samples/hfi_bench` drives `foc_cycle` and `foc_seq` directly, without a `pmsm,motor` device).

## Execution contexts

| Context | Rate | What runs | Rules |
|---|---|---|---|
| Power-stage interrupt (STM32: ADC end-of-sequence, zero-latency) | every PWM period (36 kHz on the nucleo samples, 20 kHz default) | `on_sample()` → `foc_cycle_step()` (faults, observer, PLL, HF injection, current loop), bridge on/off, trace, excitation | No kernel calls (also no logging); must end before the next counter peak; shares data only through atomics and the cmd/status double buffers |
| Power-stage window callback (split cycle: `control-divider` N > 1; same interrupt as above) | every N PWM periods (the window's last; periods 1..N−1 only store the sample in the driver) | `on_window()` → `foc_cycle_win()` (checks on the window's samples, HF demodulation, observer, PLL, current loop, the next duty pair → `power_stage_set_pair()`), status, trace, excitation | As the per-period interrupt, but may run past the next counter peak: the next period then starts late (`ps timing` `late2` / `lost` must stay 0) |
| Deferred power-stage interrupt (`CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` only; STM32: a spare vector, one priority below the ADC interrupt) | every N PWM periods | `on_deferred()` → `foc_cycle_slow()` (the controller), status, trace; the per-period interrupt runs `foc_cycle_fast()` (sample, fault checks, A/B duty) and the excitation | As the per-period interrupt; may take up to N periods (preempted by the per-period interrupt); the window/pair double buffers |
| Motor thread (one per motor, `CONFIG_PMSM_MOTOR_THREAD_PRIORITY`) | `CONFIG_PMSM_MOTOR_PERIOD_US` (1 ms) | `foc_seq_step()` (start sequence, speed/position loops, profile, feedforwards), fault logging | Holds the device mutex while stepping |
| API callers | any thread (not ISRs) | `motor_*()` | Take the device mutex; `motor_align_detent()` and `motor_excite_stop()` sleep |

The interrupt and the thread exchange `struct foc_cmd` (thread → ISR) and `struct foc_status` (ISR → thread), each
with a single writer, through double buffers switched by an atomic counter (no locks in the interrupt). With the
split cycle the two interrupts exchange `struct foc_win` (fast → slow) and `struct foc_pair` (slow → fast) the same
way (deferred scheme only; the window callback needs no handoff). See `subsys/motor/motor.c`, "Single-writer double buffers".

## Motor device ([motor.h](../include/pmsm/motor.h))

Speeds are mechanical rad/s, positions mechanical rad, torques Nm; the sign is the direction. Every quantity is a
`motor_value`: `float` in these SI units in the float build, `int32_t` in milli-SI in the fixed-point build (mrad/s,
mrad, mA, mV, mHz, ratios in per mille; torque in µNm, `motor_cycle_period()` in ns). Functions, states and return
codes are the same in both; the fixed build has no NaN, out-of-range values saturate. "hfi" means
`zero-speed = "hfi"` in the devicetree; on `"align-if"` motors those calls return `-ENOTSUP`.

| Function | Purpose | Notes |
|---|---|---|
| `motor_start(dev, speed)` | Offset calibration, then align + I/f (`"align-if"`) or HF lock + polarity test (`"hfi"`), then closed loop towards `speed` | `-EALREADY`, `-EIO` (in FAULT), `-EBUSY`, `-ERANGE` (offsets) |
| `motor_stop(dev)` | Outputs off, coast; clears a latched fault; ends an excitation | Takes effect at the next thread period |
| `motor_set_speed(dev, speed)` | New target speed | `"align-if"`: direction fixed, ≥ handover speed. `"hfi"`: any sign, also 0 (holds position); leaves position/torque mode |
| `motor_set_position(dev, pos, speed)` | Trapezoid move to `pos` (relative to where the closed loop began), then hold | hfi only; `-EAGAIN` when not running |
| `motor_set_torque(dev, torque)` | Torque mode: fixed i_q = torque/K_t, no speed or position loop | hfi only; for haptics or app-side control |
| `motor_get_status(dev, &st)` | Snapshot (state, faults, speeds, currents, voltages, HF level/weight, position, observer speed, excitation; with `CONFIG_PMSM_MOTOR_TEMP` winding resistance and temperature, ambient, flux ratio, derating factor) | At most one thread period old |
| `motor_temp_reset(dev, ambient)` | Restart the temperature estimate soaked at `ambient` °C (after a long rest); R̂ restarts at its prior for that temperature, ψ̂ at nominal (`foc_temp_reset`) | `CONFIG_PMSM_MOTOR_TEMP`, else `-ENOTSUP` |
| `motor_set_gains(dev, speed_hz, pos_hz)` | Loop bandwidths at run time (tuning) | Kept until reset |
| `motor_set_speed_filter(dev, hz)` | Low-pass on the position loop's speed feedback | hfi only |
| `motor_set_observer(dev, hz)` | Speed observer (haptics damping signal) | hfi only |
| `motor_set_observer_loop(dev, hz)` | Speed loop on the observer instead of the filtered angle difference | hfi only |
| `motor_align_detent(dev, sweep, speed, &corr)` | Place the per-turn detent feedforward after power-up (sweeps the rotor) | hfi only; blocks ≈ 2·sweep/speed + 1 s |
| `motor_excite_start(dev, fn, user)` / `motor_excite_stop(dev)` | Drive a d current from a per-cycle callback with the motor stopped (sounds) | `CONFIG_PMSM_MOTOR_EXCITE`; `fn` runs in the interrupt |
| `motor_excite_start_at(dev, fn, user, offset)` | The same on an axis `offset` rad el from the estimated d axis (π/2: q, louder) | `CONFIG_PMSM_MOTOR_EXCITE` |
| `motor_cycle_period(dev)` | PWM period, s (fixed build: ns; the excitation's sample period) | |
| `motor_trace_start(dev, div)` / `motor_trace_read(dev, &s, &n)` | Trace buffer, one sample every `div` controller steps (PWM periods, or `control-divider` periods split) | `CONFIG_PMSM_MOTOR_TRACE` |

States (`enum foc_state`): STOP, ALIGN, IF, RUN, HF_LOCK, POLARITY, FAULT. Fault bits (`FOC_FAULT_*`): OC, OV, UV,
EXT (hardware break), CFG (HF state without HF injection configured), HFI (polarity test inconclusive), LATE
(split cycle: the controller missed `FOC_LATE_MAX` windows in a row).

### Shell (`CONFIG_PMSM_MOTOR_SHELL`, default y with `CONFIG_SHELL`)

Speeds in mechanical rpm, positions in mechanical degrees; the device name is optional (first motor by default).

| Command | Does |
|---|---|
| `motor start <rpm> [dev]` | `motor_start()` |
| `motor stop [dev]` | `motor_stop()` |
| `motor speed <rpm> [dev]` | `motor_set_speed()` |
| `motor pos <deg> [rpm] [dev]` | `motor_set_position()` (hfi) |
| `motor status [dev]` | `motor_get_status()`, printed |
| `motor filter <hz> [dev]` | `motor_set_speed_filter()` (hfi) |
| `motor observer <hz> <loop-hz> [dev]` | `motor_set_observer()` and `motor_set_observer_loop()` (hfi) |
| `motor gains <speed-hz> <position-hz> [dev]` | `motor_set_gains()` (0 = 0.8 × speed) |
| `motor align [deg] [rpm] [dev]` | `motor_align_detent()`, default 90° at 3 rpm (hfi) |
| `motor trace <n>\|dump [dev]` | Arm the trace every n controller steps / print it as CSV (`CONFIG_PMSM_MOTOR_TRACE`) |
| `motor temp [dev]`, `motor temp reset <°C> [dev]` | Winding temperature, R̂, ambient, flux ratio, derating; `motor_temp_reset()` (`CONFIG_PMSM_MOTOR_TEMP`) |

The samples add their own commands (`sim`, `sound`, `ps timing`, `demo`, `enc`, `hfi`, `zs`, `drive`): see each
sample's README.rst.

## Devicetree

Bindings: [pmsm,motor](../dts/bindings/motor/pmsm,motor.yaml),
[pmsm,stm32-power-stage](../dts/bindings/power-stage/pmsm,stm32-power-stage.yaml),
[pmsm,sim-power-stage](../dts/bindings/power-stage/pmsm,sim-power-stage.yaml). Every property is an integer with
its unit in the name, converted once at build/init time: to float SI, or in the fixed build to per unit of bases
derived from the same properties (`include/pmsm/scale.h`, [INTEGRATION.md §8](INTEGRATION.md#8-fixed-point-build-cores-without-an-fpu),
with build-time range checks naming the property). The binding files are the reference; groups:

| `pmsm,motor` group | Properties |
|---|---|
| Motor model (required) | `resistance-micro-ohms` (winding + bridge), `inductance-nano-henries`, `flux-linkage-micro-webers`, `pole-pairs`, `inertia-nano-kg-m2` |
| Limits (required) | `max-current-milliamps`, `start-current-milliamps`, `trip-current-milliamps`, `vbus-min-millivolts`, `vbus-max-millivolts`, `max-speed-rpm` |
| Loops | `current-bandwidth-hz`, `speed-bandwidth-hz`, `observer-bandwidth-hz`, `pll-bandwidth-hz`, `emf-min-millivolts`, `speed-average-degrees`, `speed-filter-hz`, `acceleration-rpm-per-s` |
| align + I/f start | `handover-speed-rpm`, `align-time-ms`, `start-acceleration-rpm-per-s` |
| Zero speed (`zero-speed = "hfi"`) | `d-inductance-nano-henries`, `q-inductance-nano-henries`, `hfi-voltage-millivolts`, `hfi-blend-low-rpm`, `hfi-blend-high-rpm`, `hfi-off-rpm`, `hfi-fade-ms`, `hf-lock-time-ms`, `polarity-current-milliamps`, `polarity-ramp-ms`, `polarity-window-ms` |
| HF angle correction | `hfi-angle-offset-millidegrees`, `hfi-angle-harmonics`, `hfi-cross-saturation-millidegrees-per-amp` |
| Position loop (hfi) | `position-bandwidth-hz`, `position-speed-filter-hz`, `speed-observer-hz`, `speed-loop-observer-hz`, `speed-mode-lag-degrees` |
| Detent feedforward (hfi) | `detent-feedforward` (per electrical period), `detent-feedforward-mech` (per turn, placed by `motor_align_detent()`) |
| Excitation | `excite-bandwidth-hz` |
| Winding temperature (`CONFIG_PMSM_MOTOR_TEMP`) | `winding-resistance-micro-ohms` (R_0, required), `winding-reference-millicelsius`, `winding-alpha-ppm-per-kelvin`; bridge model `bridge-dead-time-ns`, `bridge-soft-current-microamps`, `bridge-high-side-micro-ohms`, `bridge-low-side-micro-ohms`, `bridge-shunt-micro-ohms`, `bridge-alpha-ppm-per-kelvin`, `bridge-reference-millicelsius`, `board-temperature-millicelsius`; thermal node `thermal-capacity-millijoules-per-kelvin`, `thermal-resistance-millikelvin-per-watt` (required); `temp-min-current-milliamps`; derating `temp-limit-millicelsius` (0 = off), `temp-band-millikelvin`. FIT1036 + IHM16M1: `FIT1036_DT_TEMP` |

Build-time checks (`BUILD_ASSERT` in `motor_float.c` / `motor_fixed.c`; the fixed build adds the range checks of `scale.h`) reject inconsistent sets: trip below max/start current, vbus-max ≤
vbus-min, handover ≥ max speed, missing or round inductances for `"hfi"`, injection voltage above vbus-min/4, blend
speeds out of order, too many harmonic triplets.

Both power stages take `control-divider` (1..8, default 1; [pmsm-power-stage.yaml](../dts/bindings/power-stage/pmsm-power-stage.yaml)):
PWM periods per controller step. Above 1 the cycle is split (needs `CONFIG_PMSM_FOC_SPLIT=y`; with
`CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` the STM32 stage also `interrupts`, the deferred vector and its priority). See [INTEGRATION.md](INTEGRATION.md#9-choosing-the-rates).

The STM32 power stage is a child of the timer node; it describes PWM frequency and maximum duty, the enables,
standby and break pins, ADC channels and pin remap, the current-sense chain (shunt, gain, offset), the bus divider
and optional `aux-adc-channels` for slow inputs such as a pot. The sim power stage carries the plant parameters
(including saliency, saturation, sense noise and quantisation) and `tick-period-us` (0: stepped by the test).

## Kconfig

| Option | Default | Purpose |
|---|---|---|
| `CONFIG_PMSM_FOC` | selected | Math core |
| `CONFIG_PMSM_FOC_FLOAT` / `CONFIG_PMSM_FOC_FIXED` | float | Number format (choice). Float selects `FPU` + `FPU_SHARING`; fixed needs no FPU (set `CONFIG_FPU=n` on a part without one) |
| `CONFIG_PMSM_PLANT` | selected by the sim stage | Plant model (sim only) |
| `CONFIG_PMSM_FOC_FIXED_FAST` | y | Fixed core: DSP saturating arithmetic, products with 24 fractional bits (6–7 % faster on the C542); n: exact 28-bit products |
| `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` | n | Split cycle with the deferred interrupt (`foc_cycle_fast/slow`) instead of the window callback; prototype switch |
| `CONFIG_PMSM_FOC_SPLIT` | n | Split cycle: `foc_cycle_win()` (and the deferred `foc_cycle_fast/slow`) and their use in the motor device; required with `control-divider` > 1 (build assertion) |
| `CONFIG_PMSM_FOC_SPLIT_DEFERRED` | hidden: y without `pmsm,motor` or with `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` | Builds `foc_fast_init()` / `foc_cycle_fast()` / `foc_cycle_slow()`; left out of the window build (≈ 2 KiB SRAM) |
| `CONFIG_PMSM_RAM_TEXT` | y with the STM32 stage | Per-cycle code in SRAM (≈ 9 KiB float, ≈ 15 KiB fixed) |
| `CONFIG_PMSM_MOTOR` | y from the devicetree | Motor devices |
| `CONFIG_PMSM_MOTOR_PERIOD_US` | 1000 | Sequencer/speed-loop period; whole kernel ticks |
| `CONFIG_PMSM_MOTOR_THREAD_PRIORITY`, `..._THREAD_STACK_SIZE` | 2, 1024 | Motor thread |
| `CONFIG_PMSM_MOTOR_INIT_PRIORITY` | 60 | Above the power stage's |
| `CONFIG_PMSM_MOTOR_SHELL` | y with `SHELL` | `motor` shell commands |
| `CONFIG_PMSM_MOTOR_TRACE`, `..._TRACE_SAMPLES` | n, 1024 | Per-step trace buffer (28 bytes per sample) |
| `CONFIG_PMSM_MOTOR_EXCITE`, `..._STILL_RPM`, `..._SETTLE_MS` | n, 5, 3000 | Excitation with the motor stopped |
| `CONFIG_PMSM_MOTOR_TEMP` | n | Winding resistance and temperature (v5): records in the controller, `foc_temp` in the motor thread, status, `motor temp`, derating |
| `CONFIG_PMSM_POWER_STAGE` | selected | Driver class |
| `CONFIG_PMSM_POWER_STAGE_SIM`, `CONFIG_PMSM_POWER_STAGE_STM32` | y from the devicetree | Drivers |
| `CONFIG_PMSM_POWER_STAGE_STM32_ZLI` | y | ADC interrupt as zero-latency interrupt (needed above ≈ 25 kHz PWM) |
| `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` | n | Measure the interrupt timing, `power_stage_stm32_timing()` |
| `CONFIG_PMSM_POWER_STAGE_INIT_PRIORITY` | device default | |

## Power-stage driver class ([power_stage.h](../include/pmsm/power_stage.h))

The only per-MCU part. A driver delivers one sample per PWM period (three phase currents, bus voltage, flags) to a
registered callback in interrupt context, and takes the next duties from it. Contract (details in the header and
in [DESIGN.md](DESIGN.md#power-stage-api-includepmsmpower_stageh)):

- `calibrate_offsets` (thread, outputs off), `enable` / `disable` (ISR-safe; enable re-arms the break),
  `set_duty` (Q16 `uint16_t`, value / 65536; clamped to [65536 − max_duty, max_duty], latched at the next update
  event; `power_stage_clamp_duty()`, `POWER_STAGE_Q16_PERMILLE()` for drivers), `register_cb`, `get_info`
  (`ts_ns`, `dead_time_ns`, `current_lsb_ua`, `vbus_lsb_uv`, `max_duty` in Q16, `duty_delay`, `control_div`).
- Split cycle: `register_win_cb` (one callback per window of `control_div` periods with all samples, flag
  `POWER_STAGE_FLAG_SET_B` per sample; periods 1..N−1 only store) and `set_pair` (`struct power_stage_pair`, the two
  duty sets, taken at the next window's end); `-ENOTSUP` with N = 1. Deferred scheme: `register_deferred` (a second callback, in interrupt context one priority below the per-cycle one;
  `-ENOTSUP` without a vector) and `pend_deferred` (from the per-cycle callback; merged while pending).
- Samples in raw hardware units: currents `int16_t` counts with the offset removed, bus voltage `uint16_t`
  counts; one multiply by the `*_lsb_*` value gives A or V. `include/pmsm/power_stage_scale.h` gives the same
  count values as compile-time constants from the devicetree (`PMSM_PS_CURRENT_LSB_UA(node)`, …), for any driver by
  its properties: `current-lsb-microamps` / `vbus-lsb-microvolts`, else the 12-bit shunt properties of the STM32 stage. The float core
  converts its duties with `foc_duty_q16()` (`foc.h`); the fixed core returns Q16 duties directly.
- The callback runs every period whether the outputs are on or off; a hardware break switches the outputs off
  without software and is reported once as `POWER_STAGE_FLAG_BREAK`.
- Currents positive into the motor; duty 32768 (0.5) = zero phase voltage.

To port to another MCU, write one driver for this API (see `power_stage_stm32.c` for a complete example and
`power_stage_sim.c` for a minimal one) and a binding; nothing above it changes.

STM32 extras: `power_stage_stm32_timing()` (interrupt entry/run/end times and late count; with the split cycle
also the deferred callback's run times, latest end after its pend and overruns, `def_*`),
`power_stage_stm32_read_aux()` (software-started regular conversion of an `aux-adc-channels` input, pre-empted by
the current sampling), `power_stage_stm32_cb_mask()`/`_unmask()` (keep the zero-latency callback out of a critical
section). Sim extras: `power_stage_sim_run()`, `power_stage_sim_lock()`/`_unlock()` (plant access),
`power_stage_sim_set_offset()`, `power_stage_sim_brk()`, `power_stage_sim_cycles()`,
`power_stage_sim_deferred_delay()` (runs the deferred callback late: overrun tests). The sim runs the deferred
callback right after the per-cycle one, in the same context.

## Math core ([foc.h](../include/pmsm/foc.h))

Conventions: amplitude-invariant Clarke, d at θ, q leads by 90°, electrical radians, SI units, duties 0..1. Every
function that keeps state, sets limits or produces duties returns finite, in-range values for any input (NaN →
neutral, ±Inf saturates); the linear transforms propagate NaN on purpose so the fault checks see a broken
measurement (header comment, "Non-finite values").

| Group | Functions / types | File |
|---|---|---|
| Helpers | `foc_clampf`, `foc_sanitizef`, `foc_wrap_pi`, `foc_sincos`, `foc_sincos_small` (|x| ≤ 0.785, no range reduction), `struct foc_pos` + `foc_pos_add/sub/diff` (unwrapped angles as turns + angle) | `foc.h`, `transforms.c` |
| Transforms | `foc_clarke`, `foc_inv_clarke`, `foc_park`, `foc_inv_park`, `foc_limit_circle`, `foc_q_limit` | `foc.h`, `transforms.c` |
| Modulation | `foc_svpwm`, `foc_svpwm_vmax`, `foc_duty_to_ab` | `svpwm.c` |
| PI and gains | `foc_pi_init/step/reset`, `foc_gains_current/speed/pll`, `foc_torque_constant` | `pi.c`, `gains.c` |
| Current loop | `struct foc_current`, `foc_current_init/step/step_ab/step_sc/reset` (`step_sc`: with the sin/cos of the angle given, e.g. the PLL's) | `foc.c` |
| Observer | `struct foc_duty_hist` (duty delay), `struct foc_obs`, `foc_obs_init/step/reset` | `observer.c` |
| PLL | `struct foc_pll`, `foc_pll_init/reset/step/step_err/step_mix` | `pll.c` |
| HF injection | `struct foc_hfi`, `foc_hfi_init/reset/split/error/eps/inject/applied/axis/cur` | `foc.h` (per-cycle, inline), `hfi.c` |
| Harmonics | `struct foc_harm`, `foc_harm_eval(_n)`, `struct foc_harm_fit` + `foc_harm_fit_init/add/get` | `harm.c` |
| Resistance estimator (v5, both cores; thread) | `struct foc_resist`, `struct foc_resist_params`, `foc_resist_init`; `struct foc_resist_period` (bridge period + speed, board temperature, `FOC_RESIST_Q` / `FOC_RESIST_D`) + `foc_resist_period` (adds a period, closes a block every `n_block`, returns `enum foc_resist_gate`); read `r`, `psi`, `p_rr`, `p_pp`, `updates`, the block's own `r_meas` / `r_meas_var`; `FOC_RESIST_*` limits | `resist.c` |
| Thermal model (v5, both cores; thread) | `struct foc_thermal`, `struct foc_thermal_params`, `foc_thermal_init` (soaked start); `foc_thermal_predict` (step: dt, mean \|i\|², ω), `foc_thermal_update` (R measurement + variance, e.g. `foc_resist.r_meas` / `r_meas_var`); read `tw`, `tamb`, `p_ww`, `p_aa`, `p_loss`, `updates`; `FOC_THERMAL_*` limits | `thermal.c` |
| Winding temperature bundle (v5, both cores; thread) | `struct foc_temp`, `struct foc_temp_params` (bridge, resist, thermal params + board temperature, derating limit and band), `foc_temp_init`, `foc_temp_step` (record or NULL, ω, \|i\|² without a record, dt): thermal predict, the record's periods into the estimator, its blocks into the thermal model; `foc_temp_reset` (soaked at an ambient: thermal t0, R prior r_ref (1 + α ΔT), factor 0.5..2); read `resist`, `thermal`, `derate` (0..1) | `temp.c` |
| Period records (v5; ISR → thread) | `struct foc_rec` in `struct foc_cycle` (`rec`): `FOC_REC_N` = 2 consecutive periods (3 samples αβ, 2 duties, angle at each period's start, `use` flags, V_bus); `foc_rec_request` (thread), `foc_rec_ready` (thread); filled by `foc_cycle_step` over the next three active samples, or by the split cycle's step from its window | `foc.h`, `cycle.c` |
| Bridge model (v5, both cores; for the estimator, not the duties) | `struct foc_bridge`, `struct foc_bridge_params`, `foc_bridge_init`; `struct foc_bridge_period` + `foc_bridge_dead_time` (dead-time voltage of one period from its two samples, duties, rotor axis, V_bus); `foc_bridge_drop` (on-resistance and shunt drop, board temperature); `FOC_BRIDGE_*` limits | `bridge.c` |
| Per-cycle controller (ISR) | `struct foc_cycle_cfg`, `foc_cycle_init`, `foc_cycle_step`, `foc_cycle_trip` | `cycle.c` |
| Split cycle (`cfg.div` N > 1) | window callback: `foc_cycle_win` (one step on a window's samples); deferred scheme: fast path `struct foc_fast`, `foc_fast_init`, `foc_cycle_fast`, `foc_fast_trip`; slow path `foc_cycle_slow`; handoff `struct foc_win` (N + 1 samples with tags), `struct foc_pair` (duty sets A/B); `FOC_DIV_MAX`, `FOC_LATE_MAX`, `FOC_FAULT_LATE` | `cycle.c` |
| Speed average (thread) | `struct foc_speed`, `foc_speed_init/step`: 60° average of the cycle's angle ring + low-pass, every sequencer step before `foc_seq_step()`; the result goes into `foc_status.omega_f` and the sequencer forwards it in `foc_cmd.omega_f`; `FOC_OMEGA_AVG_MAX` 240 cycles (controller periods when split) | `speed.c` |
| Sequencer (thread) | `struct foc_seq_cfg`, `foc_seq_init/step/start/stop`, `foc_seq_derate` (current-limit factor), `foc_seq_set_speed/position/current`, `foc_seq_set_gains/speed_filter/observer/observer_feedback`, detent: `foc_seq_set_detent(_mech)`, `foc_seq_fit_start/stop(_mech)`, `foc_seq_mech_align_start/stop` | `seq.c` |

The drive is `foc_cycle_step()` every PWM period plus `foc_speed_step()` and `foc_seq_step()` every millisecond, connected by
`struct foc_cmd` / `struct foc_status`. Split: `foc_cycle_fast()` every PWM period and `foc_cycle_slow()` when it
reports a window's end, with `cfg.ts` the controller period N · T_PWM. The sim harness [tests/sim/src/drive.c](../tests/sim/src/drive.c) shows the
smallest complete loop (plant, cycle, sequencer) without Zephyr devices.

## Fixed-point math core ([foc_fixed.h](../include/pmsm/foc_fixed.h))

The same structure and function names as `foc.h` (only one core is built; never include both): the groups in the
table above exist with per-unit arguments. Numbers: `foc_q` = Q3.28 `int32_t` per unit of a base (±8 bases),
electrical angle `foc_ang` = `uint32_t` (2³² = one turn, wraps), multi-turn position `foc_pos` = `int64_t`
(2³² per electrical turn), gains `struct foc_q_gain` (mantissa and shift, value m · 2⁻ˢʰ), duties Q16.
Every function saturates instead of overflowing; `tests/lib/foc_fixed/src/test_extreme.c` drives each one with
INT32_MIN/MAX, ± full scale and angle wraps.

| Group | Functions | File |
|---|---|---|
| Q primitives | `foc_q_add/sub/neg/abs/min/max/clamp/sat`, `foc_q_mul`, `foc_q_mul_int`, `foc_q_div`, `foc_q_recip`, `foc_q_sqrt`, `foc_q_sqrt_approx` (−4..+1 LSB, per cycle), `foc_q_inv_mag` (1/\|v\| as a gain and \|v\|, < 3e-6), `foc_q_mag` | `foc_fixed.h`, `q.c` |
| Gains | `foc_q_gain_ratio` (from an integer ratio), `foc_q_gmul`, `foc_q_gmul_sh`, `foc_q_gmul_big`/`foc_q_gmul_sh_big` (same result, general path inline: per-cycle sites with gains ≥ 1/8) (`q.c`); `foc_q_gain_mul/mul3/ang`, `foc_q_exp_neg` (`gains.c`) | `foc_fixed.h` |
| Angles | `foc_q_sincos` (quarter-wave table + interpolation), `foc_q_atan2`, `foc_ang_from_rad`, `foc_ang_to_rad`, `foc_ang_diff`, `foc_pos_make` | `foc_fixed.h`, `tables.c` |
| 64-bit (thread) | `foc_i64_muldiv` (a·b/c, 128-bit intermediate, rounded, saturating), `foc_i64_add_sat`, `foc_i64_sqrt`; `FOC_VAR_FRAC` / `FOC_VAR_ONE` (estimator variances: int64, 56 fractional bits) | `foc_fixed.h`, `q.c` |
| v5 estimators | Same names as the float core: `foc_bridge_*` (per-unit parameters, `alpha_ppm`, `t_ref_mc`; Q16 duties), `foc_resist_*` (states Q3.28, variances `FOC_VAR_FRAC`, `t_block_us`, `t_pcb_mc`), `foc_thermal_*` (temperatures int64 µ°C `tw_uc` / `tamb_uc`, variances µK², `tau_ms`, `r_th_mk` per unit of power, rates mK/√s, `foc_thermal_predict(dt_us, …)`), `foc_temp_*` (`t_pcb_mc`, `t_limit_mc`, `t_band_mk`, `derate` per unit, `foc_temp_step(…, dt_us)`), `struct foc_rec` (Q16 duties, `foc_ang` angles), `foc_seq_derate(k)` (per unit) | `bridge.c`, `resist.c`, `thermal.c`, `temp.c` |
| Scales | `PMSM_BASE_*` (SI integers), `PMSM_PU_*` (DT property → Q3.28), `PMSM_PU_FITS` (the build checks) | `scale.h` |

The per-cycle configuration is per unit: times as t · ω_base, bandwidths as 2πf / ω_base, and `omega_avg_n_max`
(speed-average window in cycles) set by the caller. `subsys/motor/motor_fixed.c` shows the conversion from the
devicetree; `tests/sim/src/drive_fixed.c` the conversion from SI for tests.

