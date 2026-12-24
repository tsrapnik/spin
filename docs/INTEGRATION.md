# Integration: your own motor and board

How to put the library into your application and get your own PMSM running: add the module, describe the power
stage and the motor in the devicetree, pick the Kconfig options, call the API, bring the hardware up stage by
stage, then tune and (for HF-injection motors) measure the per-unit corrections.

Before you start: the drive needs a three-phase bridge with **three low-side shunts** and synchronised sampling (a
power-stage driver for your MCU, see [API.md](API.md#power-stage-driver-class-includepmsmpower_stageh)), and an MCU
with an FPU (float32 everywhere). The reference setup is in [EXAMPLE_BOARD.md](EXAMPLE_BOARD.md).

## 1. Add the module

In your west manifest (or use this repo as the manifest, see `west.yml`):

```yaml
- name: spin
  url: <this repository>
  path: modules/spin
```

It registers itself via `zephyr/module.yml` (Kconfig, CMake, devicetree bindings and `dts/common`).

## 2. Describe the power stage and the motor in the devicetree

The power stage is the only MCU-specific part:
`pmsm,stm32-power-stage` (child of an advanced timer) on STM32, `pmsm,sim-power-stage` on native_sim, or your own
driver for the API in `include/pmsm/power_stage.h`. A complete STM32 example is
[samples/motor_basic/boards/nucleo_c542rc.overlay](../samples/motor_basic/boards/nucleo_c542rc.overlay). The motor:

```dts
#include <pmsm/fit1036.dtsi>          /* or write the five motor properties yourself */

/ {
	motor0: motor {
		compatible = "pmsm,motor";
		power-stage = <&ps>;
		FIT1036_DT_MOTOR;             /* resistance, inductance, flux linkage, pole pairs, inertia */
		max-current-milliamps = <800>;
		start-current-milliamps = <500>;
		trip-current-milliamps = <2000>;
		vbus-min-millivolts = <9000>;
		vbus-max-millivolts = <30000>;
		max-speed-rpm = <500>;

		/* Optional: sensorless through zero speed, for a motor with saliency. */
		zero-speed = "hfi";
		FIT1036_DT_HFI;               /* d- and q-inductance-nano-henries (incremental, at i = 0) */
	};
};
```

Parameters are integers with unit suffixes (micro-ohms, nano-henries, micro-webers, nano-kg·m²), converted
once at init. **Resistance is what the controller sees**: winding plus the bridge in series (measure it as in
BRINGUP.md, stage 5). All gains follow from these values and the bandwidth properties (defaults in
[dts/bindings/motor/pmsm,motor.yaml](../dts/bindings/motor/pmsm,motor.yaml)).

| Property | Default | Change when |
|---|---|---|
| `current-bandwidth-hz` | 500 | ≤ f_PWM/20 |
| `speed-bandwidth-hz` | 50 | Inertia measured (the gains follow from it); slower for noisy loads. Under the position loop (`"hfi"`): FIT1036 25 (audible from 30) |
| `observer-bandwidth-hz`, `pll-bandwidth-hz` | 2000, 150 | Rarely |
| `handover-speed-rpm` | 290 | p·ψ·ω_handover must clearly exceed R·i_start |
| `align-time-ms`, `start-acceleration-rpm-per-s` | 100, 3000 | Heavy loads / high inertia |
| `speed-average-degrees` | 60 | 0 if the back-EMF is a clean sine |
| `speed-filter-hz` | 0 (off) | Extra low-pass if noise remains |

With `zero-speed = "hfi"` (`handover-speed-rpm`, `align-time-ms`, `start-acceleration-rpm-per-s` and
`start-current-milliamps` are then unused):

| Property | Default | Change when |
|---|---|---|
| `d-inductance-nano-henries`, `q-inductance-nano-henries` | — (required) | Measure as in BRINGUP.md, stage 12; \|k_s\| must be ≥ 1 % |
| `hfi-voltage-millivolts` | 1500 | Angle noise ∝ 1/V_h against the audible tone at f_PWM/2; ≤ vbus-min / 4. FIT1036 board at 36 kHz: 4500 (the tone is at 18 kHz) |
| `hfi-blend-low-rpm`, `hfi-blend-high-rpm`, `hfi-off-rpm` | 90, 180, 260 | Blend where the EMF is already clean (≳ 10× the observer's noise) |
| `hfi-fade-ms` | 20 | Rarely |
| `hf-lock-time-ms` | 50 | Rarely; ≥ a few PLL time constants |
| `polarity-current-milliamps` | 500 | Contrast too small at some rotor position (BRINGUP.md, stage 13) |
| `polarity-window-ms`, `polarity-ramp-ms` | 5, 3 | Rotor moves during the test: shorter |
| `position-bandwidth-hz` | 0 = 0.8 × speed-bandwidth-hz | At most speed-bandwidth-hz (build check) |
| `position-speed-filter-hz` | 0 (off) | Hiss at hold: 3–4 × speed-bandwidth-hz (FIT1036 70). Try at run time: `motor filter <hz>`, `motor gains <speed> <pos>` |
| `speed-observer-hz`, `speed-loop-observer-hz` | 0, 0 (off) | Haptics damping (FIT1036 15); speed/position loops on the observer instead of the filter (FIT1036 60, with speed 28) |
| `speed-mode-lag-degrees` | 30 | How far a stalled rotor may fall behind in speed mode before the reference is dragged (no catch-up) |

Build-time checks (`BUILD_ASSERT`) reject missing or round inductances, a voltage above vbus-min / 4 and blend speeds
out of order.

## 3. Kconfig

`CONFIG_PMSM_MOTOR` follows from the devicetree; useful extras:

| Option | Purpose |
|---|---|
| `CONFIG_SHELL` | `motor` shell commands (start, stop, speed, pos, status, filter, observer, gains, align, trace; [API.md](API.md#shell-config_pmsm_motor_shell-default-y-with-config_shell)) |
| `CONFIG_PMSM_MOTOR_EXCITE` | Sounds/vibration with the motor stopped, `motor_excite_start()` |
| `CONFIG_PMSM_MOTOR_TRACE` | Per-cycle trace buffer, `motor trace <n>` ([scripts/motor_trace.py](../scripts/motor_trace.py)) |
| `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` | Interrupt timing, `power_stage_stm32_timing()` (shell `ps timing` in motor_basic and motor_demo) |
| `CONFIG_PMSM_MOTOR_PERIOD_US` | Speed-loop period (whole kernel ticks) |
| `CONFIG_PMSM_RAM_TEXT` | Per-cycle code in SRAM (default y with the STM32 power stage; ≈ 9 KiB SRAM) |
| `CONFIG_PMSM_FOC_FIXED` | Integer core for parts without an FPU (default: `PMSM_FOC_FLOAT`); see [8](#8-fixed-point-build-cores-without-an-fpu) |

## 4. Use the API

See [include/pmsm/motor.h](../include/pmsm/motor.h) and [API.md](API.md); speeds in mechanical rad/s, the sign is
the direction:

```c
#include <pmsm/motor.h>

static const struct device *const motor = DEVICE_DT_GET(DT_NODELABEL(motor0));

int ret = motor_start(motor, 40.0f);   /* offsets, then align + I/f, or HF lock + polarity ("hfi") */
motor_set_speed(motor, -5.0f);         /* "hfi": any speed in +-max, also 0 and through zero */
motor_set_position(motor, 6.28f, 0.0f);/* "hfi": one turn on, at up to max-speed-rpm; then holds */

motor_set_torque(motor, 0.01f);        /* "hfi": torque mode, 10 mNm, no speed or position loop */
struct motor_status st;

motor_get_status(motor, &st);          /* state, faults, speed, currents, voltages, EMF, HF level/weight, position */
motor_stop(motor);                     /* coast; also clears a latched fault */
```

## 5. Bring it up

Stage by stage, with the motor only after the PWM, sampling, bridge and trip are verified:
[BRINGUP.md](BRINGUP.md).

## 6. Tune

All gains follow from the motor parameters and the bandwidths, so **measure the parameters first** (resistance
including the bridge, inductance, flux linkage, and above all the inertia: BRINGUP.md, stage 15; the FIT1036's was
4× the first estimate). Then, at run time, without rebuilding:

- `motor gains <speed-hz> <position-hz>`: speed and position bandwidths. Raise until the motor gets audibly noisy,
  then back off (FIT1036: speed 25–28 Hz).
- `motor filter <hz>`: low-pass on the position loop's speed feedback against a hiss at hold (3–4 × the speed
  bandwidth).
- `motor observer <hz> <loop-hz>`: the speed observer for haptics, and optionally the speed loop on it.
- `hfi-voltage-millivolts` (rebuild): angle noise ∝ 1/V_h against the audible tone at f_PWM/2.

Put the values you keep into the devicetree.

## 7. Per-unit corrections (HF-injection motors, optional)

Three tables improve low-speed accuracy and smoothness on `"hfi"` motors. They are measured per unit against a
reference encoder with [samples/hfi_bench](../samples/hfi_bench/README.rst) and stored in the devicetree (the
FIT1036 bench unit's are `FIT1036_DT_CORRECTIONS` in [dts/common/pmsm/fit1036.dtsi](../dts/common/pmsm/fit1036.dtsi)):

| Property | What it corrects | Measured with |
|---|---|---|
| `hfi-angle-offset-millidegrees`, `hfi-angle-harmonics` | The HF axis is off the magnet axis by a repeatable function of the angle | `zs errmap`, `zs hfimap` |
| `detent-feedforward` | Detent torque per electrical period | `zs detent` |
| `detent-feedforward-mech` | Detent torque per mechanical turn (slots, magnet spread); placed after each power-up by `motor_align_detent()` | `zs mech` |

They are not portable between units. Without them the drive works; the low-speed lag spread is larger (THEORY.md,
"Position control"). Identification inside the device (without an encoder) and persistence are in
[FEATURES.md](FEATURES.md).

## 8. Fixed-point build (cores without an FPU)

`CONFIG_PMSM_FOC_FIXED=y` (Kconfig choice next to the default `PMSM_FOC_FLOAT`) builds the integer core
(`include/pmsm/foc_fixed.h`, `lib/foc_fixed/`) instead of the float one. The application uses the same `motor.h`
functions, states and commands; only the number types change: `int32_t` milli-SI (mA, mV, mrad/s, mrad, mΩ …)
instead of float SI. Set `CONFIG_FPU=n` on a part without an FPU.

### Fixed-point scales

The core computes in per unit: every quantity is a fraction of a base, stored as Q3.28 in `int32_t` (range
±8 bases, resolution 2⁻²⁸ of a base). The bases are compile-time constants derived from the devicetree you
already wrote (`include/pmsm/scale.h`); there is nothing new to configure.

| Base | From | Example (FIT1036, IHM16M1) |
|---|---|---|
| Current I | 2048 counts of the motor's power stage (`PMSM_PS_CURRENT_LSB_UA()`, by property, any driver): `current-lsb-microamps` if the node has it (sim), else `adc-vref-millivolts`, `current-sense-micro-ohms`, `current-amp-gain-permille` (12-bit ADC behind a shunt amplifier: STM32) | 2048 × 1598 µA = 3.27 A |
| Voltage V | `vbus-max-millivolts` | 30 V |
| Speed ω (electrical) | `max-speed-rpm` × `pole-pairs` × 2 (headroom) | 950 × 11 × 2 rpm = 2189 rad/s |
| Time T | 1 / ω | 457 µs |
| Resistance R | V / I | 9.17 Ω |
| Inductance L | R × T | 4.19 mH |
| Flux linkage ψ | V × T | 13.7 mWb |

With several `pmsm,motor` nodes each base is the largest over all of them.

The build checks that each motor fits. The messages name the node and the property:

| Message | Meaning | What to change |
|---|---|---|
| `resistance-micro-ohms exceeds 8 resistance bases` | R_s > 8 V/I | raise `vbus-max-millivolts`, or use a power stage with a smaller full-scale current |
| `inductance-nano-henries (or d-/q-) exceeds 8 inductance bases` | L > 8 V/(I ω) | lower `max-speed-rpm`, raise `vbus-max-millivolts` or lower the full-scale current |
| `flux-linkage-micro-webers x speed base exceeds 8 voltage bases` | ψ ω > 8 V: the back-EMF at twice the top speed would be beyond 8 × the bus limit | lower `max-speed-rpm` or raise `vbus-max-millivolts` |
| `trip-current-milliamps exceeds 8 current bases` | trip current beyond the representable range | lower the trip current or change the current sensing |
| `the PWM period exceeds 8 time bases` | ω T_s > 8 | raise `pwm-frequency-hz` or lower `max-speed-rpm` |
| `the controller's angle advance exceeds 8 time bases` | ω (2N + 1) T_PWM > 8 (split cycle) | lower `control-divider` or `max-speed-rpm` |
| `pmsm_power_stage_needs_current_lsb_microamps_vbus_lsb_microvolts_or_shunt_properties` undeclared | the power stage's binding has neither form of count value | add `current-lsb-microamps` and `vbus-lsb-microvolts` to its binding and node (your driver reports the same in `power_stage_info`), or the shunt properties above with `vbus-gain-permille` |
| `the power stage's full-scale current … must be in 1 uA..2 kA`, `… must be > 0` | a base is zero or too large | check the current-sensing, `vbus-max-millivolts`, `max-speed-rpm`, `pole-pairs` properties |

Resolution follows from the bases: 2⁻²⁸ of 3.27 A is 12 nA, far below one ADC count, so the limits above are about
range, not precision. Keep `vbus-max-millivolts` and `max-speed-rpm` close to what the drive really sees: larger
values only waste range.

## 9. Choosing the rates

Three rates follow from two devicetree properties of the power stage: `pwm-frequency-hz` (f_PWM) and
`control-divider` (N, default 1).

| Rate | Value | What it sets |
|---|---|---|
| PWM, sampling, fault checks | f_PWM | switching losses, the current ripple, how fast a fault switches off |
| HF injection (`zero-speed = "hfi"`) | f_PWM / 2, for any N | the tone you hear at standstill and low speed (inaudible above ≈ 16 kHz), the HF current Δi = v_h / (L f_PWM) |
| Controller (current loop, observer, PLL) | f_PWM / N | the CPU time: one controller step must fit N PWM periods |

**N = 1** (unsplit): the whole controller runs in the ADC interrupt and must end within one PWM period. Measure
with `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` and `ps timing` (samples): `late` must stay 0, `end max` well below
the period.

**N > 1** (split cycle, `CONFIG_PMSM_FOC_SPLIT=y`): the drive runs as if the controller ran at f_PWM / N. In
periods 1..N−1 the ADC interrupt only stores the raw samples and writes the next of two prepared duty sets (A =
v + v_h, B = v − v_h along the injection axis, alternating every period); STM32: ≈ 2 µs. At the window's end one
callback runs `foc_cycle_win()` on the N samples (over-current checks on all N, the bus voltage on the last; between window ends the hardware
break is the instant over-current trip) and hands the next pair to the driver. Use it when the controller does not fit one
PWM period at the injection rate you want. The step may run past the next counter peak; that period's interrupt
then starts late. The window must hold the step and the store-only interrupts: on the C542 the fixed build takes
≈ 40.6 µs per window at N = 2 (LOG.md, v7 "S4 Fast fixed-point arithmetic"), too tight at 40 kHz (50 µs), so its
overlay runs 36 / 18 kHz at `-O2`: 37.7 µs of 55.6 µs (68 %). The float build fits 40 / 20 kHz (end ≤ 34.5 µs of
50), not 72 / 36 (LOG.md, v7 "S4 Bench: fixed 36 / 18 kHz -O2, UART, HF amplitude, float 72 / 36").

- Overlays: [nucleo_c542rc_split.overlay](../samples/motor_basic/boards/nucleo_c542rc_split.overlay) (float,
  40 kHz) and [nucleo_c542rc_fixed_split.overlay](../samples/motor_basic/boards/nucleo_c542rc_fixed_split.overlay)
  (fixed, 36 kHz, with `CONFIG_SPEED_OPTIMIZATIONS=y`). The window callback needs no extra interrupt vector; only
  the deferred prototype (`CONFIG_PMSM_MOTOR_SPLIT_DEFERRED`) needs one in `interrupts` (TIM1_CC, 39, on the C542).
- `ps timing`: `late2` (two late interrupts in a row: a duty missed its peak) and `lost` must stay 0. In the deferred
  prototype a controller that misses `FOC_LATE_MAX` (3) windows in a row faults with `late` (`FOC_FAULT_LATE`).
- All other interrupts (UART, timers) run below the motor and wait up to one window step. The split overlays enable
  the console UART's RX FIFO (`fifo-enable`) against dropped characters while running (REVIEW_GUIDE R-28).
- Costs against the same controller rate unsplit: one more PWM period of delay (the angle advance and the gains
  take it into account), and at the same v_h half the HF current step per period (v_h T_PWM / L): √2 the angle
  noise at standstill in the sim (LOG.md, v7 "S4 Split angle bias: HF noise"), ≈ 13 % more on the bench at 36 / 18
  kHz, where 4.5 → 5.0 V restores the unsplit noise. N × v_h restores it in the sim; the binding caps v_h at
  vbus-min / 4. Raise `hfi-voltage-millivolts` if the position or speed jitter at standstill matters
  more than the extra losses and noise.
- Lower `max-duty-permille` as f_PWM rises: the low-side sampling window is (1 − max duty) × T_PWM; the
  nucleo overlays keep 2.5 µs (950 at 20 kHz, 910 at 36 kHz, 900 at 40 kHz).
- The excitation (`motor_excite_*`) runs once per window; its duty applies a window later than unsplit.
- With `CONFIG_PMSM_RAM_TEXT` the split code takes about 2 KiB more SRAM (motor_basic on the C542 needs a smaller
  trace buffer).
