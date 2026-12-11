# The example board: NUCLEO-C542RC + X-NUCLEO-IHM16M1 + DFRobot FIT1036

The reference setup the library was developed and measured on, and the fastest way to see it work. Everything
here also runs without hardware on `native_sim` against a simulated FIT1036.

## Parts and preparation

| Part | Role |
|---|---|
| NUCLEO-C542RC (MB2213) | STM32C542RC, Cortex-M33 with FPU, 144 MHz; only TIM1 and ADC1 are used |
| X-NUCLEO-IHM16M1 | STSPIN830 bridge, three 0.33 Ω low-side shunts, op-amps (gain 1.53) |
| DFRobot FIT1036 | 11-pole-pair gimbal outrunner (24N22P) with an AS5600 encoder (bench reference only) |
| Bench supply | 24 V, current limit ≈ 1.5 A |

The IHM16M1 needs three 0Ω links removed (R34, R35, R42) and the FOC 3-shunt jumper settings; the full bill of
materials, jumper table, pin map and the reasons are in [HARDWARE.md](HARDWARE.md). Measured motor parameters live
once in [include/pmsm/motors/fit1036.h](../include/pmsm/motors/fit1036.h) (C) and
[dts/common/pmsm/fit1036.dtsi](../dts/common/pmsm/fit1036.dtsi) (devicetree).

Workspace: a west T2 workspace with this repository as the manifest (the devcontainer in `.devcontainer/` sets it
up). Commands below run from the west topdir. Flash with pyOCD; the console is the ST-LINK VCP at 115200 baud.

## The samples, in the order to try them

| Sample | Hardware | What it shows |
|---|---|---|
| [samples/motor_basic](../samples/motor_basic/README.rst) | native_sim, nucleo_c542rc | The `pmsm,motor` device from the shell: `motor start/speed/pos/status/stop`. On the nucleo: HF injection from standstill, position control, `ps timing`, `motor trace`, sounds (`sound play`). On native_sim: align + I/f with a `sim` command for loads |
| [samples/motor_demo](../samples/motor_demo/README.rst) | nucleo_c542rc (native_sim with `demo pot`) | Five applications on the user button or a double tap on the motor housing (add-on front end, HARDWARE.md), driven by the IHM16M1 pot: speed, position, 10-turn multiturn, haptic detent knob, zero friction. `ps timing`. Printable guide `samples/motor_demo/doc/motor_demo.pdf` |
| [samples/power_stage_pwm](../samples/power_stage_pwm/README.rst) | nucleo_c542rc, no motor | Bring-up check of the PWM and the sampling with a scope |
| [samples/hfi_bench](../samples/hfi_bench/README.rst) | nucleo_c542rc + AS5600 (native_sim self-check) | The measurement bench: encoder calibration, HF response sweeps, zero-speed start statistics, position tests, inertia, the per-unit corrections |

Quick start, simulation:

```sh
west build -b native_sim spin/samples/motor_basic -d <build>
<build>/zephyr/zephyr.exe -uart_stdinout
# uart:~$ motor start 500
# uart:~$ motor status
```

Quick start, hardware (secure the motor, supply at 24 V / 1.5 A limit):

```sh
west build -b nucleo_c542rc spin/samples/motor_basic -d <build>
pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex
# console: motor status (vbus should read the supply), motor start 0 (holds), motor pos 360, motor stop
```

The nucleo overlays run 36 kHz PWM (the HF-injection tone at 18 kHz), 4.5 V injection, 0.8 A maximum current, 2 A
trip, 20 V under-voltage trip, 1000 rpm maximum and the bench-measured corrections of this FIT1036 unit
(`FIT1036_DT_CORRECTIONS`). Another FIT1036 runs without changes but needs its own corrections for the best low-speed
accuracy ([INTEGRATION.md](INTEGRATION.md#7-per-unit-corrections-hf-injection-motors-optional)).

## If something goes wrong

- Nothing happens on `motor start`, or a `break` fault: the STSPIN830 pulled EN/FAULT low (over-current,
  over-temperature) or the supply is below `vbus-min` (20 V on the nucleo overlay).
- `-ERANGE` from `motor start`: the current-sense offsets are more than 1 A off the nominal 1.56 V (check J5/J6 and
  the supply to the op-amps).
- A `polarity` fault: the polarity test saw too little contrast (THEORY.md, "Start, blend and fade").
- Bring-up from scratch, stage by stage with the measurements to expect: [BRINGUP.md](BRINGUP.md).
