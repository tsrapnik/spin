# Hardware setup (v1 bring-up)

Reference hardware for v1 bring-up: which parts to use, the board modifications they need, the jumper settings and the pin map.
Pin facts below were checked (2026-11-27) against the X-NUCLEO-IHM16M1 schematic (DB3613), the MB2213 schematic
(rev B-02, C542RC variant, incl. its default solder bridges), UM3615 tables 16–18 and the `hal_stm32` pinctrl for
the C542RC. Local copies are in `docs/ref/` (gitignored). Items marked **⚠ unverified** still need a check on the
real hardware.

## Bill of materials

| Part | Role | Source | Notes |
|---|---|---|---|
| NUCLEO-C542RC (MB2213) | Control board, STM32C542RC | Mouser | Same PCB and headers as NUCLEO-C562RE, but only **ADC1**. Fine for v1, which uses only TIM1 + ADC1 |
| X-NUCLEO-IHM16M1 | Power stage: STSPIN830, 3 low-side shunts, TSV994 op-amps | Mouser | 7–45 V, 1.5 A rms. Morpho-only connection (CN7/CN10). Measured ≈ 0.6 Ω per leg (RDS(on) + shunt) and ≈ 200–250 ns break-before-make on OUTx ([LOG.md](LOG.md), M5.2 dead time) |
| DFRobot FIT1036 (4015 gimbal) | PMSM, 24N22P, AS5600 encoder | Mouser `426-FIT1036` | Sold as "BLDC", but it is a concentrated-winding gimbal outrunner and is meant for FOC (see Motor) |
| Bench PSU | DC bus | Already owned | 30 V / 5 A, adjustable, with current limit |

Alternative control board: NUCLEO-C5A3ZG (Nucleo-144) connected with jumper wires. See the appendix.

## Motor: DFRobot FIT1036

| Parameter | Value | Source |
|---|---|---|
| Supply | 12–36 V (24 V rated) | DFRobot |
| Rated current | 0.65 A @ 12 V, 1.4 A @ 24 V; max 4 A | DFRobot wiki |
| Speed | 1100 rpm @ 24 V | DFRobot |
| Max torque | 3500 g·cm ≈ 0.34 Nm (≈ 15 N at the 22.5 mm rim) | DFRobot |
| Pole pairs | 11 (24 slots, 22 poles) | DFRobot wiki |
| Resistance | **Rs ≈ 1.93 Ω** per phase: 3.8 / 3.9 / 3.9 Ω line-to-line, halved (the wiki's 4.8 / 7.2 Ω match neither) | measured 2026-11-27, room temperature. The controller uses 2.53 Ω (winding + 0.6 Ω per IHM16M1 leg, [LOG.md](LOG.md), M5.2 dead time), `include/pmsm/motors/fit1036.h` |
| Inductance | **Ls ≈ 0.63 mH** per phase: 30 mV pp at 1 kHz line-to-line drives 1.2 mA rms, so \|Z\| = 10.6 mV / 1.2 mA = 8.84 Ω, X = √(8.84² − 3.87²) = 7.95 Ω, L_ll = X / (2π·1 kHz) = 1.27 mH, halved. Small-signal, one rotor position. Electrical time constant Ls/Rs ≈ 0.33 ms | measured 2026-11-27 |
| Saliency | **Not round:** incremental L_d ≈ 0.47 mH, L_q ≈ 0.81 mH at i = 0, 10 kHz square-wave injection (V_h 2 V, 24 V bus); k_s = (L_q − L_d)/(L_q + L_d) = 26 % at one position, 22–36 % over 12 positions, low-L axis within ±7° el of the encoder d axis. Saturation saliency: L_d 452 / 493 µH at ±0.25 A on d, 414 / 551 µH at ±0.8 A; axis moves ≈ 9° el per A of i_q. In `fit1036.h` as `FIT1036_LD/LQ` ([LOG.md](LOG.md), Z1.2 HF response) | measured 2026-11-30 |
| Flux linkage | **ψ ≈ 9.6 mWb**: back-EMF line-to-line 16 V pp at a 13 ms electrical period (hand-turned), so E_ph,peak = 8/√3 = 4.62 V at ωe = 2π/13 ms = 483 rad/s. Predicts ≈ 1260 rpm no-load at 24 V with SVPWM (DFRobot: 1100 rpm) | measured 2026-11-27 |
| Kt | **≈ 0.16 Nm/A** (1.5·p·ψ, peak phase current) | from ψ |
| Rotor inertia | **2.4e-5 kg·m²** (was the estimate 6e-6 from a 30 g ring at r ≈ 14 mm). Torque steps at 0.1–0.2 A from rest, ω² against the angle over whole detent periods (`zs inertia` in samples/hfi_bench; LOG.md, P4.2 inertia). Effective friction while accelerating to ≈ 50 rad/s: 8–9 mNm | measured |
| Thermal | ⚠ **estimates**, not measured: winding heat capacity C ≈ 15 J/K, winding-to-ambient R_th ≈ 15 K/W (τ ≈ 225 s); R_s reference temperature 25 °C (the 1.93 Ω reading was at room temperature, not logged). Copper α 3930 ppm/K. In `fit1036.h` as `FIT1036_THERMAL_*`; measure by a DC heat-up/cool-down (PLAN.md, W1.x) | estimate 2026-12-25 |
| Encoder | AS5600, 12-bit absolute, I²C (optional; v1 is sensorless). As received the magnet reads **too weak** (AGC 128, magnitude ≈ 1040; LOG.md, Z1.1 AS5600 reference): the upstream Zephyr driver refuses to read, raw reads work. Refitted without the spacers, chip ≈ 1 mm from the magnet and centred: status ok, magnitude ≈ 2100. Encoder error after centring ≈ 4° el at 2 per mechanical turn, corrected by `enc map` | DFRobot |

Is it a PMSM? Probably yes. Check by spinning the rotor by hand and scoping one line-to-line voltage: a sinusoid means
it behaves as a PMSM. A non-ideal back-EMF only adds torque ripple under FOC.

## Power supply settings

- Set the PSU to **24 V** (or 12 V for the first runs), with the **current limit at about 1.5 A**.
- Never use 30 V without a working current loop. Locked-rotor current is 24 V / ~7 Ω ≈ 3.4 A, which is above the
  IHM16M1's 1.5 A rms rating.
- Set the firmware `max-current-milliamps` to **≤ 1400**.
- Connect the motor supply to the IHM16M1 CN1 screw terminal (1 = GND, 2 = VIN) or to the J4 jack. The Nucleo is powered from
  ST-LINK USB.

## IHM16M1 configuration

### Jumpers: FOC, 3-shunt (board default)

| Jumper | Setting | Meaning |
|---|---|---|
| JP4, JP7 (bottom solder bridges) | **Open** | Three-shunt topology |
| J5, J6 | **Closed** | Op-amps: gain 1.53, offset 1.56 V (FOC) |
| J2 | **2-3** | STSPIN830 PWM current limiter disabled (SNS to GND) |
| J3 | 1-2 (fixed 0.497 V) or 2-3 (MCU REF via PB4 PWM) | Only relevant if J2 = 1-2 |

### Resistor modifications (NUCLEO-C542RC)

**Status (2026-11-27): R34, R35 and R42 are removed on our board.** All three are 0 Ω links, so a solder blob restores
them. Locations on the top side (`docs/ref/ihm16m1-assy-top-rev4.pdf`): R35 top left under CN10/CN5, left of R37;
R34 left of centre, between R74 and R80; R42 top centre, right of R41 (row R77/R41/R42 next to J5).

The 0 Ω links exist because the board serves several Nucleo-64 families, where one morpho position maps to different MCU
pins. Leaving them fitted can work if firmware never touches the duplicate pins, but removing them is the robust choice.

| Resistor | Action | Reason |
|---|---|---|
| **R34** | **Removed** | It routes phase W to CN10-15 = PA7. On the C542, PA7 and PB1 (phase V) are both ADC1_IN7, so they would couple. Phase W still reaches PB0 through R36 |
| **R35** | **Removed** | It routes EN/FAULT to CN10-14 = PA11 (SB23 ON by default), which is also the user USB-C D−. EN/FAULT still reaches PB12 (TIM1_BKIN) through R37 |
| R42 | Removed (optional, done anyway) | It routes phase V to CN10-24, which is not connected on MB2213 (no-connect in the schematic). Phase V reaches PB1 through R41 on CN10-18 (SB29 ON) |

CN10-1 (BEMF-divider GPIO, directly connected) is free too: on MB2213 it only reaches PC9 through SB9, which is not
fitted (DNF). A quick continuity check of CN10-1 and CN10-24 against GND/3V3/5V on the bare Nucleo costs nothing.

No Nucleo solder-bridge changes are needed: the C542RC defaults route every pin in the map below.

## Pin map: NUCLEO-C542RC + IHM16M1 (stacked)

### Used by v1

| Signal | IHM16M1 | MCU pin | Peripheral | Notes |
|---|---|---|---|---|
| INU / INV / INW | CN10-23 / 21 / 33 | PA8 / PA9 / PA10 | TIM1_CH1 / CH2 / CH3 | High-side PWM (MODE = L: INx selects HS/LS) |
| ENU / ENV / ENW | CN10-30 / 28 / 26 | PB13 / PB14 / PB15 | GPIO out | Half-bridge enables. PB14/PB15 also appear on CN10-35/37 and Arduino D1/D0 (USART1): do not use those |
| EN/FAULT | CN10-16 | PB12 | TIM1_BKIN | Open-drain fault from the STSPIN830, LED D1 red when low. Pull-up |
| STBY (active low) | CN10-29 | PC1 | GPIO out | Drive high to run. On older Nucleo-64 boards this pin was PB5 |
| I_U | CN7-30 | PA1 | ADC1_IN1 | 1.56 V offset, gain 1.53 |
| I_V | CN10-18 | PB1 | ADC1_IN7 | Through R41 |
| I_W | CN7-34 | PB0 | ADC1_IN6 | Through R36 |
| VBUS | CN7-28 | PA0 | ADC1_IN0 | Divider R14 180 kΩ / R19 12 kΩ (1 %) = 1/16: 24 V → 1.5 V, full scale 52.8 V |

Current sense (UM2415 / DB3613 sheet 5): 0.33 Ω low-side shunts (R57/R63/R70), non-inverting TSV994 stage with
gain 1.528 and offset 3.3 V · 680/2880 · 2 ≈ 1.558 V, so **≈ 0.504 V/A**, ±3.1 A linear range around the offset.
The shunt voltage is positive when current flows from the phase into the low-side switch (i.e. out of the motor):
check the sign convention in M5.2.

**ADC input remap (STM32C53x/C542):** ADC1_IN2/IN5/IN6/IN7 each have two possible pins, selected in `SBS_PMCR`
(RM0522 §12.5.4). After reset IN6 is on PA6 and IN7 on PA7, so I_W (PB0) and I_V (PB1) need
`adc-pin-remap = "in6-to-pb0", "in7-to-pb1"`; without it the ADC reads the floating PA6/PA7 pads. The same applies
to PC4 (NTC, IN2) and PC5 (BEMF W, IN5) if they are ever used.

Only ADC1 is available, so the two phase currents per cycle are sampled sequentially, with about 1 µs skew. This matches the
"ADC1 only" decision in [DESIGN.md](DESIGN.md).

### Optional / later

| Signal | IHM16M1 | MCU pin | Peripheral |
|---|---|---|---|
| Speed trimmer R17 | CN7-35 | PC2 | ADC1_IN10, read by `samples/motor_demo` (`aux-adc-channels`, regular conversion). Turning right lowers the reading (`CONFIG_DEMO_POT_INVERT`). ⚠ Mechanical travel (270° assumed) not checked |
| Housing touch front end (add-on, below) | CN7-32 | PA4 | ADC1_IN4, second `aux-adc-channels` entry of `samples/motor_demo`. R39 on the IHM16M1 is not fitted, the pin is free |
| PCB NTC | CN10-34 | PC4 | ADC1_IN2. Shared with user-USB VBUS detection |
| Current-limit REF (PWM) | CN10-27 | PB4 | TIM15_CH1 / LPTIM1_CH2 |
| BEMF U/V/W dividers | CN7-38 / 37 / 36 | PC0 / PC3 / PC5 | ADC (6-step only): ADC1_IN8 / IN11 / IN5. CN7-36 = PC5 via SB27 |
| Hall / encoder J1 (H1/H2/H3) | CN7-17 / CN10-31 / CN10-25 | PA15 / PB3 / PB10 | TIM2_CH1/2/3. PA15/PB3 are shared with SWD/SWO (SB18/SB20 ON). FIT1036 has no Halls |
| AS5600 encoder (not via IHM16M1) | — | PB6 SCL / PB7 SDA | I2C1 (Arduino D15/D14, morpho CN10-3/5, unused by IHM16M1). Power from 3V3 |

### Duplicated nets: configure as input / analog, never output

The IHM16M1 routes some signals to two morpho positions. On MB2213 the second position lands on these pins:

| MCU pin | Net |
|---|---|
| PB5 | VBUS (via CN10-6 / SB22, R31). No ADC on PB5 |
| PC7 | Hall 1 (CN10-4 / SB21, R81) |
| PC6 | Hall 2 (CN10-19, R85) |
| PC8 | Hall 3 (CN10-2 / SB19, R87) |

## Housing touch front end (v4 prototype)

The motor housing as a touch button for `samples/motor_demo` (principle and decisions: [PLAN.md](PLAN.md)). An
add-on on perfboard, no change to either board:

```
housing ──47 pF──22 kΩ──● P ──▶|── N ●──1 kΩ── PA4 (CN7-32)
                        │    D2      │
                       ─┴─ D1      ┌─┴──────┐
                       ─▲─        47 kΩ   47 nF
                        │          │      │
                       GND        GND    GND (CN7-20)
```

D1 conducts from GND into P, D2 from P into N (one BAT54S). Principle and diagram:
[THEORY.md](THEORY.md#touch-on-the-motor-housing).

| Part | Value | Note |
|---|---|---|
| Tap capacitor | 47 pF C0G, ≥ 250 V | From a ring lug under a stator screw, wire away from the phase leads |
| Series resistor R_m | 22 kΩ | Between the tap capacitor and the diodes; R_m·C_m ≈ 1 µs |
| D1, D2 | Schottky (BAT54S or two BAT85/BAT43) | D1 from GND to the tap, D2 from the tap to the output |
| Load | 47 kΩ ∥ 47 nF | Output ≈ 2 ms time constant |
| Output resistor | 1 kΩ | Protects PA4 while the MCU is unpowered |

- Output at 24 V with the 22 kΩ fitted: ≈ 1.58 V released (LOG.md, v4, 2026-12-08); without it ≈ 1.65 V, −8 % light touch,
  −19 % firm grip, and a rise of 8 % at 0.8 A motor current.
- **Earth:** board GND needs an AC path to earth (≥ ≈ 1 nF). A laptop charger on the USB side provides it; on
  battery the touch still shows, with mains hum (not measured yet).
- **22 kΩ in series with the tap capacitor** (fitted 2026-12-08): without it the pump rectifies edge ringing and
  the output depends on the motor current and the rotor angle.
- **Not in the demo prototype, needed in a real implementation** (user decision 2026-12-08): the 22 kΩ pulse-rated;
  tap capacitor ≥ 2 kV; a ≤ 15 pF ≈ 6 V bidirectional ESD diode at the diode node;
  no TVS on the housing. See FEATURES.md, Hardware.
- ⚠ Photo of the board and the wiring: to be added.

## Flashing from the devcontainer

The container sees the host's `/dev`, but the ST-LINK nodes need host permissions. On the host (once), then
replug the board:

```sh
sudo tee /etc/udev/rules.d/49-stlink.rules <<'RULES'
SUBSYSTEMS=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="37[45]?", MODE="0666"
KERNEL=="ttyACM*", ATTRS{idVendor}=="0483", MODE="0666"
RULES
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Flash with pyOCD (`pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex`); the board's default runner,
STM32CubeProgrammer, is not in the image. The ST-LINK-V3EC on MB2213 (USB ID 0483:3754) has no mass-storage
drive.

## Bring-up checklist

All done on this board (2026-11-29); the full method with measurements is in [BRINGUP.md](BRINGUP.md).

1. ~~Remove R34 and R35 on the IHM16M1~~ (done, R42 too). Optionally check CN10-1 and CN10-24 for continuity on the bare Nucleo.
2. Check the jumpers against the FOC 3-shunt table.
3. With no motor and the PSU off, flash `samples/power_stage_pwm` and scope PA8–PA10: frequency, centre alignment (BRINGUP stage 2).
4. With the PSU at 12 V / 0.3 A and no motor, check that the ADC offsets read ≈ 1.56 V and that the VBUS reading is plausible (stage 3).
5. With the motor on CN1 pins 3-4-5 and 12 V / 1.5 A: dead time and bridge resistance with a small DC current (stage 5), break input (stage 6).
6. Align at low current, then I/f, then closed loop with `samples/motor_basic` (stage 8). 24 V is fine afterwards; the overlay now targets 24 V (vbus-min 20 V, max-speed 1000 rpm).

## Appendix: NUCLEO-C5A3ZG (Nucleo-144) with jumper wires

Wire from the IHM16M1 header tails to the C5A3ZG morpho pins. Only the listed nets are connected, so none of the
resistor mods are needed. Keep the wires ≤ 10–15 cm and run a GND wire next to the current-sense lines.

| Signal | IHM16M1 | C5A3ZG pin | Peripheral |
|---|---|---|---|
| INU / INV / INW | CN10-23 / 21 / 33 | PA8 / PA9 / PA10 | TIM1_CH1/2/3 |
| ENU / ENV / ENW | CN10-30 / 28 / 26 | PB13 / PB14 / PB15 | GPIO |
| EN/FAULT | CN10-16 | PB12 | TIM1_BKIN |
| STBY | CN10-29 | any GPIO (e.g. PA0) | GPIO |
| I_U / I_V / I_W | CN7-30 / CN10-18 / CN7-34 | PH5 / PB1 / PB0 | ADC2_IN13 / ADC3_IN1 / ADC2_IN6 |
| VBUS | CN7-28 | PH4 | ADC2_IN12 |
| VDD (pull-up rail) | CN7-12 | 3V3 | — |
| GND | CN7-20, CN7-22 | GND | — |

According to Zephyr, the C5A3ZG morpho positions 1–38 seem to follow the Nucleo-64 layout. Direct stacking might
therefore work, but it is **⚠ mechanically unverified** (alignment, clearance of the Zio headers).

## References

- UM2415, X-NUCLEO-IHM16M1 user manual; DB3613 data brief with the full schematic (`docs/ref/`); top assembly /
  silkscreen GU rev4 (`docs/ref/ihm16m1-assy-top-rev4.pdf`)
- UM3615, STM32C5 Nucleo-64 (MB2213) user manual (`docs/ref/`); MB2213 B-02 C542RC schematic (`docs/ref/`)
- UM3616, STM32C5 Nucleo-144 (MB2310) user manual
- Zephyr `boards/st/nucleo_c542rc`, `nucleo_c5a3zg`; `hal_stm32` `dts/st/c5/*-pinctrl.dtsi`
- DFRobot FIT1036 wiki: https://wiki.dfrobot.com/fit1036/
