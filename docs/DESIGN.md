# Design

Binding design decisions of the finished phases, with the module layout and the power-stage contract. Read the
decisions table before designing anything; a change to a decision is a decision of its own (record it here and
in [LOG.md](LOG.md)). The current phase is planned in [PLAN.md](PLAN.md); its decisions move here when it is done.

## v1 goal (reached 2026-11-29)

One PMSM (DFRobot FIT1036) on nucleo_c542rc + X-NUCLEO-IHM16M1 (3 low-side shunts) goes standstill → closed-loop speed
control → stop, commanded from the shell, with HW over-current protection. Same code passes a
closed-loop simulation in CI on `native_sim`.

Idiomatic, MCU-agnostic Zephyr module, implemented from first principles (textbook Clarke/Park,
SVPWM, PI, Luenberger observer + PLL); no code copied from ST MCSDK, TI, or others.

## Decisions (v1)

| Topic | Decision |
|---|---|
| Abstraction boundary | Power-stage driver class (synchronised PWM + current/Vbus sampling), not Zephyr `pwm`/`adc` APIs → full TIM1/ADC HW acceleration kept. Portable = math core + motor subsystem; per-MCU = one power-stage driver. Cost: one indirect call per PWM cycle |
| Target | nucleo_c542rc (STM32C542RC; C562RE unavailable) + X-NUCLEO-IHM16M1 + DFRobot FIT1036, see `docs/HARDWARE.md`. v1 uses only what the cheapest C5 (C531) also has: TIM1 + ADC1 |
| Numerics | `float32` (FPU), no fixed-point |
| PWM | Frequency from DT (default 20 kHz), center-aligned, FOC loop every cycle |
| Current sensing | 3 low-side shunts, ADC1 only: per cycle convert all three currents + Vbus (one fixed injected sequence, the C5 has no JSQR queue); the driver keeps the 2 phases with the longest low-side window and rebuilds the 3rd from ia+ib+ic=0 |
| Phase voltages | Computed from duties: `v_x = (d_x − mean(d)) · Vbus`. Duty→sample delay modelled explicitly (duty history buffer); the observer uses the duty actually applied during the interval preceding the sample. Sim models the same delay; M5 verifies it on a scope |
| ISR context | FOC in ADC-EOC ISR (`IRQ_DIRECT_CONNECT` in the driver, callback into motor), no kernel calls. ISR owns everything per-cycle: sampling, forced-angle integration, observer + PLL, angle select, current loop, per-cycle fault checks |
| Thread context | Dedicated motor thread at 1 kHz (not the system work queue): speed PI, reference ramps, state transitions, fault handling/reporting |
| ISR ↔ thread data | Two structs, each single-writer: `cmd` (thread → ISR: state, id/iq refs, forced-angle speed) and `status` (ISR → thread). Exchanged via double buffer + atomic index; no locks in ISR |
| Startup | Align (d current ramp at 0, then the vector turns 90° in the start direction: no 180° dead point) → I/f ramp (current loop closed, current on the forced d axis; PLL slaved to the forced angle below ½ handover, then free on the observer) → hard switch to observer at fixed handover speed: current-PI integrators rotated into the PLL frame, speed-PI integrator preloaded with the torque part i_start·sin(δ) of the I/f current → closed loop. Handover speed ≥ the speed where ω·ψ clearly exceeds R·i_start (Rs errors read as EMF in I/f, see [LOG.md](LOG.md), M3.2–M3.4). Direction fixed at start, minimum speed = handover speed |
| Observer | Luenberger on αβ current model; back-EMF states with rotating model (de/dt = ω·J·e, ω from PLL). Angle + speed from a normalised PLL with a frequency aid ([LOG.md](LOG.md), M3.1). Speed feedback for the 1 kHz loop = PLL speed averaged over 60° electrical in the ISR (cancels the 6·f_e wobble from back-EMF harmonics, [LOG.md](LOG.md), speed noise) |
| Gains | Computed from motor params at init: PI by pole cancellation (Kp = L·ωc, Ki = R·ωc), observer poles and PLL bandwidth as multiples. Bandwidths in DT |
| Faults v1 | HW break (TIM1 BRK, raised via `foc_cycle_trip`) → PWM off. SW per cycle while the PWM is on: over-current (any phase, NaN trips), over/under-voltage (NaN trips both) → zero voltage in the same cycle, state = FAULT, PWM off. Latched in ISR and thread; cleared only via `stop`. The ISR clamps the current reference to the trip level |
| API | Zephyr device per motor (`compatible = "pmsm,motor"`) referencing a power-stage node. API: `start`, `stop`, `set_speed`, `get_status` |
| DT params | Integers with explicit units (`resistance-micro-ohms`, `inductance-nano-henries`, `flux-linkage-micro-webers`, `pole-pairs`, `inertia-nano-kg-m2`, `max-current-milliamps`, bandwidths in Hz…), converted to float once at init |
| Verification | ztest unit tests + closed-loop sim. Sim (M2/M3) = plain C plant + FOC core in a ztest loop, no devices/timers → deterministic. `sim-power-stage` driver only in M4 to test the device layer |
| Packaging | This repo = Zephyr module + `west.yml` (T2 manifest pinning Zephyr). West workspace lives outside the repo |

## IP / patents

All used techniques are textbook and decades old. Avoid: vendor-branded observers, single-shunt
phase-shift schemes, copying vendor code/structures. Not legal advice — FTO check before product
release. Patents checked for zero-speed operation (HF injection and alternatives): [PLAN.md](PLAN.md), IP.

## Module layout

```
west.yml                        # pins zephyr + hal_stm32 + cmsis_6
.devcontainer/                  # devcontainer.json, post-create.sh (west init/update)
zephyr/module.yml  CMakeLists.txt  Kconfig
include/pmsm/foc.h              # pure-C core API (no Zephyr deps); tiny transforms inline
include/pmsm/motor.h            # public device API
include/pmsm/power_stage.h      # driver class API; power_stage_sim.h: sim extras (plant access, BRK, offsets)
include/pmsm/plant.h            # plant model API (sim only)
lib/plant/                      # plant.c: pure-C PMSM + ideal inverter, double precision (CONFIG_PMSM_PLANT)
lib/foc/                        # transforms.c (sincos, circle limit) svpwm.c pi.c gains.c foc.c (current loop) observer.c (+ duty history) pll.c
                                # cycle.c (per-cycle ISR part: faults, forced angle, angle select) seq.c (1 kHz startup/speed sequencer)
subsys/motor/                   # motor.c (device, ISR glue, thread, faults), motor_shell.c
drivers/power_stage/            # power_stage_sim.c, power_stage_stm32.c
dts/bindings/                   # vendor-prefixes.txt (pmsm); power-stage/pmsm,sim-power-stage.yaml,
                                # pmsm,stm32-power-stage.yaml (child of the TIM node); motor/pmsm,motor.yaml
tests/lib/foc/                  # unit tests
tests/sim/                      # closed-loop scenarios on the plant (no devices)
tests/power_stage/              # sim power-stage driver: API contract + closed loop through the API
tests/motor/                    # device layer on sim power stage
samples/motor_basic/            # shell sample; boards/nucleo_c542rc.overlay
samples/power_stage_pwm/        # M5.1 scope check: fixed duties, debug pin per cycle (nucleo_c542rc)
docs/PLAN.md (current phase)  DESIGN.md  LOG.md  FEATURES.md  HARDWARE.md  BRINGUP.md
```

### Power-stage API (`include/pmsm/power_stage.h`)

- `power_stage_calibrate_offsets(dev)` — thread, outputs off
- `power_stage_enable(dev)` (re-arms BRK; `-EIO` while BRK active), `power_stage_disable(dev)` (duty → 0.5); ISR-safe
- `power_stage_set_duty(dev, da, db, dc)` — 0..1, clamped to [1 − max_duty, max_duty], NaN → 0.5, latched at the
  next update event
- `power_stage_register_cb(dev, fn(dev, const struct power_stage_sample *, user), user)` with
  `power_stage_sample = {ia, ib, ic, vbus, flags}`; `POWER_STAGE_FLAG_BREAK` reports a hardware break.
  The callback runs every PWM period, outputs on or off; enable/disable switch the bridge only
- `power_stage_get_info(dev)` — `ts`, `dead_time`, `max_duty` (sampling window), `duty_delay`

STM32 impl: TIM1 centre-aligned, CH1–3 PWM mode 1 with preload, RCR = 1 so the update (and the
callback) falls on the counter peak = centre of the low-side window, duty_delay 1. No complementary
outputs or timer dead time: the STSPIN830 (MODE low) takes INx + ENx and inserts its own dead time;
ENx are GPIOs. OC4 → TRGO2 → ADC injected sequence (ia, ib, ic, vbus) with the JEOS IRQ (M5.2). BRK (M5.3,
`break-input`): BKIN = STSPIN830 EN/FAULT clears MOE in hardware (OSSI: outputs forced low); the ADC ISR polls
BIF, drops ENx and reports the break once; `enable` returns `-EIO` while BIF is set.

### Core algorithm per cycle (ISR)

sample → Clarke → observer update (applied v_αβ) → PLL → angle select (forced / observer per
state) → Park (sin/cos once) → PI d/q with anti-windup → voltage circle limit → inverse Park →
SVPWM (min/max zero-sequence injection) → `set_duty` → fault checks.

## Verification

- `west twister -T spin/tests -T spin/samples -p native_sim -p native_sim/native/64 -p nucleo_c542rc` (from
  `/workdir`) runs unit + sim + device tests and builds the samples (CI-ready).
- `scripts/lint.sh`: Zephyr clang-format + checkpatch, GCC `-fanalyzer` on the ARM build, and the
  tests on `native_sim/native/64` under ASan + UBSan (a finding fails the test).
- `west build -b nucleo_c542rc samples/motor_basic` builds.
- On target: shell commands; ISR budget < 50 % of PWM period at 20 kHz.
