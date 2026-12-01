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

## v2 goal (reached 2026-12-01)

The FIT1036 on the same board runs **sensorless through zero speed**: it starts from standstill without align or I/f
motion, holds 0 rpm against a load by hand, reverses through zero under closed-loop speed control and hands over to
the v1 back-EMF observer at speed. The AS5600 encoder on the motor is a bench reference only, never in the loop. The
same code passes closed-loop simulations in CI on `native_sim` with a plant that has saliency, saturation and ADC
noise. Results: [LOG.md](LOG.md), Z5.1–Z5.3; physics and derivations: README, "Zero speed: HF injection".

## Decisions (v2: zero speed)

The v1 decisions stay binding except where a row says it supersedes one.

| Topic | Decision |
|---|---|
| Method | Saliency-based HF injection, **pulsating square wave along the estimated d axis** (not rotating, not stepped in the stationary frame; see IP). Works where the motor has geometric or saturation saliency (\|k_s\| ≥ 1 %); the FIT1036 has k_s 22–36 % from d-axis saturation. Motors without saliency keep the v1 start |
| Selection (supersedes v1 "Startup" for HFI motors) | Per motor in DT: `zero-speed = "align-if"` (default, v1 path unchanged) or `"hfi"` with `d-`/`q-inductance-nano-henries` (incremental, at i = 0; k_s derived at build time). `foc_cycle_cfg.hfi_vh` = 0 runs the v1 code path |
| Injection | ±V_h added to v_d̂ after the current PIs (their limit shrinks by V_h), sign alternating every PWM period → f_h = f_PWM/2. Default 1.5 V (angle noise 0.9° el against the audible tone, LOG.md Z5.3); ≤ vbus-min / 4 |
| Sampling and split | Unchanged sampling (one sample per period at the peak). Sample pairs: mean = fundamental (current PIs, observer with the applied voltage minus the injection), sign-weighted difference = HF response. No filters. Fault checks on the raw samples (the peak includes the ripple). An injection history (amplitude, axis, sin/cos) mirrors the duty history |
| Demodulation | Δi in the frame of the axis injected in that period. ε = (1 + k_s)/(2k_s)·Δi_q̂/Δi_d̂: slope 1 at lock, independent of V_h and V_bus, limited to ±1; 0 if the along-axis response is below a quarter of the expected minimum. Into the existing PLL with the offset of the injection axis, taken modulo π (`foc_pll_step_err`) |
| Polarity | **One-sided** saturation test: along-axis response per volt over a 5 ms window at i_d = 0, then at +I_p (0.5 A, 3 ms ramps). Ratio > 1 keeps θ̂, < 1 turns θ̂, the speed-average history and the current-PI integrators by π; contrast < 1 % → `FOC_FAULT_HFI`. No opposite pair of excitations (IP). Short windows because the bias makes torque where the HF axis is off the magnet axis (LOG.md, Z5.1) |
| Start path | STOP → offsets → HF_LOCK (50 ms, PLL on ε, no fundamental current) → POLARITY → RUN with ω_ref = 0 and the speed PI at 0. No align, no I/f, no minimum speed, no fixed direction |
| Blend | PLL error w·ε_HF + (1 − w)·ε_EMF, frequency aid × (1 − w) (`foc_pll_step_mix`); w = min(level, s), s = 1 below `hfi-blend-low-rpm`, 0 above `hfi-blend-high-rpm`, **rate-limited** to `hfi-fade-ms` so a speed transient at standstill cannot hand over to an absent EMF. Injection level fades to 0 above `hfi-off-rpm`, back in below the blend high speed; starts at 1 when RUN is entered below it. The observer runs all the time |
| Cross-saturation | Not compensated: ≈ 9° el per A of i_q on the FIT1036, < 1 % torque at the current limit (LOG.md, Z5.2). θ_c(i_q) stays a backlog item |
| ISR budget and placement | < 50 % of the period stays the limit. With `CONFIG_PMSM_RAM_TEXT` (default with the STM32 power stage) the per-cycle code runs from SRAM: max 20.6 µs (41 %) with HFI; from flash 25.8 µs (52 %) because of instruction-cache misses after thread activity (LOG.md, Z5.3) |
| Simulation | Plant with flux-linkage states: L_d ≠ L_q, d-axis saturation (polarity), cross-saturation; sim power stage with ADC quantisation and seeded noise (deterministic, off by default). Parameters fitted to the bench (`include/pmsm/motors/fit1036.h`) |
| Reference sensor | AS5600 on I2C1, `samples/hfi_bench` only, raw angle reads; electrical offset and encoder error from a 120-point map in both directions (`enc map`), not one align |

Alternatives evaluated and not chosen (do not re-evaluate from scratch): two-sided ±I_p polarity test (IP, see
below); I/f through zero with stabilisation (no position, slips under load steps; backlog for motors without
saliency); stationary-frame test vectors (INFORM; close to US9236821, more voltage steps per estimate); rotating
sinusoidal injection (filters, more voltage, rotating-field step of US7944164); sinusoidal pulsating injection with
heterodyne demodulation (filters cost bandwidth and cycles); a better back-EMF observer (cannot reach zero speed);
vendor algorithms (closed, likely patented). Backup methods prepared but not needed: motional-EMF dither (B1) and the
AS5600 below the handover speed (B2).

## IP / patents

All used techniques are textbook and decades old. Avoid: vendor-branded observers, single-shunt
phase-shift schemes, copying vendor code/structures. Not legal advice — FTO check before product
release, especially for the US.

Patents checked for zero-speed operation (2026-11-30; Google Patents dates are estimates):

| Patent | Claims (essence) | Status | Rule for this project |
|---|---|---|---|
| US5585709 (WARF; Jansen, Lorenz) | HF signal on top of the drive, position from the response | Expired 2013 | Basic HF injection is free |
| US7157876 (Yaskawa) | Phase offset between the PWM carriers of two phases, carrier-band currents | Expired | Not used |
| US9236821 (Yaskawa) | Pilot voltage vector **turned 90° every cycle in αβ**, position from the current change | Active to ~2032 | No stepped/rotating injection vector in the stationary frame. Ours pulsates (0°/180°) along d̂ in the estimated rotor frame |
| US7944164 (Rockwell) | Standstill: weak **rotating** HF field finds the axis, then pulses along it find the polarity | Active to ~2029 | No rotating field to find the initial axis: pulsating d̂ injection does it, then the d-bias polarity test |
| US10784805 (Wolong; Bojoi, Zhang, Jiang; priority 2020-02-19) | Read 2026-11-30 (Google Patents; claims paraphrased by a fetch agent, not verbatim). Apparatus claims 1, 7, 8: IPMSM with interior magnets; polarity from two opposite pulses (peak d current, current integral, or "magnetic anisotropy" from two opposite-amplitude pulses). Method claim 9: generate first and second pulse voltages of **opposite amplitude**, sense both current responses, **compare** them → polarity (IPMSM only in the preamble). Method claim 15: HF signal → position, then two pulse voltages at the estimated position → polarity, then speed control from standstill. HF waveform not claimed | Active to ~2040 | A ±I_p test would be close to claims 7/9/15 (two opposite d excitations, responses compared). Hence the one-sided polarity test: **one** d bias compared with the unbiased response on the same axis, no opposite pair. Whether the IPMSM preamble limits claims 9/15 for an SPMSM is a legal question: FTO |
| US11894740B1 (Wolong; priority 2023-08-15) | Read 2026-11-30 (as above). Claims 1, 13: PM-assisted SynRM (surface bridges, flux barriers); positive and negative voltage pulse, current response to each, polarity from both; claim 24: choosing the pulse magnitudes from the bridge saturation | Active to ~2043 | Motor type (PMa-SynRM, surface bridges) does not match; the one-sided test also has no positive/negative pulse pair |
| US11251734 (Sega, individual; priority 2017-09-22) | Read 2026-11-30. Independent claims 1, 13, 14: BLDC three-interval PWM scheme (T1/T2/T3 with slow and fast decay), and commutation-point functions whose maximum indicates temperature or magnet strength. Position (dependent claims) from open-phase voltage pulses. No HF injection, no polarity claim | Active to ~2038 | Not applicable: sinusoidal FOC with SVPWM, no open-phase measurement. Family members (US11309819 "Initial rotor position detection", US11264930) not read |
| US10992245 (Steering Solutions / Nexteer; backup method) | Sinusoidal dither shakes the rotor; current band-passed at the dither frequency; **"impedance" for a pseudo saliency**; position from that impedance. US only (DE withdrawn, no EP, CN reportedly lapsed) | Active to ~2038 | Backup method, not used: no sinusoidal dither + impedance; demodulate the motional EMF in the observer, square-wave/PRBS dither. Prior art: Kereszty, Leppänen, Luomi, IECON 2003 |
| US7759897 (ABB) | d/q injection at different frequencies, DC-link current only | Active to ~2029 | Not applicable (three phase currents) |
| ST ZeST / HSO | Not published | Probably patented | Nothing to copy; search ST as assignee in the FTO |
| CN square-wave variants (e.g. CN106208872A) | Add-on filters/algorithms | Active | Only relevant for sales in CN; don't use their add-ons |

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
                                # hfi.c (square-wave injection; per-cycle parts inline in foc.h)
                                # cycle.c (per-cycle ISR part: faults, forced angle, HF split/blend, angle select)
                                # seq.c (1 kHz sequencer: align/I-f or HF lock/polarity, speed loop)
subsys/motor/                   # motor.c (device, ISR glue, thread, faults), motor_shell.c
drivers/power_stage/            # power_stage_sim.c, power_stage_stm32.c
dts/bindings/                   # vendor-prefixes.txt (pmsm); power-stage/pmsm,sim-power-stage.yaml,
                                # pmsm,stm32-power-stage.yaml (child of the TIM node); motor/pmsm,motor.yaml
tests/lib/foc/                  # unit tests
tests/sim/                      # closed-loop scenarios on the plant (no devices); test_hfi_{cycle,start,robust}.c
tests/power_stage/              # sim power-stage driver: API contract + closed loop through the API
tests/motor/                    # device layer on sim power stage; hfi.overlay + test_hfi.c (pmsm.motor.hfi)
samples/motor_basic/            # shell sample; boards/nucleo_c542rc.overlay
samples/power_stage_pwm/        # M5.1 scope check: fixed duties, debug pin per cycle (nucleo_c542rc)
samples/hfi_bench/              # v2 bench: AS5600 reference (enc), HF sweeps (hfi), zero-speed starts/profiles (zs)
scripts/                        # lint.sh, motor_trace.py, gen_timing_svg.py, gen_hfi_svg.py (docs/img)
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

sample → fault checks (raw samples) → Clarke → observer update (applied v_αβ) → PLL → angle select (forced /
observer per state) → Park (sin/cos once) → PI d/q with anti-windup → voltage circle limit → inverse Park →
SVPWM (min/max zero-sequence injection) → `set_duty`.

With HF injection: Clarke → sample-pair split (fundamental, HF response) → observer on the fundamental (applied
v_αβ minus the injection of that period) → ε from the HF response in its injection axis → PLL on the blend of ε and
the EMF error → PI d/q on the fundamental with the limit reduced by V_h → inverse Park → + ±V_h along the advanced
d axis → SVPWM. In HF_LOCK/POLARITY: full injection, HF error only; POLARITY sums the along-axis response per volt
for the sequencer.

## Verification

- `west twister -T spin/tests -T spin/samples -p native_sim -p native_sim/native/64 -p nucleo_c542rc` (from
  `/workdir`) runs unit + sim + device tests and builds the samples (CI-ready).
- `scripts/lint.sh`: Zephyr clang-format + checkpatch, GCC `-fanalyzer` on the ARM build, and the
  tests on `native_sim/native/64` under ASan + UBSan (a finding fails the test).
- `west build -b nucleo_c542rc samples/motor_basic` builds.
- On target: shell commands; ISR budget < 50 % of PWM period at 20 kHz (`ps timing`).
- v2 on target, against the AS5600 (`samples/hfi_bench`): `zs pol 72` (polarity right at every start position,
  motion before RUN < 5° mech), `zs prof` through zero and the blend region, hold at 0 by hand.
