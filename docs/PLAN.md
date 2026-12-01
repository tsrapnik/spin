# Zero-speed operation — plan (v2)

Status legend: `[ ]` todo · `[~]` in progress · `[x]` done · `[!]` blocked/needs decision.

Living documents: this plan (current phase), [DESIGN.md](DESIGN.md) (binding decisions of finished phases, module
layout, power-stage contract), [LOG.md](LOG.md) (engineering log: append findings after every step, section v2),
[FEATURES.md](FEATURES.md) (backlog), [HARDWARE.md](HARDWARE.md), [BRINGUP.md](BRINGUP.md). Anything not needed
for the v2 goal goes to FEATURES.md. When v2 is done, its decisions move into DESIGN.md and this file is
replaced by the next plan.

## Goal (v2 done =)

The FIT1036 on nucleo_c542rc + IHM16M1 runs **sensorless through zero speed**: it starts from standstill without
align or I/f motion, holds 0 rpm against a load (by hand), reverses through zero under closed-loop speed control,
and hands over smoothly to the v1 back-EMF observer at speed. The AS5600 encoder on the motor is the **reference
only** (bench measurements, accuracy checks), never in the control loop. The same code passes closed-loop
simulations in CI on `native_sim`, with a plant that has saliency, saturation and ADC noise.

Method: **pulsating square-wave HF voltage injection along the estimated d axis**. Gate: the FIT1036 (24N22P
surface-magnet outrunner) may have too little saliency; milestone Z1 measures it first and decides between this
method and the backup plan below. Motors without saliency keep the v1 start (align → I/f → observer).

## Decisions

The v1 decisions in [DESIGN.md](DESIGN.md) stay binding except where a row below supersedes one (marked).

| Topic | Decision |
|---|---|
| Method | Saliency-based HF injection, pulsating along the estimated d̂ axis (not rotating, not in the stationary frame; see IP). Works only where the motor has saliency (geometric or saturation): Z1 gates it |
| Injection | Square wave ±V_h added to v_d̂, sign alternating every PWM period → f_h = f_PWM/2 (10 kHz at 20 kHz). Added after the current PIs; the PI voltage limit shrinks by V_h while injecting. V_h from DT, ≤ a fraction of Vbus |
| Sampling | Unchanged: one sample per period at the counter peak (low-side shunts allow no valley sample). The sample pairs and the duty delay come from the existing duty history (delay 1) |
| Separation | Two consecutive samples per pair: the mean is the fundamental current (fed to the current PIs and the observer; the observer's voltage is the applied one minus the injection), the sign-weighted difference Δi = s·(i[k] − i[k−1]) is the HF response. The fault checks keep the raw samples (the peak includes the HF ripple; changed in Z3.2). No band-pass or low-pass filters |
| Demodulation | Δi in the frame of the axis injected in that period (kept in the injection history): Δi_d̂ = V_hT_s·S(1 + k_s cos 2θ̃), Δi_q̂ = V_hT_s·D·sin 2θ̃ (S, D mean and half-difference of 1/L_d, 1/L_q). Normalised error ε = (1 + k_s)/(2k_s) · Δi_q̂/Δi_d̂ = (1 + k_s)/2 · sin 2θ̃/(1 + k_s cos 2θ̃), k_s = (L_q − L_d)/(L_q + L_d) from DT (sign included): slope 1 at lock (ε ≈ θ̃, the scale of the EMF error), independent of Vbus and V_h, limited to ±1. Fed into the existing PLL (same PI, same frequency limits) through `foc_pll_step_err` (error + offset of the injection axis to the PLL angle; no frequency aid) |
| Polarity | HF lock leaves a 180° ambiguity. Resolve with the d-axis saturation, **one-sided** (decided 2026-11-30 after reading US10784805): on the locked axis measure the HF response Δi_d̂ per volt at i_d = 0, then with a single bias +I_p; larger response with +I_p (lower incremental L_d: the bias adds to the magnet flux) = correct, else flip θ̂ by π. No opposite pair of pulses or biases, no comparison between two opposite excitations, no rotating-field step (see IP). Bench margin: ratio 1.044 / 1.09 / 1.14 at 0.25 / 0.5 / 0.8 A if right, the inverse if wrong; the zero-bias reference sits at the geometric mean of ±I_p within 1.2 % (dead-time offset bound), noise ≈ 0.1 % from 20 ms windows. Fallback if the contrast is too small: a small q-current nudge and the sign of the HF-tracked motion. Timing from Z5.1: windows 5 ms, ramps 3 ms at 0.5 A (`polarity-window-ms`, `polarity-ramp-ms`): the bias makes torque wherever the HF axis is off the magnet axis, longer windows moved the rotor up to 6.5° mech, a smaller bias lost too much contrast at the weakest position |
| Start path (supersedes v1 "Startup" for HFI motors) | STOP → offsets → HF_LOCK (inject, PLL on ε, no fundamental current) → POLARITY → RUN with ε as angle error. No align, no I/f, no minimum speed, no fixed direction: speed reference may cross zero |
| Low/high-speed transition | PLL error = w·ε_HF + (1 − w)·ε_observer (`foc_pll_step_mix`, frequency aid × (1 − w)), w = min(level, s), s = 1 below ω_1, 0 above ω_2, linear between in \|ω_f\|, **rate-limited** to the fade time so a PLL speed transient at standstill cannot hand over to the EMF (Z3.2); injection level fades to 0 above ω_off and back to 1 below ω_2 (hysteresis ω_2…ω_off), starts at 1 when RUN is entered below ω_2. The observer runs all the time (as now) on the fundamental current and the fundamental voltage |
| Compatibility | DT selects the zero-speed method per motor (`zero-speed = "hfi"`, default the v1 align + I/f). The v1 path stays tested and unchanged |
| Load-dependent angle offset | Cross-saturation moves the HF saliency axis with i_q. Measured in Z1 against the encoder; if > the accuracy target, a compensation θ_c(i_q) (a few DT points, interpolated) is added in Z5 |
| Reference sensor | AS5600 on I2C1 (PB6/PB7, HARDWARE.md), only in bench samples and hardware tests. Raw RAW ANGLE reads (`samples/hfi_bench`, `enc_read()`), not the upstream driver's fetch (it refuses to read while the magnet status is weak). Electrical offset and the encoder error vs mechanical angle (harmonics 1–4 per turn) from `enc map` (120 held points per turn, both directions), not from one align, which is only good to ±5° el (LOG.md, Z1.1 AS5600 reference) |
| Simulation | Plant gets L_d ≠ L_q, a d-axis saturation curve (polarity) and optional cross-saturation, with flux-linkage states so incremental and apparent inductances stay consistent; sim power stage gets ADC quantisation + seeded noise (deterministic). Parameters fitted to the Z1 measurement |
| Budget | ISR < 50 % of the 20 kHz period stays the limit (v1: max 41 %). HFI adds one Park/inverse Park of Δi and a few multiply-adds; re-measured in Z5 |

## IP / patents (checked 2026-11-30)

Not legal advice: a patent attorney's FTO is needed before a product release, especially for the US. Google
Patents dates are estimates.

| Patent | Claims (essence) | Status | Rule for this project |
|---|---|---|---|
| US5585709 (WARF; Jansen, Lorenz) | HF signal on top of the drive, position from the response | Expired 2013 | Basic HF injection is free |
| US7157876 (Yaskawa) | Phase offset between the PWM carriers of two phases, carrier-band currents | Expired | Not used |
| US9236821 (Yaskawa) | Pilot voltage vector **turned 90° every cycle in αβ**, position from the current change | Active to ~2032 | No stepped/rotating injection vector in the stationary frame. Ours pulsates (0°/180°) along d̂ in the estimated rotor frame |
| US7944164 (Rockwell) | Standstill: weak **rotating** HF field finds the axis, then pulses along it find the polarity | Active to ~2029 | No rotating field to find the initial axis: pulsating d̂ injection does it, then the d-bias polarity test |
| US10784805 (Wolong; Bojoi, Zhang, Jiang; priority 2020-02-19) | Read 2026-11-30 (Google Patents; claims paraphrased by a fetch agent, not verbatim). Apparatus claims 1, 7, 8: IPMSM with interior magnets; polarity from two opposite pulses (peak d current, current integral, or "magnetic anisotropy" from two opposite-amplitude pulses). Method claim 9: generate first and second pulse voltages of **opposite amplitude**, sense both current responses, **compare** them → polarity (IPMSM only in the preamble). Method claim 15: HF signal → position, then two pulse voltages at the estimated position → polarity, then speed control from standstill. HF waveform not claimed | Active to ~2040 | **The planned ±I_p test is close to claims 7/9/15** (two opposite d excitations, responses compared). Avoid any opposite-pair comparison: polarity from **one** d bias compared with the unbiased response on the same axis (see Polarity row). Whether the IPMSM preamble limits claims 9/15 for an SPMSM is a legal question: FTO |
| US11894740B1 (Wolong; priority 2023-08-15) | Read 2026-11-30 (as above). Claims 1, 13: PM-assisted SynRM (surface bridges, flux barriers); positive and negative voltage pulse, current response to each, polarity from both; claim 24: choosing the pulse magnitudes from the bridge saturation | Active to ~2043 | Motor type (PMa-SynRM, surface bridges) does not match; the one-sided test also has no positive/negative pulse pair |
| US11251734 (Sega, individual; priority 2017-09-22) | Read 2026-11-30. Independent claims 1, 13, 14: BLDC three-interval PWM scheme (T1/T2/T3 with slow and fast decay), and commutation-point functions whose maximum indicates temperature or magnet strength. Position (dependent claims) from open-phase voltage pulses. No HF injection, no polarity claim | Active to ~2038 | Not applicable: sinusoidal FOC with SVPWM, no open-phase measurement. Family members (US11309819 "Initial rotor position detection", US11264930) not read |
| US10992245 (Steering Solutions / Nexteer; backup method) | Sinusoidal dither shakes the rotor; current band-passed at the dither frequency; **"impedance" for a pseudo saliency**; position from that impedance. US only (DE withdrawn, no EP, CN reportedly lapsed) | Active to ~2038 | Backup only: no sinusoidal dither + impedance; demodulate the motional EMF in the observer, square-wave/PRBS dither. Prior art: Kereszty, Leppänen, Luomi, IECON 2003 |
| US7759897 (ABB) | d/q injection at different frequencies, DC-link current only | Active to ~2029 | Not applicable (three phase currents) |
| ST ZeST / HSO | Not published | Probably patented | Nothing to copy; search ST as assignee in the FTO |
| CN square-wave variants (e.g. CN106208872A) | Add-on filters/algorithms | Active | Only relevant for sales in CN; don't use their add-ons |

## Backup plan (if Z1 says no-go)

1. **Saliency fine, polarity contrast too small**: keep HFI, resolve the polarity with the q-current nudge (decision
   table) or, as a last resort, a short v1 align at start (motion of up to ½ pole pitch, then HFI from there).
2. **Saliency too small → B1: motional-EMF dither** (Kereszty/Leppänen/Luomi 2003 style). Inject a small q-current
   dither so the rotor oscillates; the oscillation velocity produces an EMF ê along ±q in the existing observer;
   correlating ê with the known dither sign and averaging gives the angle through the existing PLL. Suits the
   FIT1036's small inertia. Limits: stiction or a stiff load stops the motion; buzz. IP: stay outside US10992245
   (square-wave or PRBS dither, no V/I "impedance", position from the observer EMF). Z1.3 measures the rotor
   motion and the EMF signal per mA of dither, so this decision needs no extra bench session.
3. **Neither works → B2: AS5600 below the handover speed**, the observer above. Not sensorless any more, but zero
   speed with full torque and no IP concern. I²C latency (~0.1 ms + sensor filter) is fine at low speed; the angle
   reaches the ISR through the cmd buffer with latency compensation.

## Not chosen (recorded so they are not re-evaluated from scratch)

- **Two-sided polarity test (±I_p, compare the two HF responses)**: twice the contrast and cancels a common dead-time
  offset, but it is two opposite excitations with compared responses, close to US10784805 claims 7, 9 and 15. The
  one-sided test is good enough on the bench data (Polarity row); do not evaluate the two-sided one again.

- **I/f through zero with stabilisation**: torque at zero speed and reversal without any signal, but no position:
  slips under unknown load steps, needs worst-case current all the time. Stays in FEATURES as a cheap mode for
  motors without saliency.
- **Stationary-frame test vectors (INFORM, Schrödl)**: same physics as the chosen method, but the natural αβ
  sequence is close to US9236821 and it needs more voltage steps per estimate.
- **Rotating sinusoidal HF injection**: needs band-pass/heterodyne filters (lower bandwidth), more voltage for the
  same signal, and the rotating-field step of US7944164 for the initial position.
- **Sinusoidal pulsating injection with heterodyne demodulation**: works, but filters cost bandwidth and cycles;
  the square wave at f_PWM/2 gets the same information per period with a subtraction.
- **Better back-EMF observer / phase-voltage measurement / Rs adaptation**: lowers the minimum speed but cannot
  reach zero (no EMF at standstill; the SPMSM is unobservable at ω = 0 without saliency or motion).
- **Vendor algorithms (ST ZeST/HSO, TI InstaSPIN, …)**: closed and likely patented; first-principles rule.

## Milestones

### Z0 Documentation restructure
- [x] Z0.1 v1 plan split: decisions, layout, power-stage contract, verification → `docs/DESIGN.md`; v1 milestones and
  insights log → `docs/LOG.md` (verbatim, with headings per entry); references across the repo point there; this plan

### Z1 Bench measurement and go/no-go (hardware)
- [x] Z1.1 AS5600 reference: `ams,as5600` on I2C1 in a bench sample (`samples/hfi_bench`, nucleo_c542rc); read rate and
  latency; mechanical → electrical offset (`enc map`, not one align); angle noise at standstill
- [x] Z1.2 HF response vs angle (`hfi sweep/pol/turn` in `samples/hfi_bench`; the injection axis is stepped instead of turning
  the rotor by hand; LOG.md, Z1.2 HF response): pulsating ±V_h along a commanded αβ axis (fixed for many periods, current loop holding
  i = 0 or a d bias), Δi averaged per axis and logged with the encoder angle while the rotor is turned slowly by hand.
  Gives L_d, L_q, k_s (and its harmonics over one electrical turn), noise σ of Δi, and the V_h needed. Then with the
  rotor clamped: k_s and the axis shift vs i_q up to max current (cross-saturation); polarity contrast
  Δi_d̂(+I_p)/Δi_d̂(−I_p) vs I_p on the aligned rotor; repeat at a few rotor positions
- [x] ~~Z1.3 Backup data in the same session: square-wave q-current dither (amplitude, frequency) → rotor oscillation
  from the encoder and EMF signal in the observer~~ Skipped (2026-11-30): with k_s 22–36 % the backup plan is not
  needed; measure it only if HFI fails later
- [x] Z1.4 **Go for HFI** (decided 2026-11-30, LOG.md, Z1.2 HF response): k_s 22–36 % (≥ 3 %), angle σ 0.18–0.7° el from
  1 ms at 1–4 V (≤ 5°), axis shift ≈ 9° el per A of i_q, linear (≤ 20°), polarity contrast 4–14 % at 0.25–0.8 A; the
  36-angle polarity success rate is checked in Z3.4 (sim) and Z5.1 (hardware). Was: Go/no-go. Provisional criteria: |k_s| ≥ 3 % up to max current; angle σ ≤ 5° electrical from 1 ms of
  averaging at V_h ≤ 4 V (24 V bus); axis shift vs i_q ≤ 20° or repeatable enough for θ_c(i_q); polarity contrast
  clear enough for ≥ 99 % correct decisions over 36 start angles. Record L_d/L_q/k_s in HARDWARE.md and
  `include/pmsm/motors/fit1036.h` / `fit1036.dtsi`, the method in BRINGUP.md (new stage), the choice here

### Z2 Plant and sim (host)
- [x] Z2.1 Plant: L_d ≠ L_q, d-axis saturation curve, optional cross-saturation; flux-linkage states; fitted to Z1. Plant
  tests: incremental vs apparent inductance, HF response vs angle matches the analytic Δi, polarity contrast,
  unchanged results for a round motor (v1 scenarios pass unchanged)
- [x] Z2.2 Sim power stage: ADC quantisation and seeded noise per sample (deterministic, off by default for the v1 tests)

### Z3 Core (`lib/foc`, no Zephyr)
- [x] Z3.1 `foc_hfi` (`lib/foc/hfi.c`, per-cycle parts inline in `foc.h`): injection sign, sample-pair split (fundamental
  mean / HF difference), demodulation, normalised ε; `foc_pll_step_err`. Unit tests incl. `test_nonfinite.c`;
  `samples/hfi_bench` uses it (LOG.md, Z3.1 foc_hfi)
- [x] Z3.2 `foc_cycle` integration: injection after the PIs with the reduced voltage limit; PIs and observer on
  the fundamental (faults on the raw samples); PLL error blend ε_HF / ε_obs over ω_1…ω_2 with injection fade and
  hysteresis. `foc_cycle_cfg.hfi_*` (0 = v1 path unchanged), RUN only; sim tests in `tests/sim/src/test_hfi_cycle.c`
  (LOG.md, Z3.2 foc_cycle with HFI)
- [x] Z3.3 Polarity test and start path: states HF_LOCK and POLARITY in `foc_cycle`/`foc_seq`, speed reference through
  zero, method selected by `foc_seq_cfg.hfi` (DT property in Z4.1). Claims of US10784805, US11894740 and US11251734
  read and recorded in the IP table; polarity test made one-sided because of US10784805 (LOG.md, Z3.3 start path)
- [x] Z3.4 Sim scenarios (CI): start from 36 rotor angles with rotor motion < 5° mechanical before RUN and correct
  polarity; hold 0 rpm with load steps; slow reversal ±50 rpm; ramp through the blend region both ways; L_d/L_q/k_s
  ±30 %, Rs ±30 %, noise on; v1 scenarios unchanged. `tests/sim/src/test_hfi_{cycle,start,robust}.c`; d saturation
  ±30 % and an all-worst corner added (LOG.md, Z3.4 robustness)

### Z4 Device and shell
- [x] Z4.1 Binding: `zero-speed`, `hfi-voltage-millivolts`, saliency as `d-`/`q-inductance-nano-henries` (k_s derived;
  `FIT1036_DT_HFI` in the dtsi) instead of `saliency-permille`, blend speeds, fade, lock time, polarity current,
  ramp and window; BUILD_ASSERTs; `motor_start`/`motor_set_speed` accept 0 and sign changes for HFI motors (LOG.md,
  Z4.1 binding)
- [x] Z4.2 `motor_status` / `motor status`: method state (lock, polarity, blend weight), HF amplitude; trace fields for
  ε_HF; `tests/motor` scenarios (start, hold, reversal, fault during HF_LOCK): scenario `pmsm.motor.hfi`
  (`hfi.overlay`, `src/test_hfi.c`) (LOG.md, Z4.2 status, shell, device tests)

### Z5 Hardware
- [x] Z5.1 Standstill: HF lock and polarity vs the encoder over ≥ 36 start angles (success rate, angle error):
  `zs pol` in `samples/hfi_bench`; 72/72 correct, angle error +2.3 ± 4.3° el, motion ≤ 3.0° mech, weakest contrast
  2.2 % near 180° el (LOG.md, Z5.1 standstill on hardware)
- [x] Z5.2 Closed loop through zero: hold at 0 rpm with load by hand, reversal ±100 rpm, blend region; angle error vs the
  encoder from the trace; θ_c(i_q) compensation if Z1 required it: `zs prof`; held through ±0.8 A by hand, error
  −13…+10° el; ±100 / ±300 rpm through zero and the blend; θ_c(i_q) not needed (≤ 2.6 % torque at 13°) (LOG.md,
  Z5.2 through zero on hardware)
- [x] Z5.3 ISR timing re-measured (< 50 %), V_h tuned against audible noise and angle noise: V_h 1.5 V (default);
  timing with HFI 52 % max from flash → **41 %** with the per-cycle code in SRAM (`CONFIG_PMSM_RAM_TEXT`, default y
  with the STM32 power stage; removes the ICACHE-miss tail of up to 3.9 µs, the mean drops 2 %), end ≤ 32.5 µs (LOG.md,
  Z5.3 timing and V_h)

### Z6 Docs
- [x] Z6.1 README (HFI section + diagram of the injection/sampling timing, start states; the physics of **saturation
  saliency**: incremental vs apparent inductance, why a round SPMSM rotor is salient for HF, polarity from the ±i_d
  asymmetry, cross-saturation; derivation of the square-wave response and ε, from LOG.md, Z1.2 HF response),
  integration guide properties, BRINGUP stage, DESIGN.md gets the v2 decisions, FEATURES cleaned up: README "Zero speed: HF injection" (physics, `docs/img/hfi-timing.svg` from
  `scripts/gen_hfi_svg.py`, derivation, start/blend), both start paths in the state diagram, HFI properties and
  `CONFIG_PMSM_RAM_TEXT` in the integration guide; DESIGN.md v2 goal, decisions, rejected alternatives and the IP
  table; BRINGUP stage 14 + checklist rows 11–14; FEATURES and CHANGELOG (LOG.md, Z6.1 docs)

## Verification

As in [DESIGN.md](DESIGN.md#verification) (twister on native_sim, native_sim/native/64 with ASan + UBSan,
nucleo_c542rc builds; `scripts/lint.sh`), plus on target: start/hold/reversal against the AS5600 reference and the
ISR budget.
