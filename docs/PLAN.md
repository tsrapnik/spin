# Touch on the motor housing — plan (v4)

**Done 2026-12-11** with a reduced acceptance (user: the present circuit works; skip the rest of the plan and the
alternatives). Goal, decisions and IP rows are in [DESIGN.md](DESIGN.md), "v4"; this file stays as the record until
the next plan replaces it.

Status legend: `[ ]` todo · `[~]` in progress · `[x]` done · `[-]` skipped (user) · `[!]` blocked/needs decision.

Living documents: this plan (current phase), [DESIGN.md](DESIGN.md) (binding decisions of v1–v3, module layout,
power-stage contract), [LOG.md](LOG.md) (engineering log: append findings after every step, section v4),
[FEATURES.md](FEATURES.md) (backlog), [HARDWARE.md](HARDWARE.md), [BRINGUP.md](BRINGUP.md). Anything not needed
for the v4 goal goes to FEATURES.md. When v4 is done, its decisions move into DESIGN.md and this file is
replaced by the next plan.

## Goal (v4 done =)

In `samples/motor_demo` on nucleo_c542rc + IHM16M1 + FIT1036, a **double tap on the motor** (rotor or stator, one
hand, no second hand on GND) is detected reliably while the drive runs or holds, in all five applications. The
sensor is the motor's own housing: the bridge's common-mode edges drive it through the winding-to-housing
capacitance, a touch loads it, and a small add-on circuit on the devkit (a 47 pF tap and a diode charge pump into
PA4) turns the change into a DC voltage read once per millisecond. The current loop, the HF injection, the ISR and
the injected ADC sequence stay unchanged. The detector is plain C with host tests replaying recorded bench traces.

Background and first bench numbers: LOG.md, "Experiment: motor housing as a touch button" (the dropped shunt-sum
method) and section v4 (housing swing 20.7 / 18.6 / 16.7 Vpp released / light / firm at 24 V). Circuit diagrams and
the reasoning behind them: the "Housing touch front ends" page (artifact, private), circuit B.

Acceptance (bench, 24 V, laptop charger plugged in = board earthed through its Y-capacitor, unless stated):

| Test | Target |
|---|---|
| Double tap | 20 of 20 double taps detected in each application (speed, position, multiturn, knob, zero friction): 10 light, 10 firm, half on the rotor, half on the stator; motor at rest/holding and spinning up to 300 rpm |
| False events | None in 5 min per application without a double tap: hands off; a hand hovering at 1 cm; one long grab; turning the rotor by hand, also fast back-and-forth swings; app switches with their sounds; pot sweeps |
| Latency | Event ≤ 150 ms after the second tap is released |
| Bus voltage | The same double taps detected at 12 V and 30 V without retuning (normalised by V<sub>bus</sub>) |
| Earth | Laptop on battery (no earth): measured and documented (hum, touch size, detection rate); not a pass criterion |
| Budget | ISR unchanged (`ps timing` within noise of the v3 numbers, < 80 %); the touch read and detector ≤ 10 µs per 1 ms step |
| Sim | Detector ztests pass on native_sim and native_sim/native/64 (ASan/UBSan) from synthetic and recorded traces |

Signal (bench 2026-12-08, 24 V, front end without R<sub>m</sub>; LOG.md, v4): V<sub>out</sub> 1.65 V released at the ADC
(2046 counts, r ≈ 0.945), −8 % for a light touch (≈ −165 counts), −19 % firm (≈ −390 counts), −2.5 % with a hand
next to the housing; noise 7.7 counts per sample, 1.1 counts on a 20 ms mean.

## Decisions

The v1–v3 decisions in [DESIGN.md](DESIGN.md) stay binding.

| Topic | Decision |
|---|---|
| Sensing principle (user, 2026-12-05: circuit B) | The housing is a floating electrode on a capacitive divider: C<sub>wh</sub> ≈ 450 pF to the windings, stray C<sub>s</sub> to board GND, the tap C<sub>m</sub>. The excitation is the drive's own common mode: with centre-aligned PWM every leg switches up and down once per period, so v<sub>cm</sub> moves by V<sub>bus</sub> in three V<sub>bus</sub>/3 steps each way at any duty and speed (no leg clamped at max duty 910 ‰). A touch adds the body's capacitance to earth (100–300 pF measured) and lowers the housing swing ΔV<sub>h</sub> = V<sub>bus</sub> · C<sub>wh</sub> / C<sub>total</sub>. No own excitation, no probe periods |
| Measured quantity | The housing **voltage swing** through a tap, not a current in any ground path: then any return path (charger Y-capacitor, USB, earth wire, several at once) works and none can bypass the measurement |
| Earth reference | Board GND needs an AC path to earth well above C<sub>body</sub> (≥ ≈ 1 nF). The laptop charger provides it through the USB ground and its Y-capacitor (bench: works without an earth wire; DC reading megaohms). Optional for battery use: a 4.7 nF Y-rated capacitor from board GND to the PSU's earth terminal. Without any path the touch still shows, with 50 Hz hum (T1.3) |
| Front end | Stator → C<sub>m</sub> 47 pF C0G (≥ 2 kV in the final build, ≥ 250 V on the prototype) → R<sub>m</sub> 22 kΩ pulse-rated (R<sub>m</sub>·C<sub>m</sub> ≈ 1 µs: follows the settled housing voltage) → node P → BAT54S (D1 GND → P, D2 P → N) → node N: R<sub>L</sub> 47 kΩ ∥ C<sub>L</sub> 47 nF (τ ≈ 2 ms) → 1 kΩ → PA4. V<sub>out</sub> = k(ΔV<sub>h</sub> − 2V<sub>f</sub>)/(1 + k), k = R<sub>L</sub> f<sub>PWM</sub> C<sub>m</sub> ≈ 0.08. D1 is the charge pump's return path, not ESD protection. ESD (final build): no TVS on the housing (it swings ±10–15 V and a TVS would load the divider); C<sub>m</sub> ≥ 2 kV and R<sub>m</sub> are the barrier, a ≤ 15 pF ≈ 6 V bidirectional ESD diode at node P; optional 10 MΩ housing → GND bleeder. **Demo prototype: built without R<sub>m</sub> and without the ESD parts (user, 2026-12-08); R<sub>m</sub> fitted 2026-12-08 after the output turned out to depend on the motor current without it (LOG.md, v4).** Both are for a real implementation (HARDWARE.md, "Housing touch front end"; FEATURES.md, Hardware) |
| MCU input | PA4 = ADC1_IN4, morpho CN7-32 (on the IHM16M1 only R39, not fitted: free). Regular conversion via `aux-adc-channels` (second entry after the pot) and `power_stage_stm32_read_aux()`, which injected conversions pre-empt: the current sampling keeps its timing. No change to the driver |
| Normalisation | Invert the front end to the divider ratio r = ΔV<sub>h</sub>/V<sub>bus</sub>, with ΔV<sub>h</sub> = V<sub>out</sub>(1 + k)/k + 2V<sub>f</sub> and V<sub>bus</sub> from `motor_status`. r ≈ 0.86 released (bench, probe included); a touch lowers it by ≈ 10 % (light) to 19 % (firm). Independent of V<sub>bus</sub> and f<sub>PWM</sub> |
| Gate | Evaluate only while the bridge switches (RUN, or STOP with excitation running). In STOP with the bridge off there are no edges: the baseline freezes and no event is possible |
| Detector | Plain C (`samples/motor_demo/src/touch.c`, no Zephyr), stepped every loop period (≈ 1.2–1.3 ms on the bench): moving mean of r over 20 ms (one mains period; the sample count follows the mean step). **The released level is not constant** (LOG.md, v4, "Detector v2"): without R<sub>m</sub> it moved by 1.5–3 % with the rotor angle and the application and rose by 8 % at 0.8 A; with R<sub>m</sub> it stays within 0.3 %, but a hand near the housing still shifts it. So a touch is a dip against a local reference: the reference follows the mean within 0.15 s and stays while touched; touch at −1.25 %, release at −0.6 % or once 60 % of the dip is recovered; a touch longer than 230 ms becomes the reference (grab, level change). A touch of 20–180 ms is a tap; the first tap must start after 500 ms without a touch (300 ms after a double tap); the second, starting ≤ 190 ms after the first ended, reports **when it is released** (the latency target; waiting for a third tap would break it). Three or more taps are one event. Nothing is evaluated at \|i<sub>q</sub>\| ≥ 0.25 A (a hand forces the rotor), and a first tap needs the quiet time again afterwards. 100 ms settling after the bridge starts. Tuned on two recordings of one person with R<sub>m</sub> fitted (2026-12-08) |
| Action (user, 2026-12-05) | A double tap switches to the next application, like B1. It replaces the triple twist, which is removed with its code (T4.1); B1 stays. Knock detection was removed already (LOG.md, "Experiment: motor housing as a touch button") |
| Simulation | No housing model in the plant. native_sim gets the touch input from the application layer: shell `demo touch <permille>` sets the simulated drop of r (like `demo pot`). Detector tests replay recorded bench traces (CSV in the test, as for the twist) |
| Prototype hardware | Built on the devkit without changes to either board: a small perfboard (or dead-bug) with the front end, two Dupont leads to the IHM16M1's stacking pins CN7-32 (PA4) and a GND pin, a ring lug under a stator mounting screw. See T1.1 |

## IP / patents (checked 2026-12-05)

Not legal advice: a patent attorney's FTO is needed before a product release. Nine web searches (USPTO full text,
Google Patents pages), not a full search; claims read from search summaries, not verbatim.

| Patent / prior art | Claims (essence) | Status | Rule for this project |
|---|---|---|---|
| US5730165A (Philipp, charge-transfer "QT" sensing), US6466036B1 (charge-transfer measurement circuit) | Charge an electrode, transfer the charge to a summing capacitor, measure it | Filed 1995 / 1998: expired | Free; prior art for transferring the electrode's charge into an integrating capacitor |
| US5650597 (capacitive touch sensor) | Synchronous rectifier re-timed to the excitation signal | Filed ≈ 1995: expired | Prior art for demodulating in step with the excitation |
| Diode-pump frequency/capacitance meters (textbook, 1960s) | Diode pair + integrating capacitor: average current = C·ΔV·f | Literature | Prior art for the front end |
| US10146363 (charge pump synchronised to a touch drive signal) | A **supply-boosting** charge pump enabled in step with the touch panel's AC drive | Active | Not our technique: our diode pair is a passive rectifier of the sense signal, no supply boost. Keep it passive (no switched pump synchronised to the PWM) |
| US10587213 (Fanuc, filed 2018), US10401415 | Leakage current of an inverter-driven motor, estimated from the DC-link and AC input voltages (US10587213, per database summary); determine and report an inverter with a large leakage current | Active | Different method and purpose (insulation / fault reporting from supply voltages). Neither B nor the CT fallback estimates leakage from supply voltages or reports a fault |
| Summation (residual-current) transformers: EP1092160B1, EP1201015A1 (HF fault currents up to ≈ 20 kHz), DE3438818C2 / US4598331A | A core around all conductors senses the difference current | Expired | Prior art for the CT fallback: a core around the three motor leads that senses i<sub>a</sub> + i<sub>b</sub> + i<sub>c</sub> |
| US6593751B2 (International Rectifier, filed 2001) | A small current transformer senses the common-mode leakage current of an inverter-driven motor (in the ground wire, or on the DC link) to detect insulation degradation | Filed 2001: expired by term (≈ 2021; legal status not confirmed) | Prior art for sensing the motor's common-mode current with a CT, the core of the CT fallback |
| US11841403B2, US12523232B2 (Scott Fetzer, 2021–2026) | Polarity-independent leakage-current detector with a CT for (single-phase) motors, alerts on advance / imminent motor failure | Active | Different application (failure warning, line/neutral CT). Rule for the CT fallback: no motor-failure warning or alarm from the CT signal, use it only as a touch input |
| US10213923 (Carbon Robotics, robotic arm object avoidance) | Electrodes on a robot arm; contact is told from proximity by the **rate of change** of the measured capacitance | Active | Our detector compares the level with a slow baseline (threshold, hysteresis, durations). **Do not classify contact vs proximity by the rate of change of capacitance** |
| Touch panels avoiding common-mode edges (e.g. US9927925 timing-controlled touch sensor) | Sense between the display's common-voltage edges | Active (various) | Opposite idea (the edges are interference there); we use the edges as excitation on a motor housing. No match for "touch on a motor housing, excited by the inverter's common mode" found |

Rule: if the design moves away from the passive tap + diode pump (synchronous switching demodulation, own
excitation, a current transformer), search again first and record the result here. The four-wire core (T6) is the
residual-current arrangement of the summation-transformer row (a core around all conductors, the return included);
it was not searched again as a touch input: do that before building it.

## Not chosen (recorded so they are not re-evaluated from scratch)

- **Triple twist and double knock as gestures** (LOG.md, "Experiment: motor housing as a touch button", knock and
  triple-twist entries): the knock is hidden in the position loop's i<sub>q</sub> activity; the twist works (9 of 10
  from rest) but needed ever stricter rules against snap-back false triggers and occupies the rotor as an input.
  Replaced by the housing touch (user, 2026-12-05).

- **Shunt sum i0 sampled after a probe edge** (feature/touch, LOG.md "Experiment: motor housing as a touch
  button"): the touch is ≈ 1.6 ADC counts in the ±3 A range, the sum depends on the phase currents (≈ −0.25 mA per
  mA through the dead time), so taps that push the rotor hide the touch; needs probe periods and ISR time.
- **Circuit A, hand on a pad** (through-body, mutual capacitance): zero baseline and the best accuracy, but needs the
  second hand on a pad. Earthing the board (needed by B) also makes A leak through the feet.
- **Sensor in the GND–PE bond**: the charger's Y-capacitor and the USB/PC are parallel earth paths that conduct from
  0 V; a diode rectifier needs ≈ 0.3 V, so they take almost all of the touch current; also carries the PSU's and
  PC's own common-mode noise.
- **Rectifier straight from the housing to GND**: pins the housing near 0 V, a touch barely changes the current.
- **Fourth shunt between the three shunts and GND**: by Kirchhoff it carries exactly the sum of the three shunt
  currents, i.e. the old i0. During the zero vector V0 (all low sides on) the motor currents cancel in it and only
  common-mode current remains, but in every active vector it carries the DC-link current (up to ≈ 1.4 A), and the
  rising-edge common-mode charge never passes it (it comes from V<sub>bus</sub> through the high sides). The touch
  is ≈ 3 nC per period against ≈ 10 µC of DC-link charge, and the same transistor edges create both, a few ns of
  switching jitter × 1 A is already larger than the touch: no timing or matched filter separates them. A
  high-gain amplifier on it saturates in the active vectors and does not recover within the ≈ 2 µs window.
- **Synchronous sampling of the housing voltage** with an extra ADC trigger: the injected sequence is full (4 ranks)
  and the ISR is at ≈ 80 %; the diode pump averages every edge without timing.
- **Own excitation** (a timer pin driving the housing, lock-in at its frequency): independent of V<sub>bus</sub> and
  duty, but has to compete with 20 V edges through 450 pF; not needed for a button.
- **Higher gain on the three shunt amplifiers** (to revive the shunt sum): the drive is limited to 1.4 A, but the
  range must hold the current limit plus HF-injection ripple and transients, so at most ≈ 2× (±1.55 A,
  ≈ 0.8 mA per count, three resistor reworks on the IHM16M1). Earthed touch without the second hand is estimated
  at ≈ 1.3 mA (firm) / 0.6 mA (light) at the probe sample: 0.8–1.6 counts. Gain does not fix what made the method
  fail: the dependence on the phase currents through the dead time, three channels' gain/offset mismatch and their
  ≈ 1 µs sampling skew (with 9 mA/µs HF-injection slope ≈ 9 mA), and the need for probe periods.
- **Four wires through one core: the only valid alternative to B** (user, 2026-12-08; LOG.md, v4, "Loaded housing:
  four wires through one core"; FEATURES.md, Hardware; T6). For a housing whose common-mode voltage must come down:
  load the housing with a capacitor to GND through a return wire, and pass the three motor leads and that wire
  through one core. The load current cancels in the core, the touch current returns outside it. Not chosen for the
  demo because B works and needs no core and no amplifier. Estimates only, nothing built.
- **Not ideal: loading the housing and reading at the housing** (resistor or capacitor to GND with an op amp, an
  op amp holding the housing at virtual ground): housing voltage and touch signal fall together, because the touch
  is in parallel with the load (LOG.md, v4, "Grounding the housing").
- **Not ideal (superseded by the four-wire core above): current transformer around the three motor leads** (was the fallback if a wire to the housing is not possible): the
  phase currents cancel magnetically, only i<sub>a</sub> + i<sub>b</sub> + i<sub>c</sub> (the common-mode current
  out of the windings into the housing) remains, at every edge, whatever the return path. Ferrite toroid, the three
  leads as one primary turn, ≈ 20 turns secondary straight into the same diode pump (R<sub>L</sub> ≈ 220 kΩ for
  ≈ 1.2 V). Estimate: ≈ 1.1 nC per V<sub>bus</sub> swing released, 2–3 nC touched (C<sub>s</sub> ≈ 50 pF assumed),
  a larger relative change than B, but C<sub>s</sub> and the AS5600 board's coupling set the baseline. Not chosen
  because B needs no core in the motor leads; T6 if ever needed. Patent check done (2026-12-05, IP table): usable,
  prior art expired; rules: no leakage/fault reporting, no rate-of-change contact classification. Cost: prototype
  a clip-on EMI ferrite over the motor cable with 10–20 turns of thin wire (≈ €1–3); product ≈ €0.5–2 (toroid or
  ready-made current-sense transformer plus winding/assembly) against ≈ €0.2 for B. Bench only: the AS5600 board's
  ≈ 150 pF from the windings to GND adds ≈ 3.6 nC per edge to the CT's baseline.

## Milestones

### T0 Plan
- [x] T0.1 This plan; LOG.md section v4 (bench feasibility: housing swing, body capacitance, earth via the charger);
  IP check (table above). User decisions 2026-12-05: circuit B; a double tap switches the application and replaces
  the triple twist

### T1 Prototype front end on the devkit
- [x] T1.1 Done 2026-12-08 (user): built without R<sub>m</sub>, V<sub>out</sub> → PA4. Photo and wiring still to add. Original task: Build: perfboard 2 × 3 cm or dead-bug on a pin header. Parts on hand are fine for the prototype: C<sub>m</sub>
  47 pF C0G ≥ 250 V; R<sub>m</sub> 22 kΩ; BAT54S on a SOT-23 adapter, or two through-hole Schottky diodes (BAT85,
  BAT43; 1N4148 also works with 2V<sub>f</sub> ≈ 1.2 V); R<sub>L</sub> 47 kΩ; C<sub>L</sub> 47 nF; 1 kΩ. Housing:
  ring lug under a stator mounting screw (check the FIT1036 mount), a short wire routed away from the phase leads.
  Two Dupont leads: V<sub>out</sub> → CN7-32 (PA4) and GND → CN7-20 on the IHM16M1's stacking pins. ⚠ Check before
  connecting: PA4 is free on MB2213 (UM3615 solder bridges; Arduino A2) and CN7-32 has no other load. Photo and
  wiring in HARDWARE.md
- [x] T1.2 Done as far as needed (2026-12-11, user: node P, ripple and the housing swing skipped). 2026-12-08 (LOG.md, v4): V<sub>out</sub> 1.56–1.62 V released on the scope, 1.65 V at the ADC; light −8.4 %, firm −19 %; node P, ripple and the housing swing with a trustworthy probe still open. Original task: Scope with the drive holding at 24 V: node P (−0.3 … ≈ 1.8 V clamp), V<sub>out</sub> released / light /
  firm against the prediction (1.48 / 1.33 / 1.15 V), ripple (≈ 18 mV expected), settling after the steps. Then
  the same with C<sub>m</sub> fitted but the scope probe removed from the housing (the probe's ≈ 15 pF was part of
  the first measurement)
- [-] T1.3 Skipped (user, 2026-12-11); only the charger case is tested. Earth cases: charger plugged in, laptop on battery, explicit 4.7 nF to PE. Hum amplitude on V<sub>out</sub>
  and touch size each; decide whether the 4.7 nF goes into the documented setup

### T2 Read path and recordings
- [x] T2.1 Done 2026-12-08: `demo touch` (state, step time), `demo touch log <s>` (20 ms records with the raw count of every step; speed and i<sub>q</sub> as block means, the UART cannot carry more), `scripts/touch_log.py`. Read + detector 27 µs wall minimum (one PWM interrupt inside), `ps timing` not in this sample: T4.2. Original task: motor_demo overlay: `aux-adc-channels = <10 4>`, PA4 pinctrl; read every 1 ms next to the pot; time
  cost of the second regular conversion in the loop. Shell `demo touch log <s>`: V<sub>out</sub>, V<sub>bus</sub>,
  r, state, speed, i<sub>q</sub> per 1 ms (like `demo log`); `ps timing` unchanged
- [x] T2.2 Done 2026-12-11 (the T4.2 recordings cover all five applications and spinning; stator, 12 / 30 V and battery skipped by the user). Recorded again with R<sub>m</sub> fitted 2026-12-08 (142 s of play, 122 s with 65 valid double taps; these are the traces in `tests/touch` now). Second and third recording 2026-12-08, all five applications switched with the button: 163 s of play without a double tap, 81 s with 38 valid double taps (`trace_play.h`, `trace_valid.h`). First recording 2026-12-08 (zero-friction demo, 24 V, charger: double taps, grab, hover, hand turning; `tests/touch/src/trace_taps1.h`). Still to record: the other applications, spinning, taps on the stator, app switches, pot sweeps, 12 / 30 V, battery. Original task: Recordings for the detector (CSV, with a known sequence): released, hover, light and firm taps and
  double taps on rotor and stator, long grab, hand turning, triple twist, spinning 30–300 rpm, app switches with
  sounds, pot sweeps, 12 / 24 / 30 V, charger and battery. Check r against V<sub>bus</sub> and duty (at high
  modulation one leg's up and down edges come within ≈ 2.5 µs, close to R<sub>m</sub>C<sub>m</sub>)

### T3 Detector (plain C, host-tested)
- [x] T3.1 Detector v2 (local reference, current gate) 2026-12-08; with R<sub>m</sub> fitted, −1.25 % / −0.6 % and gap ≤ 190 ms: 65 of 65 valid double taps, no false event in 142 s of play (without R<sub>m</sub>, −2.5 %: 38 of 38 and 44 of 45, none in 163 s). Code done 2026-12-08 with thresholds from the first bench numbers; T2.2 confirms them. Original task: `src/touch.c` / `touch.h`: normalisation to r, gate, 20 ms blocks, baseline, hysteresis, double-tap
  rules; non-finite inputs (NaN V<sub>bus</sub> or reading) → no event, baseline untouched. Thresholds from T2.2
- [x] T3.2 Recorded traces replayed in `tests/touch` (14 cases, two traces with R<sub>m</sub>). `tests/touch` (10 synthetic cases, native_sim and ASan/UBSan) and the sample self-check done; recorded traces after T2.2. Original task: Host tests in the sample's native_sim self-check and/or a ztest suite: synthetic traces (steps, taps of
  each length, hum, drift, gate off) and the recorded T2.2 traces replayed: all double taps found, no false event;
  offline replay equals the C code (as for the twist)

### T4 Integration and acceptance
- [x] T4.1 Done: code, sample.yaml, README.rst and the guide text 2026-12-08; `doc/motor_demo.pdf` regenerated 2026-12-11. Original task: motor_demo: remove the triple twist (`src/twist.c` / `twist.h`, its hooks and self-check in `main.c`,
  `CMakeLists.txt`, `sample.yaml`, README.rst, the guide); `demo log` stays as a diagnostic. The double-tap action
  (decision row), its sound, `demo touch <permille>` on native_sim, the
  guide PDF (`scripts/gen_demo_pdf.py`), README.rst of the sample; sample.yaml self-check
- [x] T4.2 Done 2026-12-11 with the rows below; latency (not measured), 12 / 30 V and earth skipped by the user. Budget row passed 2026-12-11 (LOG.md, v4, "T4.2 preparation"): ISR 20.5–21.8 µs, 75–79 %, late 0, as v3; ADC read 4.7 µs + detector 5.2 µs ≤ 10 µs (`ps timing`, `demo touch`, `demo touch cost` in motor_demo). Double-tap row 2026-12-11 (LOG.md, v4, "T4.2 double taps in all five applications"): 16/17, 17/18, 20/20, 9/9, 19/20, no false event; rotor only (the stator is not accessible on this bench); misses accepted by the user (a tap held > 180 ms, a pair inside a position move, a pair < 0.5 s after a turn of the rotor). False-event row 2026-12-11: speed 164 s and position 91 s of hover, grab, hand turning, fast swings and pot sweeps, no event (with the 142 s play recording of 2026-12-08 in all five applications); the user closed it without the other three. Open: latency (estimated ≤ 30 ms, not measured), 12 / 30 V and earth rows; the 87 % peak during an application switch (not the touch). Original task: Bench acceptance runs (table above), `ps timing`, results in LOG.md

### T5 Docs
- [x] T5.1 Done 2026-12-11: DESIGN.md has the v4 goal, decisions and IP rows; photo and earth/ESD numbers dropped with T1.2/T1.3. Earlier, 2026-12-11: THEORY.md section + `img/housing-touch.svg` (README's signpost links there, as CLAUDE.md wants the README short), HARDWARE.md drawing with R<sub>m</sub>, BRINGUP stage 17, FEATURES (A, own excitation; the CT fallback was there), CHANGELOG. Left: DESIGN.md and the IP table when v4 is done (after T4.2); HARDWARE photo and the earth/ESD numbers after T1.2/T1.3. Original task: HARDWARE.md (add-on circuit, values, wiring, earth requirement, ESD for a demo build), BRINGUP stage
  (scope checks of T1.2), README (the housing as a touch electrode: divider, common-mode excitation, diode pump;
  one diagram), DESIGN.md gets the v4 decisions and IP table, FEATURES (A, CT fallback, own excitation), CHANGELOG

### T6 Alternative, only if the housing voltage must come down: four wires through one core
- [-] T6.1 Dropped (user, 2026-12-11: no alternative solutions, the present circuit works). (patent check done, IP table) Core: a small high-µ MnZn toroid is the cheapest right choice in volume
  (≈ €0.05–0.3); a clip-on NiZn EMI ferrite works for the prototype with ≥ 20 turns (lower µ: more magnetising
  loss); option without hand winding: a multi-line common-mode choke with one winding used as a 1:1 sense winding
  (needs ≥ 1.5 A windings). Loaded by the diode pump the CT does not limit the common-mode current (≈ 60 mV reflected
  into the leads). Ferrite or toroid around the three motor leads **and the housing's return wire** (user,
  2026-12-08; the three-lead version is not ideal, "Not chosen"), the housing loaded with C0G 1 nF, then 4.7 nF,
  to GND at the board end of that wire; ≈ 20-turn secondary into an amplifier (≈ 4–13 pC per V<sub>bus</sub> swing
  on the secondary for a tap, too little for the diode pump). Measure: housing swing, residue with the housing
  released (cancellation, against the wire's position in the core), tap and grip, hover; compare with B

## Verification

As in [DESIGN.md](DESIGN.md#verification) (twister on native_sim, native_sim/native/64 with ASan + UBSan,
nucleo_c542rc builds; `scripts/lint.sh`), plus on target: the acceptance table above and the ISR budget.
