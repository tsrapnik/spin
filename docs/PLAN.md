                    # Winding resistance and temperature — plan (v5)

Status legend: `[ ]` todo · `[~]` in progress · `[x]` done · `[!]` blocked/needs decision.

Living documents: this plan (current phase), [DESIGN.md](DESIGN.md) (binding decisions of v1–v4, v6 and v7, module layout,
power-stage contract), [LOG.md](LOG.md) (engineering log: append findings after every step, section v5),
[FEATURES.md](FEATURES.md) (backlog), [HARDWARE.md](HARDWARE.md), [BRINGUP.md](BRINGUP.md). Anything not needed
for the v5 goal goes to FEATURES.md. When v5 is done, its decisions move into DESIGN.md and this file is
replaced by the next plan.

Reviewed with the user 2026-12-11. v4 (housing touch) is done (DESIGN.md, "v4"). Rebased on main after v6 (fixed-point core) and v7 (split-rate cycle), 2026-12-24.

## Goal (v5 done =)

The drive knows its **phase resistance while it runs**, and from it the **average winding temperature**:

1. R̂ is estimated whenever the operating point carries information (current flowing), in every state the demo uses:
   holding under load, slow moves under HFI, spinning on the back-EMF observer. No stop, no dedicated test cycle.
2. Between estimates a thermal model carries T̂_w. When no estimate is possible, little current flows, so little
   copper loss: exactly where the model is most accurate.
3. `motor_status` reports R̂, T̂_w (and ψ̂ as a by-product); an optional over-temperature limit derates the current.
4. R̂ feeds the observer and the current PI **only if** W2.2 shows a measurable gain (see "Sensorless benefit").

Background: FEATURES.md, "Winding temperature from resistance", "Thermal state estimator", and the identification
item ("R not from the HF signal").

Acceptance (24 V, FIT1036 + IHM16M1; reference: soaked ambient during development, climate chamber at the end, see "Reference temperature"):

| Test | Target (user, 2026-12-11) |
|---|---|
| R accuracy, soaked | At each chamber step (e.g. 10 / 25 / 40 / 55 °C; motor alone, then with the board): T̂_w from R̂ within ±4 K (≈ ±1.5 % R) of the soak temperature in the first seconds of a run, holding under load and at 100 / 300 rpm under load |
| Temperature track | Self-heating run from a soaked start (load, ≥ +30 K) and cool-down: T̂_w follows R̂ within ±5 K between estimates; steady state consistent with the chamber-calibrated R(T) |
| Coverage | An estimate at least every 2 s whenever \|i\| ≥ 0.3 A; T̂_w continuous |
| Cost to the drive | No added excitation in the default configuration: no extra loss, no new tone, position-hold error unchanged (v3 numbers) |
| Sensorless benefit | Measured, not promised: hot motor (+40 K), R̂ on vs. fixed R, in the cases listed under "Sensorless benefit" |
| Budget | ISR unchanged (`ps timing` within noise, < 80 %); estimator and thermal model in the 1 ms thread |
| Sim | ztests on native_sim and native_sim/native/64 (ASan/UBSan): plant with R(T), dead time, bridge; R̂ converges; non-finite policy |

## Physics (numbers for this motor)

R_total = 2.53 Ω per phase = 1.93 Ω winding + ≈ 0.6 Ω bridge (STSPIN830 R_DS(on) + 0.33 Ω shunt; LOG.md, M5.2 dead
time). Copper: +0.393 %/K, so 1 K = 0.30 % of R_total ≈ 7.6 mΩ. Dead-time error ≈ 40 mV per loaded leg at 20 kHz
(M5.2, measured at 12.1 V), sign-dependent; against R·i = 1.27 V at 0.5 A that alone is 3 % ≈ 10 K. It is
V_bus·t_d/T_s with t_d ≈ 160 ns, so at 24 V and 36 kHz ≈ 138 mV per leg, or 184 mV along the current vector: 15 % of R·i at
0.5 A ≈ 48 K uncompensated (W2.1; calculated, bench check in W1.2). Current LSB
≈ 1.6 mA. Copper loss P = 1.5·R·|i|² (amplitude-invariant): 0.15 W at 0.2 A, 0.95 W at 0.5 A, 3.8 W at 1 A.

## Decisions

The v1–v4, v6 and v7 decisions in [DESIGN.md](DESIGN.md) stay binding.

| Topic | Decision |
|---|---|
| Role of the HF injection (Q1, 2026-12-11) | **Not the R sensor.** In a half period (27.8 µs at 36 kHz) Δi = (V_h − R·ī)·T/L: R enters as a T/τ ≈ 0.1–0.15 curvature of the triangle, while 1 K is a 0.3 % change of R, so ≈ 0.04 % of the HF signal. ωL_d ≈ 53 Ω against 2.5 Ω. The in-phase HF component is not the copper DC resistance: eddy currents in the magnets and the rotor ring already show at 10 kHz (LOG.md, Z1.2), and the dead time eats V_h whenever the ripple crosses zero. **Its real role:** an angle that does not depend on R, so the fundamental voltage balance can be solved for R at standstill and low speed |
| Estimator principle (Q2, 2026-12-11) | **Passive regression on the fundamental voltage balance**, low-passed (≤ 10 Hz, steady state only), in the estimated dq frame: v̄_d = R·ī_d − ωL_q·ī_q + u_dt,d; v̄_q = R·ī_q + ωL_d·ī_d + ωψ + u_dt,q (u_dt: dead-time/bridge drop after compensation). Under HFI (w = 1, angle independent of R): both axes, R = projection of (v̄ − jωLī − jωψ − u_dt) on ī. On the EMF observer (PLL forces ê_d = 0): only the q equation, ê_q = ωψ + ΔR·i_q; R and ψ by recursive least squares over the (ω, i_q) points the application visits, with forgetting and a covariance/excitation gate; frozen when the gate is closed. ψ̂ (magnet temperature) comes free. **No injected excitation by default**; a one-sign i_d excitation stays an option only if W4.3 shows gaps in coverage |
| Sensorless benefit (Q3, 2026-12-11) | Expected to be **modest** on this motor; the main payoff is temperature. With i_d = 0 on the EMF observer ΔR·i_q lies along q with ωψ: no steady-state angle error, only a speed error ΔR·i_q/ψ. Cases where R does matter, to be quantified in W2.2 before wiring R̂ into the control: (1) the HFI schedule uses min(\|ω̂_f\|, \|ê\|/ψ): a hot motor holding 1 A (ΔR ≈ 0.3 Ω at +40 K) shows \|ê\| ≈ 0.3 V, i.e. ≈ 31 rad/s el (≈ 27 rpm mech) of false speed, which can push the blend towards an absent EMF; (2) any i_d ≠ 0 (POLARITY, a future −i_d) turns ΔR·i_d into an EMF angle error; (3) the I/f handover of non-HFI motors (ΔR·i_d reads as EMF, THEORY.md); (4) the observer's current prediction and the current-PI Ki: negligible |
| Dead-time / bridge voltage error (user, 2026-12-11: part of v5) | Required: without it the targets are out of reach (3 % at 0.5 A). Per-leg compensation from the leg current (smooth around zero, width set by the HF ripple, which makes the dead time look like extra resistance at small currents), characteristic measured in W1.2; this also fixes the observer's 5th/7th error (LOG.md). Phase voltages through the IHM16M1 BEMF dividers (PC0/PC3/PC5) stay a backup: the injected sequence is full and the dividers are meant for 6-step |
| Where the compensation acts (user, 2026-12-24) | **Estimate only**: the bridge model corrects the voltage the R estimator sees, in the 1 ms thread; the duties, the observer and the ISR stay as they are (meets "ISR unchanged" and "Cost to the drive"). So the observer's 5th/7th error stays (FEATURES.md). Duty feedforward and an observer-input correction in the ISR were the alternatives |
| Cores (user, 2026-12-24) | **Float first**, then a port to the fixed core before W4.2 (W3.5), shared test bodies through the adapter header |
| Fixed-core number format (user, 2026-12-24) | **int64 in the thread** for the bridge model, R estimator and thermal model: states and sums in int64 with a fixed binary point per quantity (Q32.32-like), variances in int64 with their own shifts, temperatures in milli-K. They run only in the thread (2 PWM periods per ms), so the v6 "no Q32.32" rule (a per-cycle cost argument) stays for the per-cycle path only. Alternatives: Q3.28 states with hand-scaled int32 variances (cheaper, resolution risk when a variance collapses); deferring the port |
| W4.2 wiring (user, 2026-12-25) | **ISR**: a pair of consecutive periods (duties, three samples, angles, use, vbus) once per thread step, the rest in the thread (alternative: every period into a ring). As built: a request/answer record in the controller (`struct foc_rec`), no double buffer needed; the split cycle fills it from its window in the slow step. **T_pcb**: a DT constant (`board-temperature-millicelsius`) until W1.2 wires the NTC. **Derating**: optional DT limit, the current limit ramps linearly to 0 over a band below it; the factor in `motor_status.derate`. **Both cores** at once |
| Bridge share (user, 2026-12-11) | ≈ 24 % of R is bridge, with its own tempco (R_DS(on) +0.4…0.7 %/K, shunt ≈ 0). R_br(T_pcb) from the IHM16M1 PCB NTC (PC4, ADC1_IN2, needs the `in2` pin remap; shared with user-USB VBUS detection: check), characteristic from W1.2 |
| Calibration | One point per unit: R_0 at T_0 = ambient after a long rest (power-up with T_pcb ≈ ambient), α_Cu = 0.393 %/K fixed and checked once in the chamber (W1C.1). Factory 4-wire value in DT as the alternative |
| Temperature output | Thermal model C·dT/dt = P − (T − T_amb)/R_th (P from R̂·\|i\|², plus speed-dependent iron/friction loss), updated by R̂ through a scalar Kalman filter; T_amb as a slow random walk. One node first; a second (stator iron / housing) only if W1.3 needs it. Motor thread |
| Use of R̂ in the control (user, 2026-12-15) | **Not used: R̂ is for the temperature only**, not for the angle (W2.2, LOG.md: no measurable gain with i_d = 0; W4.1 dropped). Revisit for field weakening (i_d ≠ 0) or a motor with I/f start. Original rule, if it ever comes back: only after W2.2 shows a gain: observer (a, b recomputed in the thread, swapped atomically) and current-PI Ki; rate-limited, clamped to [0.7, 1.6]·R_DT, never from a non-finite or ungated estimate. Check the R̂ → observer → angle → R̂ loop in the sim |
| Where the code lives | Plain C in `lib/foc` (compensation, estimator, thermal model; no Zephyr), wired in `subsys/motor` (status, DT, shell `motor temp`); plant gets R(T) with a thermal node, dead time per leg and a separate bridge resistance |
| Reference temperature (user, 2026-12-11) | **Soaked ambient, then a climate chamber.** No sensor inside the motor and the FIT1036 is not opened (outrunner: the magnets pull the bell onto the stator; very thin enamel wire; bearings may be glued; the AS5600 magnet would need re-centring and `enc map` again). Development: every test starts with the motor off long enough to sit at room temperature (thermometer next to/taped on the housing), so T_w = T_amb at the start. Acceptance: climate chamber, soak → test → raise the temperature → repeat. Rules: (1) **self-heating** starts with the first current (rough guess: 1–4 K in 30 s at 0.5 A): score R̂ over the first seconds of each run, keep runs short (≤ 0.5 A, ≤ 30 s), log the time; (2) motor alone in the chamber first (R_0, α of the copper, no bridge tempco), then with the board inside (NTC bridge model, dead-time drift), board ≤ 60 °C, no condensation; (3) soak 1–2 h per step, or until two short runs 10 min apart agree; probe on the housing, not only the chamber air; (4) once R̂ is validated at uniform temperatures it is the reference for self-heating runs (thermal model C, R_th, behaviour between estimates). Bonus: ψ̂ against chamber temperature → magnet tempco |
| IP | **Check before designing** (as in v4): online stator-resistance / winding-temperature estimation of PMSMs (d-axis DC/AC injection, MRAS/RLS/EKF on the voltage equation, R_DS(on) compensation with a board NTC) is a crowded field (automotive, compressors). Record claims and rules in an IP table here: done, see "IP / patents" |

## Not chosen (recorded so they are not re-evaluated from scratch)

- **R from the HF injection response**: see the decision row (Q1). The HF response stays the inductance/angle sensor.
- **Constant or periodic i_d excitation by default**: costs loss and shifts the HF saliency axis and polarity margin
  (L_d depends on i_d, LOG.md, Z1.2); the passive estimator covers the loaded states, the thermal model the rest.
  Option, not default.
- **Opening the motor for an embedded sensor**: see "Reference temperature".
- **Stop, disconnect, 4-wire with an external supply**: manual, breaks the run, and the motor cools while you
  rewire (user, 2026-12-11).
- **In-place reference** (Kelvin sense leads on the phase pads, RC-filtered DMM on V_ab while holding): works without
  stopping, but needs leads on the motor and only covers standstill. Replaced by soak + climate chamber (user,
  2026-12-11); keep it in mind if the chamber results need a dynamic cross-check.

## IP / patents (W0.2, 2026-12-11)

Web searches (Google Patents, vendor and paper hits), not a full search and not legal advice; claims paraphrased
from Google Patents pages by a fetch agent (for most, the claim section came from the page summary, not verbatim);
dates and status are the page's own estimates. The v1–v4 rules ([DESIGN.md](DESIGN.md#ip--patents)) stay binding.

Summary: the passive regression on the fundamental voltage balance with the sensorless angle, per-leg dead-time
compensation from the leg current, and a one-node thermal model updated by the resistance-derived temperature are
covered by expired prior art (Daikin, Denso, Square D below) and textbooks. The active patents found claim an
**injection** (TI, GM, ABB, ebm-papst), an **encoder angle with joint L_d/L_q identification** (Zhejiang), a
**dead-time compensation from the motor angle** (NSK), a **speed-gated thermal impedance to the coolant** (GM),
or a **flux parameter from the winding temperature** (Konica Minolta). The rules below keep away from each.

| Patent / prior art | Claims (essence) | Status | Rule for this project |
|---|---|---|---|
| US7265954B2 (Daikin, priority 2003) | Coil resistance from the duty difference and current difference at several duties, at a constant electrical angle; inverter transistor/diode drop compensated; temperature from R | Expired (fees) | Prior art for R from the voltage balance at standstill with bridge-drop compensation |
| US5903128A (Denso, 1996) | Sensorless PMSM; phase-current direction at the dead-time centres → phase-voltage estimate; pulse vectors at low voltage command | Expired | Prior art for dead-time compensation from the current sign |
| US7570074B2 (Square D, 2005) | Overload relay: online-adjusted hybrid thermal model of stator and rotor; Kalman filter with a resistance-derived temperature as the measurement; rotor resistance from terminal voltage and current | Expired (2026-08) | Prior art for thermal model + Kalman update from R̂ (W3.3) |
| US7952318B2 (Eaton, 2007) | Soft-starter delays one switch to inject a DC component; R_s from DC voltage and current | Expired (fees) | Not our method |
| US8519648B2 (GM, 2011) | Field weakening: d/q corrections from a phase-voltage error with rotor temperature, inverter drop and R loss | Lapsed (fees) | Not our method |
| US9413282B2 (TI, priority 2013-10-03) | Every independent claim: **inject a current** in a time-varying frame through the FOC, measure i and v, dq, low-pass, estimate R_s; further independent claims also feed R_s to the speed estimator or the current-PI gains | Active to ~2034 | **No injected current for R by default** (passive: the operating current only). The optional one-sign i_d excitation (Q2 decision) is close to this claim: if W4.3 asks for it, FTO first and record it here before designing |
| US8866428B2 = US20120306422A1 (GM, 2011-06-02) | **AC current injected into the d axis**, synchronised to the control frequency (d only, not q); DC current and applied voltage → R → temperature | Active to ~2031 | No AC d-axis injection for R. The HFI is the angle sensor, its response is not used for R (Q1) |
| US7969112B2 (ABB, 2007) | Adaptive observer with signal injection; the injected error drives a speed correction term; R_s adapted while that term is non-zero | Active to ~2029 | Not our method: R̂ from the low-passed voltage balance, no adaptation from an injection error |
| US11183959B2 (ebm-papst, 2019) | Induction machine: **HF voltage injected** by the i_d controller, Kalman filter with an HF model → HF resistance → winding temperature | Active to ~2040 | No R or temperature from the HF response (Q1, "Not chosen") |
| US12395106B2 (Zhejiang Univ., 2020) | RLS on the αβ voltage equations with the **angle and speed from a sensor**, R_s, L_d, L_q and ψ_f jointly, under MTPA | Active to ~2041 | R̂ uses the sensorless angle only (the AS5600 stays bench-only); the RLS estimates R and ψ on the q equation, **no joint L_d/L_q identification** |
| US11962258B2 (SKF, 2021) | Magnetic-bearing coil: adaptive filter / RLS (affine with bias) for coil resistance from terminal v and i, activation thresholds, last valid value held; T via Matthiessen's rule | Active to ~2042 | Different field (magnetic bearing coil, no rotor EMF). Our gate/freeze is generic; still: no affine bias term in the R regression (the dead-time comp is a separate, characterised model), and note it in the FTO |
| US8487575B2 (GM, 2009) | **Above a speed threshold**, winding temperature from a thermal impedance to the **coolant** (measured coolant temperature) and copper + core loss; a second independent claim adds torque derating | Active to ~2031 | Thermal model runs at every speed, **no speed gate**, T_amb is estimated (random walk), no coolant temperature input; derating limits the current magnitude |
| US11097772B2 (NSK, 2017) | Dead-time compensation **computed from the motor angle**, scaled by an inverter-voltage gain, a current-command gain and a temperature coefficient | Active to ~2038 | Dead-time compensation from the **measured leg current** (W3.1), never from the angle; the board NTC enters the bridge-resistance model, not an angle-derived compensation. W3.1 as built: the sign at each edge comes from the leg current rebuilt from the two samples and the switching pattern; the rotor angle only rotates L_d / L_q for the ripple shape |
| US9929686B2 (Konica Minolta, 2016) | Sensorless estimator's flux parameter corrected from the winding temperature and a **fixed winding-to-magnet temperature ratio** | Active to ~2037 | ψ̂ comes from the RLS (measured), **never derived from T̂_w**; if ψ̂ is ever fed to the observer, from the estimate itself |
| US9724997B2 (Ford, 2012) | i_d raised with temperature at given speed, torque and bus voltage | Active to ~2034 | Derating lowers the current limit only; no temperature-dependent i_d |
| Papers: d-axis −1 A injection (Energies 2018, 11(8):2033); RLS with VSI nonlinearity (IEEE 9889693); position-error compensation (IEEE 9709131) | Online R / temperature with injection or joint VSI identification | Literature | Prior art; nothing to avoid beyond the rules above |

Not searched: CN/JP families in depth (sales outside the US/EU), ST/TI application notes. Search again if the
estimator gains an injection, a joint VSI/R identification, or a speed-dependent thermal gate.

## Milestones

### W0 Plan and IP
- [x] W0.1 This plan, reviewed with the user 2026-12-11: HF injection not the R sensor, passive estimator, R̂ into
  the control only after W2.2, reference = soak + climate chamber, ±4 K, dead-time compensation and the PCB NTC in v5
- [x] W0.2 IP search; IP table and rules in this plan (2026-12-11, "IP / patents")

### W1 Bench reference (no disassembly)
- [ ] W1.1 Soaked-start procedure: room thermometer on the housing, minimum off time between runs (from W1.3), a
  test script (`motor` shell) with short runs: hold under load, 100 / 300 rpm under load, ≤ 0.5 A, ≤ 30 s, logging
  time, i, v, R̂, T_amb
- [ ] W1.2 Bridge: R_DS(on) + shunt per leg against the PCB NTC (warm the board, not the motor); the dead-time
  voltage per leg vs. current at 36 kHz with and without HF ripple (extends M5.2)
- [ ] W1.3 Self-heating and cooling time constants from R̂ (after W3.2): how much a run warms the winding, how long
  until it is back at ambient → run length and off time of W1.1

### W1C Climate chamber (acceptance, after W4.2)
- [ ] W1C.1 Motor alone in the chamber, board outside: steps e.g. 10 / 25 / 40 / 55 °C, soak, W1.1 runs at each →
  R_0, α, T̂_w error; ψ̂(T)
- [ ] W1C.2 Board inside as well (≤ 60 °C): NTC bridge model and dead-time drift
- [ ] W1C.3 Self-heating run with R̂ as the reference: thermal model C, R_th; T̂_w between estimates

### W2 Sim
- [x] W2.1 Plant: R(T) with a thermal node (copper loss in), dead time per leg (sign of the leg current, with
  ripple), bridge resistance separate from the winding (2026-12-14, LOG.md "W2.1 plant"; `test_inverter.c`)
- [x] W2.2 Hot motor, cold R in the controller: the four cases of "Sensorless benefit" as the baseline; decide
  whether R̂ goes into the control (W4.1). Measured 2026-12-14 (LOG.md "W2.2 hot motor"; `test_hot_motor.c`): no gain
  with i_d = 0; R̂ for the temperature only (user, 2026-12-15)

### W3 Estimator (plain C, host-tested)
- [~] W3.1 Dead-time / bridge-drop compensation per leg. Model done in the float core (2026-12-24, LOG.md "W3.1
  bridge model"; `lib/foc/bridge.c`, `tests/sim/src/test_bridge.c`): matches the switched plant within 2 mV per 2 ms
  block with i_dead = 20 mA, holding and at 100 / 300 rpm, with and without HF. Open: the bench values from W1.2 (t_d per
  leg, i_dead, R_DS(on) per side against T_pcb), and the period triple (i0, i1, duties) from the ISR (W3.2/W4.2)
- [~] W3.2 R estimator under HFI (both axes) and on the EMF observer (RLS for R, ψ on the q equation); steady-state
  and excitation gates, variance output. Float core done (2026-12-24, LOG.md "W3.2 R estimator"; `lib/foc/resist.c`,
  `tests/sim/src/test_resist.c`): ≤ 0.5 K in the sim, holding and at 100 / 300 rpm after a hold. Open: the self-heating
  track (with W3.3) and the period records from the ISR (W4.2)
- [~] W3.3 Thermal model + Kalman on (T̂_w, T̂_amb). Float core done (2026-12-24, LOG.md "W3.3 thermal model";
  `lib/foc/thermal.c`, `tests/sim/src/test_thermal.c`, `test_self_heat` in `test_resist.c`): fed by each
  block's own R measurement (`foc_resist.r_meas`); +30 K self-heating and cool-down within 0.4 K with the model
  right, ≤ 4.3 K with C or R_th 20 % off and an estimate only every 2 s. Open: C, R_th, the iron/friction loss
  from W1.3; the thermal model needs τ within ≈ 25 %
- [~] W3.4 `test_nonfinite.c` cases for every new API function (bridge model, R estimator, thermal model: done)
- [x] W3.5 Port of W3.1–W3.3 to the fixed core (2026-12-24, LOG.md "W3.5 fixed core"; `lib/foc_fixed/bridge.c`,
  `resist.c`, `thermal.c`; SI adapter `tests/sim/src/est.h`, so `test_bridge.c`, `test_resist.c`, `test_thermal.c`
  run on both cores; `test_extreme.c`): within 0.01 mV, 0.05 K and 0.06 K of the float core. Open: cycles per call on
  the target (with W4.2)

### W4 Integration
- [-] W4.1 Dropped (user, 2026-12-15): R̂ is used for the temperature only, not for the angle (W2.2: no gain with
  i_d = 0). Original task: if W2.2 says so, feed R̂ to observer and current PI (rate-limited, clamped); loop stability
  in the sim
- [~] W4.2 `motor_status` R̂ / ψ̂ / T̂_w, DT (α, bridge model, thermal constants, limit), shell `motor temp`,
  optional derating; motor_demo shows the temperature. Done in the sim (2026-12-25, LOG.md "W4.2 integration";
  `struct foc_rec`, `lib/foc*/temp.c`, `foc_seq_derate()`, `CONFIG_PMSM_MOTOR_TEMP`, `tests/sim/src/test_temp.c`,
  `tests/motor/src/test_temp.c`): both cores, per-cycle and split. Open: cycles per call and `ps timing` on the
  target, the dead-time model residual at 72 kHz PWM (+2 K at 300 rpm in the sim)
- [ ] W4.3 Acceptance (table above; chamber = W1C), `ps timing`, results in LOG.md

### W5 Docs
- [ ] W5.1 THEORY.md section (voltage balance, observability, dead time, thermal model, one diagram), API.md,
  INTEGRATION.md (calibration for an own motor), HARDWARE.md (chamber setup, NTC), BRINGUP stage, FEATURES.md
  cleanup, CHANGELOG; DESIGN.md gets the v5 decisions when done

## Verification

As in [DESIGN.md](DESIGN.md#verification) (twister on native_sim, native_sim/native/64 with ASan + UBSan,
nucleo_c542rc builds; `scripts/lint.sh`), plus on target: the acceptance table above and the ISR budget. Branch `v5-winding-resistance`, checked out in
`/workdir/spin` (the manifest repo) since the rebase on main (2026-12-24).
