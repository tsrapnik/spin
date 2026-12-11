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
(M5.2), sign-dependent, larger at 36 kHz; against R·i = 1.27 V at 0.5 A that alone is 3 % ≈ 10 K. Current LSB
≈ 1.6 mA. Copper loss P = 1.5·R·|i|² (amplitude-invariant): 0.15 W at 0.2 A, 0.95 W at 0.5 A, 3.8 W at 1 A.

## Decisions

The v1–v4, v6 and v7 decisions in [DESIGN.md](DESIGN.md) stay binding.

| Topic | Decision |
|---|---|
| Role of the HF injection (Q1, 2026-12-11) | **Not the R sensor.** In a half period (27.8 µs at 36 kHz) Δi = (V_h − R·ī)·T/L: R enters as a T/τ ≈ 0.1–0.15 curvature of the triangle, while 1 K is a 0.3 % change of R, so ≈ 0.04 % of the HF signal. ωL_d ≈ 53 Ω against 2.5 Ω. The in-phase HF component is not the copper DC resistance: eddy currents in the magnets and the rotor ring already show at 10 kHz (LOG.md, Z1.2), and the dead time eats V_h whenever the ripple crosses zero. **Its real role:** an angle that does not depend on R, so the fundamental voltage balance can be solved for R at standstill and low speed |
| Estimator principle (Q2, 2026-12-11) | **Passive regression on the fundamental voltage balance**, low-passed (≤ 10 Hz, steady state only), in the estimated dq frame: v̄_d = R·ī_d − ωL_q·ī_q + u_dt,d; v̄_q = R·ī_q + ωL_d·ī_d + ωψ + u_dt,q (u_dt: dead-time/bridge drop after compensation). Under HFI (w = 1, angle independent of R): both axes, R = projection of (v̄ − jωLī − jωψ − u_dt) on ī. On the EMF observer (PLL forces ê_d = 0): only the q equation, ê_q = ωψ + ΔR·i_q; R and ψ by recursive least squares over the (ω, i_q) points the application visits, with forgetting and a covariance/excitation gate; frozen when the gate is closed. ψ̂ (magnet temperature) comes free. **No injected excitation by default**; a one-sign i_d excitation stays an option only if W4.3 shows gaps in coverage |
| Sensorless benefit (Q3, 2026-12-11) | Expected to be **modest** on this motor; the main payoff is temperature. With i_d = 0 on the EMF observer ΔR·i_q lies along q with ωψ: no steady-state angle error, only a speed error ΔR·i_q/ψ. Cases where R does matter, to be quantified in W2.2 before wiring R̂ into the control: (1) the HFI schedule uses min(\|ω̂_f\|, \|ê\|/ψ): a hot motor holding 1 A (ΔR ≈ 0.3 Ω at +40 K) shows \|ê\| ≈ 0.3 V, i.e. ≈ 31 rad/s el (≈ 27 rpm mech) of false speed, which can push the blend towards an absent EMF; (2) any i_d ≠ 0 (POLARITY, a future −i_d) turns ΔR·i_d into an EMF angle error; (3) the I/f handover of non-HFI motors (ΔR·i_d reads as EMF, THEORY.md); (4) the observer's current prediction and the current-PI Ki: negligible |
| Dead-time / bridge voltage error (user, 2026-12-11: part of v5) | Required: without it the targets are out of reach (3 % at 0.5 A). Per-leg compensation from the leg current (smooth around zero, width set by the HF ripple, which makes the dead time look like extra resistance at small currents), characteristic measured in W1.2; this also fixes the observer's 5th/7th error (LOG.md). Phase voltages through the IHM16M1 BEMF dividers (PC0/PC3/PC5) stay a backup: the injected sequence is full and the dividers are meant for 6-step |
| Bridge share (user, 2026-12-11) | ≈ 24 % of R is bridge, with its own tempco (R_DS(on) +0.4…0.7 %/K, shunt ≈ 0). R_br(T_pcb) from the IHM16M1 PCB NTC (PC4, ADC1_IN2, needs the `in2` pin remap; shared with user-USB VBUS detection: check), characteristic from W1.2 |
| Calibration | One point per unit: R_0 at T_0 = ambient after a long rest (power-up with T_pcb ≈ ambient), α_Cu = 0.393 %/K fixed and checked once in the chamber (W1C.1). Factory 4-wire value in DT as the alternative |
| Temperature output | Thermal model C·dT/dt = P − (T − T_amb)/R_th (P from R̂·\|i\|², plus speed-dependent iron/friction loss), updated by R̂ through a scalar Kalman filter; T_amb as a slow random walk. One node first; a second (stator iron / housing) only if W1.3 needs it. Motor thread |
| Use of R̂ in the control | Only after W2.2 shows a gain: observer (a, b recomputed in the thread, swapped atomically) and current-PI Ki; rate-limited, clamped to [0.7, 1.6]·R_DT, never from a non-finite or ungated estimate. Check the R̂ → observer → angle → R̂ loop in the sim |
| Where the code lives | Plain C in `lib/foc` (compensation, estimator, thermal model; no Zephyr), wired in `subsys/motor` (status, DT, shell `motor temp`); plant gets R(T) with a thermal node, dead time per leg and a separate bridge resistance |
| Reference temperature (user, 2026-12-11) | **Soaked ambient, then a climate chamber.** No sensor inside the motor and the FIT1036 is not opened (outrunner: the magnets pull the bell onto the stator; very thin enamel wire; bearings may be glued; the AS5600 magnet would need re-centring and `enc map` again). Development: every test starts with the motor off long enough to sit at room temperature (thermometer next to/taped on the housing), so T_w = T_amb at the start. Acceptance: climate chamber, soak → test → raise the temperature → repeat. Rules: (1) **self-heating** starts with the first current (rough guess: 1–4 K in 30 s at 0.5 A): score R̂ over the first seconds of each run, keep runs short (≤ 0.5 A, ≤ 30 s), log the time; (2) motor alone in the chamber first (R_0, α of the copper, no bridge tempco), then with the board inside (NTC bridge model, dead-time drift), board ≤ 60 °C, no condensation; (3) soak 1–2 h per step, or until two short runs 10 min apart agree; probe on the housing, not only the chamber air; (4) once R̂ is validated at uniform temperatures it is the reference for self-heating runs (thermal model C, R_th, behaviour between estimates). Bonus: ψ̂ against chamber temperature → magnet tempco |
| IP | **Check before designing** (as in v4): online stator-resistance / winding-temperature estimation of PMSMs (d-axis DC/AC injection, MRAS/RLS/EKF on the voltage equation, R_DS(on) compensation with a board NTC) is a crowded field (automotive, compressors). Record claims and rules in an IP table here |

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

## Milestones

### W0 Plan and IP
- [x] W0.1 This plan, reviewed with the user 2026-12-11: HF injection not the R sensor, passive estimator, R̂ into
  the control only after W2.2, reference = soak + climate chamber, ±4 K, dead-time compensation and the PCB NTC in v5
- [ ] W0.2 IP search; IP table and rules in this plan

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
- [ ] W2.1 Plant: R(T) with a thermal node (copper loss in), dead time per leg (sign of the leg current, with
  ripple), bridge resistance separate from the winding
- [ ] W2.2 Hot motor, cold R in the controller: the four cases of "Sensorless benefit" as the baseline; decide
  whether R̂ goes into the control (W4.1)

### W3 Estimator (plain C, host-tested)
- [ ] W3.1 Dead-time / bridge-drop compensation per leg
- [ ] W3.2 R estimator under HFI (both axes) and on the EMF observer (RLS for R, ψ on the q equation); steady-state
  and excitation gates, variance output
- [ ] W3.3 Thermal model + scalar Kalman; T̂_w, T̂_amb
- [ ] W3.4 `test_nonfinite.c` cases for every new API function

### W4 Integration
- [ ] W4.1 If W2.2 says so: feed R̂ to observer and current PI (rate-limited, clamped); loop stability in the sim
- [ ] W4.2 `motor_status` R̂ / ψ̂ / T̂_w, DT (α, bridge model, thermal constants, limit), shell `motor temp`,
  optional derating; motor_demo shows the temperature
- [ ] W4.3 Acceptance (table above; chamber = W1C), `ps timing`, results in LOG.md

### W5 Docs
- [ ] W5.1 THEORY.md section (voltage balance, observability, dead time, thermal model, one diagram), API.md,
  INTEGRATION.md (calibration for an own motor), HARDWARE.md (chamber setup, NTC), BRINGUP stage, FEATURES.md
  cleanup, CHANGELOG; DESIGN.md gets the v5 decisions when done

## Verification

As in [DESIGN.md](DESIGN.md#verification) (twister on native_sim, native_sim/native/64 with ASan + UBSan,
nucleo_c542rc builds; `scripts/lint.sh`), plus on target: the acceptance table above and the ISR budget. Note: this
plan lives in the worktree `/workdir/spin-v5` (branch `v5-winding-resistance`); the west manifest points at
`/workdir/spin`, so builds of this branch need `-DZEPHYR_EXTRA_MODULES=/workdir/spin-v5` or a switched manifest path.
