# Position control — plan (v3)

Status legend: `[ ]` todo · `[~]` in progress · `[x]` done · `[!]` blocked/needs decision.

Living documents: this plan (current phase), [DESIGN.md](DESIGN.md) (binding decisions of v1 and v2, module layout,
power-stage contract), [LOG.md](LOG.md) (engineering log: append findings after every step, section v3),
[FEATURES.md](FEATURES.md) (backlog), [HARDWARE.md](HARDWARE.md), [BRINGUP.md](BRINGUP.md). Anything not needed
for the v3 goal goes to FEATURES.md. When v3 is done, its decisions move into DESIGN.md and this file is
replaced by the next plan.

## Goal (v3 done =)

The FIT1036 on nucleo_c542rc + IHM16M1 is **position-controlled, sensorless**: it moves to a commanded multi-turn
position along a speed/acceleration-limited profile; a stationary motor can be turned by hand **as far as you like**
and snaps back to its position on release (v2 speed loop: rests 11.7° mech off, LOG.md Z5.2); and it runs smoothly
at 1–30 rpm (v2: stick-slip at 1 rpm, uneven at 30 rpm, LOG.md Z5.3). The angle comes from the v2 estimator (HF
injection at low speed, back-EMF above); the AS5600 stays the bench reference only. The same code passes closed-loop
simulations in CI on `native_sim` with a plant that has detent torque.

Scope: motors with `zero-speed = "hfi"`. Without saliency there is no angle at standstill, so the v1 align + I/f
path gets no position mode (`-ENOTSUP`).

Acceptance (bench against the AS5600, and the same in the sim; low-speed numbers set in P1.1 from the sim baseline,
LOG.md P1.1):

| Test | Target |
|---|---|
| Snap back | Hold position; turn the rotor by hand ¼ turn, 1 turn and 10 turns, each way, slowly and fast (into the back-EMF region); release: returns within the speed and acceleration limits to ±1° mech of the setpoint, no fault, no overshoot beyond 5° mech |
| Repeatability | Commanded sequence 0 → +10 turns → 0 → −10 turns → 0, repeated 20 times (crosses the HF/EMF blend on every move). At each return to 0 the encoder reads the same place to ±1° mech, with no trend over the 20 cycles (sensorless position errors would accumulate as drift) |
| Step / move | ±90° mech step: overshoot ≤ 10 %, settled within 0.1 s; profile following error ≤ 2° mech at 1 rpm |
| Low speed | 1 rpm and 30 rpm in speed mode: position lag behind the ideal ramp, peak to peak, ≤ 1° mech (v2 sim: 8.2 / 6.5°; floor from sense noise alone ≈ 1° at 1 rpm); never stuck at 1 rpm (v2 sim: below 20 % of the reference 75 % of the time) |
| Budget | ISR < 50 % of the period (v2: 41 %); position loop in the 1 kHz thread. Since 2026-12-02: ISR ends before the next peak and < 80 % of the period (36 kHz PWM, LOG.md, PWM 36 kHz) |

Expected accuracy floor: the HF angle error (−5…+8° el, repeatable per rotor position; −13…+10° el at full current,
LOG.md Z5.1/Z5.2) divided by 11 pole pairs ≈ ±0.7° mech at rest, ±1.2° mech at full load.

## Decisions

The v1 and v2 decisions in [DESIGN.md](DESIGN.md) stay binding except where a row below supersedes one (marked).

| Topic | Decision |
|---|---|
| Position feedback | The PLL angle, unwrapped. The ISR counts electrical turns of θ̂ (int32 wrap counter, a jump > π per cycle cannot happen below w_max) and reports turns + wrapped θ̂ in `foc_status`. The sequencer forms errors as (Δturns·2π + Δθ)/p in mechanical rad, so float32 never holds a large absolute angle. No separate filter: the PLL is the estimator |
| Reference frame | **Relative**: position 0 = the rotor at RUN entry (after the polarity test). Sensorless gives the electrical angle only; the mechanical angle is ambiguous by 2π/p and lost on every stop (the PWM is off, the rotor coasts). No homing, no absolute position across starts. Units: mechanical rad in the core and API, degrees in the shell |
| Loop structure | Textbook cascade in the 1 kHz thread: position controller → speed PI (v1 gains, from `speed-bandwidth-hz`) → i_q. Speed feedback of the cascade: the PLL angle difference over the 1 ms step (exact mean, 0.5 ms delay), not the 60° average the v2 speed loop uses (up to 6.4 ms late at low speed: lock loss in moves, LOG.md P2.2/P2.2b). Feedforward from the profile: speed (into the speed-PI reference) and acceleration (i_q += J·a/K_t). The speed-PI integrator takes the load, so a constant load leaves no position error. Position controller: v = sign(e)·min(K_p·\|e\|, √(2·a·\|e\|), v_max), the textbook square-root (time-optimal braking) form; K_p = 2π·`position-bandwidth-hz`, ≤ speed bandwidth / 4. Bench tuning with the measured inertia (P4.2): 20 Hz over a 25 Hz speed loop, quiet; from 30 Hz speed audible. Default position bandwidth 0.8 × speed (the textbook fifth was too soft against the detent). The sim tolerates far more (≈ 150 Hz): why is open (postponed). Any error, also many turns, returns within the acceleration and speed limits, without overshoot from saturation |
| Profile | Online trapezoid in the sequencer: speed limited to the commanded maximum (≤ w_max), acceleration to `acceleration-rpm-per-s`; braking distance checked every step (same square-root rule, discrete form so it ends without chatter). A new target or limit applies at any time from the current reference state (no restart). No S-curve |
| Position error (decided 2026-12-01, user: turn by hand as far as wanted, snap back) | **No following-error limit and no fault in position mode**: the reference stays where it is, however far the rotor is pushed. Holding against a hand costs up to i_max, as the v2 speed loop at 0 already does. The snap-back speed is v_max of the last move (default `max-speed-rpm`) and the acceleration limit |
| Speed mode on the position loop (supersedes v2 RUN speed loop for HFI motors; user yes 2026-12-01) | With `zero-speed = "hfi"` speed mode runs through the position loop too: the position reference integrates the ramped speed reference, and that speed is the feedforward. Fixes the creep at 1 rpm and the drift at 0 rpm with one controller. While the target is ≠ 0 the reference is dragged along at `speed-mode-lag-degrees` (default 30° mech) behind a stalled or held rotor, so a stall does not wind up a catch-up move. Once the ramped reference reaches a target of 0 the drive holds position like position mode (no drag: snap back) |
| Mode switching | `motor_set_speed` → speed mode, `motor_set_position` → position mode, at any time in RUN; bumpless: the profile starts from the current reference position and speed |
| Lock loss | Sensorless position is only as good as the PLL lock: a π slip of the HF estimate or a lost EMF lock moves the position by a multiple of 2π/(2p) without any signal, and the snap-back then goes to the wrong place. Hand-turning is the hardest case and gets its own sim and bench tests. Not detected in v3; stall/observer-loss detection stays in FEATURES |
| Injection schedule after an abrupt stop (supersedes the v2 "Blend" row in part; user decision 2026-12-01: fix in the estimator) | A fast rotor stopped by hand within a few ms slipped by whole electrical turns in the sim (P2.3: injection off, EMF gone, the averaged speed still high). The injection level and the HF weight are scheduled on min(\|ω̂_f\|, \|ê\|/ψ) (`foc_cycle_cfg.hfi_psi`, from the DT flux linkage) and rise at once; only the fade towards the EMF stays rate-limited to `hfi-fade-ms` (the v2 reason for the limit). LOG.md, P2.4 |
| Detent torque | The detent (8 mNm at 2·f_e, 5 mNm cogging, LOG.md Z1.1) causes the uneven low speed, not the noise or the HF angle (LOG.md, P1.1). The cascade's integrated position error should fix 1 rpm (≈ 27× stiffer at 0.37 Hz); at 30 rpm the detent is near the position bandwidth (≈ 2.7×), so the detent feedforward (FEATURES) may be needed: decided in P2.3 (sim) and P4.2 (bench) |
| Simulation | Plant gets a detent torque T_det·sin(2θ + φ) (+ optional 264-per-turn cogging) and the measured friction, fitted to the Z1.1 map, so the sim shows the stick-slip of the speed-only loop before the fix. A "hand" in the sim: an external torque profile that drives the rotor N turns at a given speed against the controller, then lets go |
| API (extends v1 "API") | `motor_set_position(dev, pos, speed_max)` (mechanical rad, rad/s; returns `-ENOTSUP` without HFI, `-EINVAL` non-finite); `motor_status` gets `position`, `position_ref`, `position_target`, `mode`. Shell `motor pos <deg> [rpm]`, position in `motor status` |

## IP / patents (checked 2026-12-01)

Not legal advice: a patent attorney's FTO is needed before a product release, especially for the US. Web searches
(Google Patents, Justia, vendor docs), not a full search; Google Patents dates are estimates.

The new parts of v3 are textbook servo control: cascaded position/speed loops, speed and acceleration feedforward,
trapezoidal profiles and square-root braking are in control texts and products since the 1970s. The patents found on
these ideas are expired. The angle source is the v2 estimator, whose IP rules ([DESIGN.md](DESIGN.md), IP) stay
binding; position control adds no new estimator technique.

| Patent / product | Claims (essence) | Status | Rule for this project |
|---|---|---|---|
| US4259626 | Follow a reference velocity until the remaining distance falls below a value, then a position-error law; integrated position error against limit cycles | Expired (1981) | Free to use; we use one continuous square-root law anyway |
| US3586946 | Recovery from stall: maximum acceleration to the reference velocity, auxiliary error at crossover | Expired | Not used (no catch-up in speed mode) |
| US7088077 (GM), US20040070362 | Sensorless IPM control with sinusoidal HF injection (≈ 0.3–1 kHz) in the stationary frame, through standstill | Filed ≈ 2002–2004, expired or expiring; not checked | Not our method (square wave at f_PWM/2 along d̂, v2) |
| LineStream / TI SpinTAC (InstaSPIN-MOTION) | Position and speed control based on **Active Disturbance Rejection Control** (Gao; US8041436, US8180464 expired, **US8644963 filed 2012, possibly active to ≈ 2032**), single-parameter tuning, proprietary "st-curve" profiles | Partly active | **No ADRC / extended-state observer for the load, no bandwidth-parameterised single-knob tuning of that kind, no st-curve.** Plain PI speed loop, P/square-root position loop, trapezoid |
| CN103427746A | SPMSM full speed range: pulsating HF injection at low speed, sliding-mode observer above | CN | v2 already uses HFI + Luenberger observer (no SMO); relevant only for sales in CN |
| US11456687, US11722082 | Sensorless control by one-to-one assignment of admittance / flux linkage to rotor position | Active | Not our method; listed in FEATURES as FTO candidates |
| Sensorless HFI position servo (papers: IEEE 6389307, 955987; IFAC SPMSM zero speed) | Position control on HF-injection angle estimates | Literature, no patent found | Prior art for the combination of HFI and a position loop |

Detent feedforward (P4.3, checked 2026-12-02; web search and Google Patents pages, claims read from page summaries,
not verbatim; not legal advice):

| Patent / prior art | Claims (essence) | Status | Rule for this project |
|---|---|---|---|
| EP0000530A1 (1978), EP0564608A1 (1993); Jahns & Soong, "Pulsating torque minimization techniques for PMSM drives — a review" (IEEE TIE 1996) | Position-indexed cogging compensation added to the current command | Expired / literature | Prior art for a detent table or harmonics added to i_q |
| US8058828B2 (Foxnum, 2008) | Cogging torque from speed and inertia, Fourier coefficients by band-pass filters, opposite current injected | Expired (fees, 2019) | Free |
| US9205556B1 (Redwood Robotics / X, 2013) | Cogging profile from the winding current at encoder positions in both directions, the difference stored | Expired (fees) | Free |
| US8541968B2 (= US20110084636A1; NOV / Grant Prideco, 2008) | Two test runs with different compensation signals, vibration/speed response of each, a closed-form complex compensation amplitude from the pair | Active to ~2030 | **No identification from paired compensation trials** (no a/b test with the response ratio formula). Identify the detent from i_q at constant slow speed instead |
| US10333445B2 (Steering Solutions / Nexteer, 2017) | Feedforward controller: a ripple current command plus the base one turned into a **voltage command** from R, L, speed and back-EMF | Active to ~2037 | **No voltage feedforward computed from the ripple current**: the detent current is added to the current PI reference only; the current loop stays closed |

Rules: build only from the textbook structure above; when a design choice in P2 goes beyond it (a disturbance
observer, a profile shape other than the trapezoid, automatic tuning), search for patents first and record the
result here.

## Not chosen (recorded so they are not re-evaluated from scratch)

- **Following-error fault in position mode**: catches stalls and lock loss, but forbids turning the motor by hand
  beyond the limit, which is a wanted behaviour (decided 2026-12-01).
- **Position loop in the ISR** (PID straight to i_q at 20 kHz): higher bandwidth, but the HF angle noise (0.9° el per
  sample) needs the averaging the 1 kHz loop gets for free, and it adds ISR cycles at 41 % budget. Revisit only if
  P4 shows the 1 kHz loop is too slow against the detent torque.
- **PID position loop without the speed loop**: one loop less, but the speed loop and its tested gains already exist,
  and the cascade separates the load integrator from the position gain.
- **Disturbance observer / ADRC** for the load: active patents (IP table); the speed-PI integrator does the job.
- **Absolute position / homing**: needs an index (sensor or end stop); out of scope sensorless (FEATURES).
- **Position control for align-if motors above the handover speed**: no position at standstill, so neither hold nor
  point-to-point moves work.
- **The AS5600 as position feedback**: would be B2 of v2 (not sensorless); stays the reference only.

## Milestones

### P0 Plan
- [x] P0.1 This plan; LOG.md section v3; FEATURES items "position control layer" and "position-controlled very-low-speed
  mode" point here. User decisions 2026-12-01: speed mode on the position loop, no following-error limit in
  position mode (snap back from any distance), IP check of the new parts (table above)

### P1 Plant and sim baseline (host)
- [x] P1.1 Plant: detent torque (2·f_e, amplitude and phase from the Z1.1 map) and optional slot cogging; plant tests.
  Sim scenario that reproduces the v2 problems with the speed loop: drift after a load step at 0 rpm, stick-slip at
  1 rpm (speed sd, stop-go count). Fix the acceptance numbers above from it: `plant_params.detent`, `plant.fric_w_eps`,
  `plant.theta_m`, `tests/sim/src/test_low_speed.c` (LOG.md, P1.1)

### P2 Core (`lib/foc`, no Zephyr)
- [x] P2.1 `foc_cycle`: electrical turn counter of θ̂, `foc_status.turns`; reset on leaving STOP; unaffected by a flip
  (zeroed at RUN entry in the sequencer). Unit tests incl. `test_nonfinite.c`; ISR cost measured in the scratch
  benchmark (LOG.md, Z5.3): `foc_status.turns`, `foc_pos_diff()`; cost from the disassembly ≈ 1 % of
  `foc_cycle_step`, on-target timing in P4.1 (LOG.md, P2.1)
- [x] P2.2 `foc_seq`: position reference state (turns + angle), online trapezoid profile, square-root position
  controller with speed and acceleration feedforward, speed mode on the position loop (drag at a target ≠ 0, hold at
  0), mode switching. New `foc_seq_cfg` fields (position bandwidth, speed-mode lag, J/K_t for the feedforward). Unit
  tests: profile shape (reaches the target, no overshoot of the reference, limits kept, retarget mid-move both ways),
  return from errors of many turns within the limits, bumpless switches, non-finite inputs. Core and unit tests done
  (off by default); closed-loop probes: lock loss in moves from the speed-average delay, low speed not yet better
  than v2: loop analysis and tuning in P2.2b (LOG.md, P2.2)
- [x] P2.2b Loop analysis and tuning: speed feedback for the position loop with a short delay (candidate: the position
  difference over each 1 ms step, an exact average), noise path from the estimator through K and the speed PI, gains
  vs the 1 kHz sampling; keep lock in moves through the blend region with the detent plant; low-speed lag spread
  towards the 1° target. The v2 speed loop stays unchanged. Done: `w_meas` from the 1 ms angle difference fixes the
  lock loss and the noise amplification; 15 / 75 Hz (position / speed) is stable over J × 0.5…2: 1 rpm 1.2°, 30 rpm
  2.3–2.5° mech (LOG.md, P2.2b)
- [x] P2.3 Sim scenarios (`tests/sim/src/test_position.c`, salient plant with detent, noise on): moves of ±90° and
  ±10 turns through the blend region; the 20-cycle repeatability sequence; hold against load steps; the sim "hand"
  turning the rotor ¼, 1 and 10 turns slow and fast, release, back to the setpoint; 1 and 30 rpm in speed mode;
  stall in speed mode (no catch-up after release); J ±50 %, Rs/L ±30 %. v1 and v2 scenarios pass unchanged. Done
  (`sim_position`, 7 scenarios): all positions within 0.5° mech; 30 rpm lag 2.4° (target 1°, detent); a hand that
  stops a fast rotor within a few ms can slip the estimate (LOG.md, P2.3)

- [x] P2.4 Estimator: injection back at once after an abrupt stop (decision row above). Instant hand stops from
  100–500 rpm: 5 of 32 slipped before, 0 of 32 after; the |ê|/ψ schedule takes the worst transient angle error from
  180° to 26° el. Scenario `test_hand_instant_stop` (LOG.md, P2.4)

### P3 Device and shell
- [x] P3.1 Binding: `position-bandwidth-hz`, `speed-mode-lag-degrees`; BUILD_ASSERTs (position bandwidth ≤ speed
  bandwidth / 4). `motor_set_position`, status fields, shell `motor pos` and status lines; `tests/motor` scenario
  `pmsm.motor.position` (move, hold, mode switch, `-ENOTSUP` on align-if). Done: `position-bandwidth-hz` (0 = speed /
  5), `speed-mode-lag-degrees` (30); `motor_set_position()` (`-EAGAIN` when not started); suite `motor_position` in the
  existing scenarios (pmsm.motor.hfi: move, snap back, speed mode, errors, shell; align-if: `-ENOTSUP`); motor_basic
  on nucleo: speed 75 Hz (LOG.md, P3.1)

### P4 Hardware
- [x] P4.1 `samples/hfi_bench`: `zs` position profiles logged against the AS5600 (position error, following error,
  speed sd). Snap back after hand turns, repeatability sequence, ±90° steps, 1 / 30 rpm. ISR timing (`ps timing`)
  Bench code done (`zs pos/hold/rep/step/slow`, native_sim self-check). Automated bench runs done: steps ≤ 0.3 %
  overshoot, within 1° after ≤ 136 ms; repeatability 20 × ±10 turns within 0.11° mech, no trend; low speed lag spread
  2.7–3.8° (1 rpm) and 4.3° (30 rpm) against 1°, partly encoder and HF-axis error; ISR max 42 %. Hand test: pushed
  3.09 turns, rests 0.00° mech from the start. The low-speed gap goes to P4.2 (LOG.md, P4.1)
- [x] P4.2 Tune the defaults (position bandwidth, speed-mode lag) from P4.1; decide on the detent feedforward (only if
  the low-speed target is missed; then plan it here as P4.3, with a patent search first)
  Status: measured inertia in the parameters, defaults 25 / 20 Hz confirmed on the bench (LOG.md, P4.2). Low speed
  misses 1° (bench 2.5° at 1 rpm, 3.8° at 30 rpm; ≈ 1.6° of it is the estimate floor): decided (user, 2026-12-02) to
  keep P4.2 open for the detent feedforward, P4.3. Postponed: why the hardware's speed-loop limit is far below the sim's
- [x] P4.3 Detent feedforward: patent search first (record here); measure the detent torque against the electrical
  angle on the bench (amplitude and phase of the 2- and 4-per-period lines, and the 24-per-period cogging if it is
  electrical); i_q feedforward −T_det(θ̂_e)/K_t on the position loop's current reference; sim scenario with the plant's
  detent; bench `zs slow` against P4.2 (control error at 30 rpm). Done: `foc_harm`, `foc_seq_set_detent()`, sim 30 rpm
  2.33 → 0.25°; bench identifies 8.1 mNm at 2 per period (Z1.1 map: 8.0), 30 rpm 3.8 → 3.0°, 1 rpm unchanged (≈ 2.4°).
  The low-speed target (1°) is not met in v3: the rest (estimate floor ≈ 1.6°, ≈ 3° loop error of unknown origin at
  30 rpm, the sim/bench gap in the speed-loop limit) is in FEATURES (LOG.md, P4.3)

- [x] P4.4 Hiss at hold (user, 2026-12-04): the HF angle noise through the 1 ms speed difference and the speed-PI
  gain. Speed-feedback low-pass (`position-speed-filter-hz`), run-time `motor filter` / `motor gains`. Bench i_q sd
  at hold: 1.5 → 4.5 V injection halves it, the 70 Hz filter halves it again: 20 → 3.8 mA, quiet (user). 18 / 15 Hz
  gains (2.7 mA) fail snap-back, load-step and low-speed targets in the sim: kept at 25 / 20 (user). A notch against
  a 60–95 Hz hold oscillation had no effect: removed (LOG.md, hold hiss)

### P5 Docs
- [x] P5.1 README (control loop P&ID and signal flow with the position loop, profile, position frame and its limits),
  integration guide properties, BRINGUP stage, DESIGN.md gets the v3 decisions and IP table, FEATURES cleaned up,
  CHANGELOG
  Done: README "Position control" (loop, profile, speed mode, detent feedforward, limits), P&ID with ZIC 400,
  signal flow (thread band, v2 states); BRINGUP stages 15 (inertia) and 16 (position loop); DESIGN.md v3 goal,
  decisions, alternatives, IP tables; FEATURES "Position control: beyond v3"; CHANGELOG (LOG.md, P5.1)

## Verification

As in [DESIGN.md](DESIGN.md#verification) (twister on native_sim, native_sim/native/64 with ASan + UBSan,
nucleo_c542rc builds; `scripts/lint.sh`), plus on target: the acceptance table above against the AS5600 reference and
the ISR budget.
