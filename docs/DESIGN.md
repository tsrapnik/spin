# Design

Binding design decisions of the finished phases, with the module layout and the power-stage contract. Read the
decisions table before designing anything; a change to a decision is a decision of its own (record it here and
in [LOG.md](LOG.md)). The current phase is planned in [PLAN.md](PLAN.md); its decisions move here when it is done
(v6 moved 2026-12-16).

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
| Numerics | `float32` (FPU). v6 adds a fixed-point build for Cortex-M without FPU: see "Decisions (v6)" |
| PWM | Frequency from DT (default 20 kHz; the nucleo_c542rc motor samples use 36 kHz so the HF injection tone is at 18 kHz, LOG.md, PWM 36 kHz), center-aligned, FOC loop every cycle |
| Current sensing | 3 low-side shunts, ADC1 only: per cycle convert all three currents + Vbus (one fixed injected sequence, the C5 has no JSQR queue); the driver keeps the 2 phases with the longest low-side window and rebuilds the 3rd from ia+ib+ic=0 |
| Phase voltages | Computed from duties: `v_x = (d_x − mean(d)) · Vbus`. Duty→sample delay modelled explicitly (duty history buffer); the observer uses the duty actually applied during the interval preceding the sample. Sim models the same delay; M5 verifies it on a scope |
| ISR context | FOC in ADC-EOC ISR (`IRQ_DIRECT_CONNECT` in the driver, callback into motor), no kernel calls. ISR owns everything per-cycle: sampling, forced-angle integration, observer + PLL, angle select, current loop, per-cycle fault checks |
| Thread context | Dedicated motor thread at 1 kHz (not the system work queue): speed PI, reference ramps, state transitions, fault handling/reporting |
| ISR ↔ thread data | Two structs, each single-writer: `cmd` (thread → ISR: state, id/iq refs, forced-angle speed) and `status` (ISR → thread). Exchanged via double buffer + atomic index; no locks in ISR |
| Startup | Align (d current ramp at 0, then the vector turns 90° in the start direction: no 180° dead point) → I/f ramp (current loop closed, current on the forced d axis; PLL slaved to the forced angle below ½ handover, then free on the observer) → hard switch to observer at fixed handover speed: current-PI integrators rotated into the PLL frame, speed-PI integrator preloaded with the torque part i_start·sin(δ) of the I/f current → closed loop. Handover speed ≥ the speed where ω·ψ clearly exceeds R·i_start (Rs errors read as EMF in I/f, see [LOG.md](LOG.md), M3.2–M3.4). Direction fixed at start, minimum speed = handover speed |
| Observer | Luenberger on αβ current model; back-EMF states with rotating model (de/dt = ω·J·e, ω from PLL). Angle + speed from a normalised PLL with a frequency aid ([LOG.md](LOG.md), M3.1). Speed feedback for the 1 kHz loop = PLL speed averaged over 60° electrical (cancels the 6·f_e wobble from back-EMF harmonics, [LOG.md](LOG.md), speed noise). Since v8 the ISR only stores the PLL angle per cycle in a ring; the average and its low-pass run in the 1 kHz thread (`foc_speed_step`, same exact window) and come back to the ISR's HFI schedule through `foc_cmd.omega_f` ([LOG.md](LOG.md), v8) |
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
noise. Results: [LOG.md](LOG.md), Z5.1–Z5.3; physics and derivations: [THEORY.md](THEORY.md#zero-speed-hf-injection).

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
| ISR budget and placement | Hard limit: the ISR ends before the next peak (duty latch); `ps timing` counts misses (`late`, must stay 0). CPU share < 80 % of the period (was < 50 % until 2026-12-02: the thread side needs little, LOG.md, PWM 36 kHz). The ADC interrupt is zero-latency (`CONFIG_PMSM_POWER_STAGE_STM32_ZLI`): entry ≈ 2 µs after the peak instead of up to 13.5 µs. With `CONFIG_PMSM_RAM_TEXT` (default with the STM32 power stage) the per-cycle code runs from SRAM: max 20.6 µs with HFI (41 % at 20 kHz, ≈ 75 % at 36 kHz); from flash 25.8 µs (52 %) because of instruction-cache misses after thread activity (LOG.md, Z5.3) |
| Simulation | Plant with flux-linkage states: L_d ≠ L_q, d-axis saturation (polarity), cross-saturation; sim power stage with ADC quantisation and seeded noise (deterministic, off by default). Parameters fitted to the bench (`include/pmsm/motors/fit1036.h`) |
| Reference sensor | AS5600 on I2C1, `samples/hfi_bench` only, raw angle reads; electrical offset and encoder error from a 120-point map in both directions (`enc map`), not one align |

Alternatives evaluated and not chosen (do not re-evaluate from scratch): two-sided ±I_p polarity test (IP, see
below); I/f through zero with stabilisation (no position, slips under load steps; backlog for motors without
saliency); stationary-frame test vectors (INFORM; close to US9236821, more voltage steps per estimate); rotating
sinusoidal injection (filters, more voltage, rotating-field step of US7944164); sinusoidal pulsating injection with
heterodyne demodulation (filters cost bandwidth and cycles); a better back-EMF observer (cannot reach zero speed);
vendor algorithms (closed, likely patented). Backup methods prepared but not needed: motional-EMF dither (B1) and the
AS5600 below the handover speed (B2).

## v3 goal (reached 2026-12-02, low-speed target missed)

The FIT1036 on the same board is **position-controlled, sensorless** (`zero-speed = "hfi"` motors): moves to a
multi-turn position along a speed/acceleration-limited profile, a held rotor turned by hand as far as you like snaps
back to its position, and speed mode runs on the same loop. The AS5600 is the bench reference only. Bench results
(LOG.md, P4.1–P4.3): snap back from 3.09 turns to 0.00° mech; 20 cycles of ±10 turns back within 0.11°, no drift; ±90°
steps ≤ 3 % overshoot; ISR 42 %. **Missed:** the low-speed target of 1° lag spread (bench 2.4° at 1 rpm, 3.0° at
30 rpm with the detent feedforward; v2 6.2–6.8°): ≈ 1.6° is the HF estimate's position-dependent error, the rest a
loop error the sim does not reproduce (FEATURES, "Position control: beyond v3"). The FIT1036 inertia was measured in
v3: 2.4e-5 kg·m², 4× the earlier estimate.

## Decisions (v3: position control)

The v1 and v2 decisions stay binding except where a row says it supersedes one.

| Topic | Decision |
|---|---|
| Position feedback | The PLL angle, unwrapped: the ISR counts its electrical turns (`foc_status.turns`, modulo 2^32; a flip counts none). Positions are `struct foc_pos` (turns + angle); differences via `foc_pos_diff()`, so float32 never holds a large absolute angle |
| Reference frame | **Relative**: position 0 = the rotor when RUN began (after the polarity test). Mechanical rad in the core and API, degrees in the shell. No absolute position across starts (sensorless: the mechanical angle is ambiguous by 2π/p, and the rotor coasts while stopped) |
| Loop structure | 1 kHz cascade in the sequencer: position controller → speed PI (gains from `speed-bandwidth-hz` and the DT inertia) → i_q, plus the acceleration feedforward J·a/K_t and the detent feedforward. Speed feedback of the cascade: the PLL angle difference over the 1 ms step (exact mean, 0.5 ms delay), not the 60° average of the v2 speed loop (up to 6.4 ms late at low speed, lost the lock in moves) |
| Position controller | v = v_profile + sign(e)·min(K·\|e\|, √(2a·\|e\|), v_lim), K = 2π·`position-bandwidth-hz`: linear near the target, time-optimal braking further out, so an error of any size returns within the speed and acceleration limits without overshoot from saturation |
| Gains | `position-bandwidth-hz` defaults to 0.8 × `speed-bandwidth-hz`, at most the speed bandwidth (build check). Bench tuning (measured inertia): 20 Hz over 25 Hz, quiet; from 30 Hz speed audibly noisy. The textbook ratio (a fifth) was too soft against the detent. The sim tolerates ≈ 150 Hz: the gap is open (FEATURES) |
| Speed-feedback filter (added 2026-12-04, user: hiss at hold) | Optional first-order low-pass on the 1 ms angle difference before the speed PI, `position-speed-filter-hz` (off by default; FIT1036 board 70 Hz with 4.5 V injection). The difference turns the HF angle noise into broadband i_q noise (150–1000 Hz) through the speed-PI gain. Bench: 20 → 3.8 mA at hold; sim: no change in moves, load steps, low speed or snap-back at 25 / 20 Hz. A softer loop (18 / 15 Hz, 2.7 mA) fails the snap-back and low-speed targets in the sim: not the default. A notch was tried against a 60–95 Hz hold oscillation and removed (no effect; LOG.md, hold oscillation and notch). Run-time tuning: `motor_set_speed_filter()`, `motor_set_gains()` |
| Profile | Online trapezoid (speed limit of the move ≤ `max-speed-rpm`, `acceleration-rpm-per-s`), discrete braking curve v = √((aT/2)² + 2a\|d\|) − aT/2, the landing step lands exactly, a resolution deadband stops creep. A new target applies at once from the present reference state |
| Position error | **No following-error limit, no fault in position mode** (user, 2026-12-01: turn by hand as far as wanted, it returns). Holding against a hand costs up to i_max |
| Speed mode (supersedes the v2 RUN speed loop for HFI motors) | Speed mode runs on the position loop: the reference integrates the ramped speed (no creep, holds position at 0). With a target ≠ 0 the reference is dragged to within `speed-mode-lag-degrees` (30°) of a stalled rotor: no catch-up after release. A target of 0 holds without limit, like position mode |
| Mode switching | `motor_set_speed()` / `motor_set_position()` at any time; bumpless (profile continues from the reference position and speed) |
| Injection schedule (supersedes the v2 "Blend" row in part) | Level and HF weight are scheduled on min(\|ω̂_f\|, \|ê\|/ψ) and rise at once; only the fade towards the EMF stays rate-limited. Before, a fast rotor stopped by hand within ms could slip by whole electrical turns (sim 5 of 32 instant stops; after: 0 of 32) |
| Detent feedforward | `struct foc_harm` (a cos nθ + b sin nθ of the electrical angle), up to 3 orders, added to the position loop's i_q reference at the PLL angle half a step ahead. Identified from the commanded i_q at constant slow speed, both directions, mean (friction drops out), by a Fourier fit (`foc_harm_fit`). Only orders the sensorless angle can index (2 and 4 per period on the FIT1036; the HF angle error makes 24 per period ±144° of phase). Bench: 8.1 mNm at 2 per period (encoder map: 8.0). Bench sample only so far (`zs detent`); in the device: FEATURES |
| Lock loss | Not detected: a slip of the estimate moves the position silently. Hand-turning tested in sim and bench; detection is in FEATURES |
| Scope | Position control needs `zero-speed = "hfi"`; align-if motors get `-ENOTSUP` (no angle at standstill) |
| API (extends v1 "API") | `motor_set_position(dev, pos, speed)` (`-EINVAL`, `-ENOTSUP`, `-EAGAIN` when not started); `motor_status.position_loop`, `position_mode`, `position`, `position_ref`, `position_target`; shell `motor pos <deg> [rpm] [device]`. DT: `position-bandwidth-hz`, `speed-mode-lag-degrees` |
| Simulation | Plant: detent harmonics, friction that sticks, unwrapped mechanical angle, the measured inertia; a spring-damper "hand" in the position scenarios (stops over 20 ms, plus instant stops) |

Alternatives evaluated and not chosen (do not re-evaluate from scratch): a following-error fault in position mode
(forbids turning by hand); the position loop in the ISR (the 1 kHz loop averages the HF angle noise, ISR budget);
PID position without the speed loop; a disturbance observer / ADRC for the load (active patents, the speed-PI
integrator does the job); absolute position or homing (needs an index); position control for align-if motors (no
angle at standstill); the AS5600 as feedback (not sensorless); detent identification by paired compensation trials
or a voltage feedforward of the ripple current (active patents, see IP).

## After v3: follow-ups in the code (2026-12-02 … 2026-12-06)

Bench tuning, the demo sample and the sound side feature added code after the v3 decisions above. They were not
planned as a phase; this table records what the code does now and which earlier row it changes, with the log
entry that has the reasons. Review them like decisions (docs/REVIEW_GUIDE.md).

| Topic | What the code does | Changes | LOG.md |
|---|---|---|---|
| Torque mode | `motor_set_torque()` / `foc_seq_set_current()` (`FOC_SEQ_CURRENT`): fixed i_q, no speed or position loop, no drive beyond `max-speed-rpm`; loops track the rotor for a bumpless return | Extends v3 "Mode switching" | Demo applications, torque mode, pot input |
| Detent feedforward | DT `detent-feedforward` (up to 8 orders up to 64 per electrical period), applied in speed, position and torque mode; per-turn part `detent-feedforward-mech` (up to 8 orders up to 256 per turn) in a frame tied to the electrical angle, placed after power-up by `motor_align_detent()` | Supersedes v3 "Detent feedforward" (3 orders, bench sample only); identification still on the bench only | P4.4 |
| HF angle correction | DT `hfi-angle-offset-millidegrees`, `hfi-angle-harmonics` (tabulated at init, 128 points), `hfi-cross-saturation-millidegrees-per-amp`; subtracted from the HF error before the PLL | v2 "Cross-saturation: not compensated" now optional (default 0) | P4.4 |
| Speed-feedback filter, run-time tuning | `position-speed-filter-hz`, `motor_set_speed_filter()`, `motor_set_gains()` | In v3 row "Speed-feedback filter" | Position speed filter, hold hiss |
| Speed observer | Rotor model with disturbance state in the sequencer, three poles placed exactly; `speed-observer-hz` (haptics damping signal, `motor_status.observer_speed`) and `speed-loop-observer-hz` (speed PI on the observer) | v3 "Loop structure" speed feedback optional | Knob wall: speed observer; speed loop on the observer |
| Excitation with the motor stopped | `motor_excite_start()` (`CONFIG_PMSM_MOTOR_EXCITE`): own current loop on a fixed d axis in the callback while STOP; source from the application | New | S1, S2 |
| PWM and interrupt | Nucleo samples at 36 kHz (HF tone at 18 kHz), zero-latency ADC interrupt (`CONFIG_PMSM_POWER_STAGE_STM32_ZLI`), ISR budget < 80 % | In v1 "PWM" and v2 "ISR budget" rows | PWM 36 kHz |
| Aux ADC inputs | `aux-adc-channels`, `power_stage_stm32_read_aux()`: software-started regular conversions pre-empted by the injected current sampling | New | Demo applications |

## v4 goal (reached 2026-12-11, reduced acceptance)

In `samples/motor_demo` a **double tap on the motor** switches the application, like the button B1; it replaced the
triple twist. The sensor is the motor's own housing, driven by the bridge's common-mode edges through the
winding-to-housing capacitance and read by a small add-on on PA4 (47 pF tap, 22 kΩ, diode charge pump). The current
loop, the HF injection, the ISR and the injected ADC sequence are unchanged. Bench (LOG.md, v4, T4.2): 81 of 84
double taps in the five applications, the misses accepted by the user; no false event in 142 s of play in all five
applications and 255 s of hover, grab, hand turning and pot sweeps in speed and position; ISR 75–79 %, late 0, as
v3; touch read 4.7 µs + detector 5.2 µs per step. **Not tested** (user, 2026-12-11: works fine, skip the rest): taps
on the stator (not accessible on the bench), 12 / 30 V, laptop on battery, latency against the finger (estimated
≤ 30 ms), the remaining scope checks of the front end.

## Decisions (v4: touch on the motor housing)

The v1–v3 decisions stay binding.

| Topic | Decision |
|---|---|
| Sensing principle (user, 2026-12-05: "circuit B") | The housing is a floating electrode on a capacitive divider: C_wh ≈ 450 pF to the windings, stray C_s to board GND, the tap C_m. Excitation: the drive's own common mode (centre-aligned PWM: v_cm moves by V_bus in three V_bus/3 steps each way per period at any duty). A hand adds the body's capacitance to earth (100–300 pF) and lowers the housing swing. No own excitation, no probe periods |
| Measured quantity | The housing **voltage swing** through a tap, not a current in a ground path: any return path works and none can bypass the measurement |
| Earth | Board GND needs an AC path to earth ≥ ≈ 1 nF; a laptop charger's Y-capacitor through USB is enough. Without one: not tested |
| Front end (demo) | Housing → 47 pF C0G → 22 kΩ → BAT54S charge pump (D1 GND → P, D2 P → N) → 47 kΩ ∥ 47 nF → 1 kΩ → PA4. R_m·C_m ≈ 1 µs: without R_m the pump rectified edge ringing and the level followed the motor current. Built on perfboard, no change to either board (HARDWARE.md). A product also needs R_m pulse-rated, C_m ≥ 2 kV, a ≤ 15 pF ESD diode at P, no TVS on the housing (FEATURES.md, Hardware) |
| MCU input | PA4 = ADC1_IN4, second `aux-adc-channels` entry, `power_stage_stm32_read_aux()` once per loop step; injected conversions pre-empt it. No driver change |
| Normalisation | The pump inverted to r = ΔV_h / V_bus (V_out = k(ΔV_h − 2V_f)/(1 + k), k = R_L f_PWM C_m); independent of V_bus and f_PWM |
| Detector | Plain C, `samples/motor_demo/src/touch.c`, host-tested (`tests/touch`, synthetic and recorded traces). 20 ms moving mean of r; a dip against a local reference that follows within 0.15 s; touch at −1.25 %, release at −0.6 % or 60 % recovery; longer than 230 ms becomes the reference. Tap 20–180 ms; the first after 0.5 s without a touch (0.3 s after a double tap); the second ≤ 190 ms after the first ends; the event at its release. Not evaluated at \|i_q\| ≥ 0.25 A (a hand forcing the rotor), with the bridge off, or in the first 100 ms. Thresholds from bench recordings of one person |
| Known limits (accepted, user 2026-12-11) | A double tap within 0.5 s of a turn of the rotor or a push above 0.25 A is ignored (the quiet time against hand-turning false events); a tap held > 180 ms is not a tap; in a position move at ≈ 100 rad/s the level drops 3.5 % and a pair may be missed |
| Action | A double tap = button B1 (next application, its sound). While `demo touch log` records it is only marked. The triple twist and its code are removed |
| Simulation | No housing in the plant; on native_sim `demo touch <permille>` sets the simulated drop of r |
| Diagnostics | `demo touch` (state, read and detector cost), `demo touch cost`, `demo touch log <s>` + `scripts/touch_log.py`, `ps timing` (nucleo) |

Not chosen (LOG.md, v4, and "Experiment: motor housing as a touch button"): triple twist and double knock as
gestures; the shunt sum after a probe edge; a second hand on a pad; a sensor in the GND–PE bond; a rectifier from
the housing to GND; a fourth shunt; synchronous sampling of the housing; own excitation; higher shunt gain;
loading the housing (resistor, capacitor, op amp); a current transformer around the motor leads, also with the
housing's return wire (user, 2026-12-11: the present circuit works, no alternative is pursued).

## v6 goal (reached 2026-12-16)

The whole module runs on a **Cortex-M33 without FPU** with a fixed-point build chosen by one Kconfig option
(`CONFIG_PMSM_FOC_FIXED`): a second, independent core in integer arithmetic (current loop, observer, PLL, HF
injection, cycle, sequencer); `motor.h` with the same functions, states and commands in both builds (number types
differ only); all scales from the devicetree at compile time; two plain cores, no `#if` forest. Measured on the
nucleo_c542rc with `CONFIG_FPU=n` (LOG.md, v6, "F9.1 Sizes", "F9.1 Running-state", "F9.2 Bench"):

| Test | Result |
|---|---|
| No float | Fixed `motor_basic` and `motor_demo` link no soft-float routine (`nm`) |
| Speed | ISR 35.8 µs fixed vs 24.4 µs float at 20 kHz (1.47 ×, target ≤ 3 ×); `foc_cycle_step` 4 493 vs 2 826 cycles, `foc_seq_step` 3 354 vs 1 938 mean (0 rpm, HFI) |
| Core text | 25 132 B fixed vs 17 768 B float (1.41 ×, target ≤ 1.5 × after the user relaxed it from 1 ×) |
| Flash / RAM | motor_basic 111.7 / 64.8 KB fixed vs 106.1 / 58.2 KB float; motor_demo 124.3 / 46.3 KB vs 119.8 / 40.1 KB |
| Tests | `tests/lib/foc` shared bodies on both cores, `tests/lib/foc_fixed`, `tests/sim` drive suites, `tests/motor`, `tests/demos`, `tests/touch` on native_sim and native_sim/native/64 (ASan/UBSan); `tests/sim/src/sim.c` suites float-only (fixed equivalents in `tests/lib`) |
| Bench | Fixed at 20 kHz: HFI start, speed 30 rpm up to `max-speed-rpm`, position moves and hold, all five motor_demo applications. **Not met:** the housing touch (double tap) does not work in the fixed build: 1 of ≈ 25 taps by hand, a false tap at 2 of 20 application switches (float 0 of 20); accepted by the user, FEATURES.md |

## Decisions (v6: fixed-point core)

The v1–v4 decisions stay binding unless a row here replaces one.

| Topic | Decision |
|---|---|
| Target (user) | Cortex-M33 without FPU (`SMULL`/`SMLAL`, 32×32→64 in one cycle), measured on the nucleo_c542rc with `CONFIG_FPU=n`. Soft float is no option (it cannot run the motor, LOG.md "F0.2 Baseline"). Cortex-M0 (Q15) in FEATURES.md |
| Build option | Kconfig choice `PMSM_FOC_FLOAT` (default) / `PMSM_FOC_FIXED`. Only the float choice selects `FPU`/`FPU_SHARING` |
| Two cores | Float `include/pmsm/foc.h` + `lib/foc/`; fixed `include/pmsm/foc_fixed.h` + `lib/foc_fixed/`, written separately, same structure and function names, only one linked. No shared scalar type, no macros switching arithmetic |
| Number format (fixed) | Per unit Q3.28 `int32_t` (±8 bases); electrical angle `uint32_t`, 2³² = one turn; `int64_t` only where values outgrow the bases (multi-turn position, accumulators). Products by `SMULL` + rounding shift, saturating where a result can leave the range; add/sub saturate symmetrically |
| Gains (fixed) | `struct foc_q_gain {m, sh}` = m·2⁻ˢʰ, sh 1..62, built at init from integer ratios (`foc_q_gain_ratio`); never float, not even at init. Q16.16 rejected (a 1e-3 gain gets 66 steps) |
| Division (fixed) | None per cycle (`foc_q_recip`); 64-bit division at init and in the 1 ms sequencer only |
| Non-finite policy (fixed) | Saturation instead of NaN/Inf. Every API function has extreme-value tests (`INT32_MIN`/`MAX`, ± full scale, ±1 LSB, angle wraps) in `tests/lib/foc_fixed/src/test_extreme.c`; UBSan catches undefined shifts |
| Scales | Compile-time constants from the devicetree, nothing new for the user (`include/pmsm/scale.h`): current base = power stage full scale, voltage base from `vbus-max-millivolts`, speed base = `max-speed-rpm` × `pole-pairs` × 2; time, R, L, ψ derived; cycle time from `pwm-frequency-hz`; the largest over all `pmsm,motor` nodes. `BUILD_ASSERT` messages name the DT property to change (INTEGRATION.md §8) |
| `motor.h` API (user) | Same functions, states and commands; `motor_value` = float SI or `int32_t` milli-SI (mA, mV, mrad/s, mrad, mΩ; torque µNm, cycle period ns). Excitation callback and trace samples in the same units. No float wrappers in the fixed build |
| Motor subsystem split (user) | `motor.c` keeps the kernel glue and touches no number type; DT → config, API conversions, excitation loop and still check in `motor_float.c` / `motor_fixed.c` behind `motor_num.h`; shell the same (`motor_shell_{float,fixed}.c`) |
| Power-stage class (user) | Raw hardware units in both builds: ADC counts (offset removed), Q16 duties, integer scales in `power_stage_info`. Replaces the float sample/duty of the v1 contract (see "Power-stage API" below) |
| Unit tests (user) | One adapter header per core (`tests/lib/foc/include/foc_test_core.h`); shared test bodies; float tolerances never change for the fixed build. `tests/sim`, `tests/motor` share their sources with a fixed scenario each |
| Applications | `samples/motor_demo` logic in integers for both builds (`demos.c`, `touch.c`, `main.c` converts at the `motor_value` boundary only). `samples/hfi_bench` float only |
| Plant | Double precision, sim only, unchanged. The sim power stage always quantises (`current-lsb-microamps`, `vbus-lsb-microvolts`, default 1000) |
| PWM frequency (user) | Fixed build on the nucleo at 20 kHz, max duty 950 ‰ (`samples/motor_basic/boards/nucleo_c542rc_fixed.overlay`): its ISR (35.8 µs) does not fit the 27.8 µs of 36 kHz. Float stays at 36 kHz. Split cycle: see "Decisions (v7)", rates on the nucleo |

Not chosen (do not re-evaluate from scratch): one `foc.h` with a switchable scalar type (the type leaked into the
app, every core line became a helper call); Q32.32 in `int64_t` (10 k instructions per cycle, 60 KB core); bases
in Kconfig (a second place for numbers the devicetree knows); a float `motor.h` in the fixed build (pulls soft
float into every app); a float sequencer in the fixed build (soft float in flash, slow 1 ms step); Q15 for
Cortex-M0 (backlog). IP: fixed-point, per-unit and table sine are textbook; no code, structure or naming from
vendor libraries (ST MCSDK, TI IQmath, NXP RTCESL/AMMCLIB).

## v7 goal (reached 2026-12-24)

**PWM and HF injection at a high rate, the controller at f_PWM / N**, in both builds, chosen by the devicetree
(`control-divider` N, default 1 = the unsplit cycle, unchanged). Reference: the fixed build on the nucleo_c542rc
at **36 kHz PWM / 18 kHz injection / 18 kHz control, `-O2`** (user, 2026-12-24; the plan's 40 / 20 / 20 kHz runs
at 87 % and drops UART characters), the float build at 40 / 20 / 20 kHz. Measured (LOG.md, v7, "S4 Window
callback", "S4 Bench: fixed 36 / 18 kHz -O2, UART, HF amplitude, float 72 / 36", "S4 Bench by hand"):

| Test | Result |
|---|---|
| Fit | Fixed 36 / 18 kHz `-O2`: 37.7 µs per 55.6 µs window (68 %), step max 36.7 µs, end max 38.5 µs, `late2` / `lost` 0 in every `ps timing` window (motor_basic and motor_demo). Fixed 40 / 20 kHz `-Os`: ≈ 43 µs per 50 µs (87 %). Float 40 / 20 kHz: end ≤ 34.5 µs of 50. Float 72 / 36 kHz does not fit (every window lost) |
| Signal | At 36 kHz the HF current step equals the float build's at 36 kHz (Δi = v_h·T_PWM / L, same v_h 4.5 V). Angle noise at hold 0.88° el split against 0.78° unsplit 20 kHz (≈ 13 %; 5.0 V gives 0.78°) |
| Bench | Fixed split: HFI hold (polarity 0.924), 150 and 400 rpm held, back to 0; motor_demo position application holds; the housing double tap switches applications (user, by hand: fixes the v6 known issue in this build) |
| Noise, losses | Injection not audible and bridge temperature OK in both builds (user, 2026-12-24); no temperature numbers |
| UART | No characters lost at 36 kHz, typed or pasted (at 40 kHz `-Os`: 4 of 62 pasted lines) |
| Tests | Every unsplit scenario unchanged; split scenarios (`*.split*`) in `tests/lib/foc*`, `tests/sim`, `tests/motor`, motor_basic / motor_demo `fixed.split.nucleo` builds, on native_sim and native_sim/native/64 (ASan/UBSan) |

## Decisions (v7: split-rate cycle)

The v1–v4 and v6 decisions stay binding unless a row here replaces one.

| Topic | Decision |
|---|---|
| Divider (user) | General N ≥ 1 (1..8), one controller step every N PWM periods; DT property `control-divider` on the power stage (default 1), in `power_stage_info.control_div`; compile-time constant for the scales (`BUILD_ASSERT`s at T_c = N·T_PWM). Injection stays at f_PWM / 2 for every N; the step demodulates all N consecutive-sample differences of its window (the sample before it kept), so N need not be even |
| Window callback (user, 2026-12-22) | **As if the controller ran at f_PWM / N.** In periods 1..N−1 the driver only stores the raw ADC values and writes the next set of the pair it holds (no conversion, no software checks; the hardware break is the instant backup). At the window's end one callback (`power_stage_register_win_cb()`, in the ADC interrupt, above every kernel interrupt) runs `foc_cycle_win()`: one step on the N samples, current checks on all of them, the pair to the driver (`power_stage_set_pair()`, taken at the next window's end). The step may run past the next peak; that period starts late (`ps timing` `late2` / `lost` must stay 0). All other interrupts run below the motor. Replaces the deferred interrupt of 2026-12-16 as the default: no fast path, no tags, one ≈ 2 µs interrupt per extra period |
| Deferred scheme (kept, prototype) | `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED`: fast path every period (`foc_cycle_fast()`: tagged sample, fault checks, A/B write), controller in a deferred interrupt one priority below (`foc_cycle_slow()`; STM32: `interrupts` on the node, e.g. TIM1_CC 39 on the C542, `NVIC_SetPendingIRQ()`); pair taken only at a window's end; `FOC_LATE_MAX` = 3 late windows → `FOC_FAULT_LATE`; tags + `FOC_PAIR_HIST` = 4 pairs rebuild the applied voltage. Built only with that option (hidden `CONFIG_PMSM_FOC_SPLIT_DEFERRED`, ≈ 2 KiB SRAM) |
| Where the split lives (Claude) | Numerics in the cores (`foc_cycle_win()`, both cores, testable on the host), the interrupt mechanism in the power stage (window callback, store-only periods), wiring in `motor.c` (`on_window()`). `foc_cycle_step()` stays for N = 1, bit for bit |
| Build switch (Claude) | `CONFIG_PMSM_FOC_SPLIT` (default n; a `BUILD_ASSERT` asks for it with `control-divider` > 1): the split code costs SRAM under `CONFIG_PMSM_RAM_TEXT` even unused |
| Delay (Claude) | A pair from window w is written from the end of window w + 1; angle advance (1.5 N + delay)·T_PWM, one period more than unsplit at the same controller rate. The pair and set behind each sample follow from that pipeline |
| HF signal (user) | v_h unchanged (4.5 V on the nucleo): Δi per period is 1/N of the unsplit one at T_c; on the bench ≈ 13 % more angle noise at 36 / 18 kHz. N × v_h not allowed (build assertion v_h ≤ vbus-min / 4) |
| Excitation (Claude) | Window callback: `motor_excite_*` runs once per window (duty a window later; REVIEW_GUIDE R-29). Deferred: every period in the fast interrupt (gains from T_PWM) |
| Fixed-point-only MCUs (user, 2026-12-23) | A fixed-point-only MCU must run N = 2 at an inaudible rate at a cost near the unsplit 20 kHz cycle; a little accuracy may be given for it: `CONFIG_PMSM_FOC_FIXED_FAST` defaults to y (24-bit products, DSP saturation, −6..7 %; n keeps the exact 28-bit products, `*.exact` scenarios). The symmetric range (no `INT32_MIN`) stays |
| Rates on the nucleo (user, 2026-12-24) | Fixed: 36 / 18 / 18 kHz, app at `-O2` (`CONFIG_SPEED_OPTIMIZATIONS`), max duty 910 ‰ (`samples/motor_basic/boards/nucleo_c542rc_fixed_split.overlay`); replaces the v6 20 kHz row as the split reference (`nucleo_c542rc_fixed.overlay` stays for unsplit). Float split: 40 / 20 kHz (`nucleo_c542rc_split.overlay`); float unsplit stays at 36 kHz. Both split overlays enable the console UART's RX FIFO |

Not chosen (do not re-evaluate from scratch): 20 kHz PWM with sampling and duty update at peak and valley (with
low-side shunts the high sides conduct at the valley: no current to sample); the controller inside the ADC ISR
every second period (must then fit one PWM period); the deferred interrupt as the default (tag work per period,
the UART at the same kernel priority delays it, LOG.md "S4 Bench"); a batch fast path over the N samples (no
gain); cheaper exact rewrites of the fixed step (≤ −2 %, LOG.md "S4 Cheaper fixed slow path: tried"); allowing
`INT32_MIN` in the fast arithmetic (the core negates raw values; UBSan); fixed 40 / 20 kHz as the reference (87 %,
UART drops); float 72 / 36 kHz (does not fit); N × v_h (above vbus-min / 4).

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

Patents checked for position control (v3, 2026-12-01 and 2026-12-02):

Web searches (Google Patents, Justia, vendor docs), not a full search; Google Patents dates are estimates.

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
| US5730165A, US6466036B1 (charge-transfer sensing), US5650597 (synchronous rectifier), diode-pump capacitance meters (1960s) | Electrode charge into an integrating capacitor; demodulation in step with the excitation; diode pair + capacitor: mean current = C·ΔV·f | Expired / literature | Prior art for the housing front end (v4) |
| US10146363 | A supply-boosting charge pump enabled in step with a touch panel's drive | Active | **Keep the pump passive**: a rectifier of the sense signal, no switched pump synchronised to the PWM |
| US10213923 (Carbon Robotics) | Contact told from proximity by the rate of change of the measured capacitance | Active | **Do not classify contact vs proximity by the rate of change**: the detector compares the level with a reference |
| US10587213 (Fanuc), US10401415; US11841403B2, US12523232B2 (Scott Fetzer) | Leakage current of an inverter-driven motor from supply voltages; leakage-current CT for motor-failure warnings | Active | Different method and purpose: **no leakage or failure reporting** from the touch signal |
| Touch panels avoiding common-mode edges (e.g. US9927925) | Sense between the display's common-voltage edges | Active (various) | Opposite idea; no match for a touch on a motor housing excited by the inverter's common mode (search 2026-12-05, not an FTO). If the front end moves away from the passive tap + diode pump, search again |

## Module layout

```
west.yml                        # pins zephyr + hal_stm32 + cmsis_6
.devcontainer/                  # devcontainer.json, post-create.sh (west init/update, pyOCD pack)
zephyr/module.yml  CMakeLists.txt  Kconfig
include/pmsm/foc.h              # pure-C core API (no Zephyr deps); tiny transforms and HFI per-cycle parts inline
include/pmsm/foc_fixed.h        # v6: the fixed-point core, same names (per-unit Q3.28, foc_ang, foc_pos, gains)
include/pmsm/scale.h            # v6: per-unit bases from the devicetree, BUILD_ASSERT range checks
include/pmsm/motor.h            # public device API (motor_value: float SI or int32_t milli-SI)
include/pmsm/power_stage.h      # driver class API (raw counts, Q16 duties); power_stage_scale.h: count values from DT; power_stage_sim.h: sim extras (plant access, BRK, offsets);
                                # power_stage_stm32.h: STM32 extras (timing, aux ADC inputs, callback mask)
include/pmsm/plant.h            # plant model API (sim only)
include/pmsm/motors/fit1036.h   # FIT1036 + IHM16M1 parameters and bench corrections, once for C and DT
dts/common/pmsm/fit1036.dtsi    # FIT1036_DT_MOTOR, _HFI, _SALIENCY, _CORRECTIONS, IHM16M1_DT_SENSE_NOISE
lib/plant/                      # plant.c: pure-C PMSM + inverter (ideal, or with dead time), double precision (CONFIG_PMSM_PLANT)
lib/foc/                        # transforms.c (sincos, circle limit) svpwm.c pi.c gains.c foc.c (current loop) observer.c (+ duty history) pll.c
                                # hfi.c (square-wave injection; per-cycle parts inline in foc.h)
                                # cycle.c (per-cycle ISR part: faults, forced angle, HF split/blend/correction, angle select, turns;
                                #   v7: split cycle foc_cycle_fast/foc_cycle_slow with CONFIG_PMSM_FOC_SPLIT)
                                # seq.c (1 kHz sequencer: align/I-f or HF lock/polarity, speed loop; v3: position
                                #   loop, profile, feedforwards, speed observer, torque mode, detent fits and placement)
                                # harm.c (harmonics of the angle, Fourier fit)
                                # bridge.c (v5: dead-time and on-resistance model for the R estimator; thread, float only)
                                # resist.c (v5: R and psi from the voltage balance, Kalman on blocks; thread, float only)
lib/foc_fixed/                  # v6: the same files in integers, plus q.c (division, sqrt, atan2, gain ratios) and
                                # tables.c (quarter sine, generated by gen_tables.py); CONFIG_PMSM_FOC_FIXED
subsys/motor/                   # motor.c (device, ISR glue, thread, cmd/status (v7: window/pair) buffers, excitation and trace switching:
                                # no number types); motor_float.c / motor_fixed.c (DT -> core config, API conversions,
                                # excitation loop, still check) behind motor_num.h; motor_shell.c + motor_shell_{float,fixed}.c
drivers/power_stage/            # power_stage_sim.c, power_stage_stm32.c
dts/bindings/                   # vendor-prefixes.txt (pmsm); power-stage/pmsm-power-stage.yaml (common: control-divider), pmsm,sim-power-stage.yaml,
                                # pmsm,stm32-power-stage.yaml (child of the TIM node); motor/pmsm,motor.yaml
tests/lib/foc/                  # unit tests, test_nonfinite.c for every API function; shared bodies run on both
                                # cores through include/foc_test_{float,fixed}.h
tests/lib/foc_fixed/            # fixed-only tests: sequencer, harmonics, gains, HFI, closed cycle loops, test_extreme.c
tests/scale/                    # per-unit bases from a devicetree
tests/sim/                      # closed-loop scenarios on the plant (no devices); test_hfi_{cycle,start,robust}.c,
                                # test_low_speed.c (v2 baseline), test_position.c (v3 acceptance); drive.h on both
                                # cores (drive_fixed.c), sim.c suites float-only
tests/power_stage/              # sim power-stage driver: API contract + closed loop through the API
tests/touch/                    # double-tap detector of samples/motor_demo on synthetic and recorded bench traces
tests/demos/                    # integer applications of samples/motor_demo against double references
tests/motor/                    # device layer on sim power stage; hfi.overlay + test_hfi.c, test_position.c (pmsm.motor.hfi),
                                # test_excite.c, test_shell.c, test_trace.c
samples/motor_basic/            # shell sample (native_sim: align + I/f; nucleo: HFI, sounds, ps timing, trace)
samples/motor_demo/             # five button-selected applications on the pot (speed, position, multiturn, knob,
                                # zero friction), double tap on the housing (src/touch.c), sounds; doc/motor_demo.pdf
samples/common/sound/           # square-wave synth used as excitation source (motor_basic, motor_demo)
samples/power_stage_pwm/        # M5.1 scope check: fixed duties, debug pin per cycle (nucleo_c542rc)
samples/hfi_bench/              # v2/v3 bench: AS5600 reference (enc), HF sweeps (hfi), zero-speed starts/profiles,
                                # position tests, inertia, HF angle map and detent identification (zs)
scripts/                        # lint.sh, motor_trace.py, gen_timing_svg.py, gen_split_svg.py, gen_hfi_svg.py (docs/img), gen_demo_pdf.py
docs/                           # PLAN.md (current phase) DESIGN.md LOG.md FEATURES.md HARDWARE.md BRINGUP.md
                                # THEORY.md API.md INTEGRATION.md EXAMPLE_BOARD.md CONTRIBUTING.md REVIEW_GUIDE.md Doxyfile
```

### Power-stage API (`include/pmsm/power_stage.h`)

- `power_stage_calibrate_offsets(dev)` — thread, outputs off
- `power_stage_enable(dev)` (re-arms BRK; `-EIO` while BRK active), `power_stage_disable(dev)` (duty → 0.5); ISR-safe
- `power_stage_set_duty(dev, da, db, dc)` — Q16 `uint16_t` (duty = value / 65536, `POWER_STAGE_DUTY_HALF` = 32768 =
  zero voltage), clamped to [65536 − max_duty, max_duty], latched at the next update event (v6, F1: raw hardware
  units, so drivers need no float; the float core converts with `foc_duty_q16()`, NaN → 0.5)
- `power_stage_register_cb(dev, fn(dev, const struct power_stage_sample *, user), user)` with
  `power_stage_sample = {ia, ib, ic (int16_t counts, offset removed), vbus (uint16_t counts), flags}`;
  `POWER_STAGE_FLAG_BREAK` reports a hardware break.
  The callback runs every PWM period, outputs on or off; enable/disable switch the bridge only
- `power_stage_get_info(dev)` — `ts_ns`, `dead_time_ns`, `current_lsb_ua`, `vbus_lsb_uv` (value of one count),
  `max_duty` (Q16, sampling window), `duty_delay`, `control_div` (v7: DT `control-divider`, PWM periods per
  controller step). Count values as integer constant expressions from the DT: `include/pmsm/power_stage_scale.h`
- v7 split cycle (`control_div` N > 1), window callback: `power_stage_register_win_cb(dev, fn(dev, const struct
  power_stage_sample *s, unsigned int n, user), user)` and `power_stage_set_pair(dev, &pair)` (`struct
  power_stage_pair`: sets A and B, Q16 per phase). In periods 1..N−1 the driver stores the raw sample and writes the
  next set of the pair it holds; at the window's end it takes the pair last given, writes the duty, converts the N
  samples and calls the callback (oldest first; `POWER_STAGE_FLAG_SET_B` per sample says which set its period
  wrote). The callback may run past the next update event; the driver tolerates a late start of about one period
  (STM32 timing `late2`, `lost`). `-ENOTSUP` with N = 1. Deferred scheme (prototype):
  `power_stage_register_deferred(dev, fn(dev, user), user)` (`-ENOTSUP` without a vector) and
  `power_stage_pend_deferred(dev)` from the per-cycle callback; runs one priority below it, preempted by it; a pend
  while pending is merged (STM32: `interrupts` on the node, `NVIC_SetPendingIRQ`; sim: after the per-cycle callback,
  `power_stage_sim_deferred_delay()` for overrun tests)

STM32 impl: TIM1 centre-aligned, CH1–3 PWM mode 1 with preload, RCR = 1 so the update (and the
callback) falls on the counter peak = centre of the low-side window, duty_delay 1. No complementary
outputs or timer dead time: the STSPIN830 (MODE low) takes INx + ENx and inserts its own dead time;
ENx are GPIOs. OC4 → TRGO2 → ADC injected sequence (ia, ib, ic, vbus) with the JEOS IRQ (M5.2). BRK (M5.3,
`break-input`): BKIN = STSPIN830 EN/FAULT clears MOE in hardware (OSSI: outputs forced low); the ADC ISR polls
BIF, drops ENx and reports the break once; `enable` returns `-EIO` while BIF is set.

### Core algorithm per cycle (ISR)

(Split cycle, v7: the driver stores the samples and writes the A/B sets every period; the chain below runs once per
window of N periods in `foc_cycle_win()`, with the current checks on all N samples, see THEORY.md "Split cycle".)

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
- Fixed build (v6): the `*.fixed*` scenarios; the nucleo fixed build links no soft-float routine (`nm` on
  `zephyr.elf`: no `__aeabi_f*`, `__aeabi_d*`, `__addsf3` …).
- On target: shell commands; ISR ends before the next peak (`late` = 0) and runs < 80 % of the PWM period (`ps timing`).
  Split cycle (v7): `late2` = 0 and `lost` = 0, the window step within the window.
- v2 on target, against the AS5600 (`samples/hfi_bench`): `zs pol 72` (polarity right at every start position,
  motion before RUN < 5° mech), `zs prof` through zero and the blend region, hold at 0 by hand.
