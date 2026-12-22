# Bring-up: from simulation to a tuned sensorless drive

How this project went from an empty repository to a sensorless FOC drive spinning a real motor (and, in v2,
starting and reversing through zero speed), written as a
method to repeat on the next board, motor or MCU. Each stage below has the setup, what to measure, the
go/no-go criteria and what actually happened here (NUCLEO-C542RC + X-NUCLEO-IHM16M1 + DFRobot FIT1036, 12 V).
Details and raw numbers are in the engineering log [LOG.md](LOG.md); the pin map and board mods are in
[HARDWARE.md](HARDWARE.md).

## Principles

1. **Simulate first, with the same timing as the hardware.** Every algorithm ran closed loop on a motor model,
   with the real duty→sample delay, before any power was applied. Most control bugs were found there, cheaply.
2. **Add one risk per stage.** No motor before the PWM is verified; no motor before the sampling is verified;
   no spinning before the bridge is characterised and the hardware trip works. Each stage removes one unknown.
3. **Energy last, and limited.** Supply off for the PWM check, current-limited supply for everything else,
   low currents in the firmware, motor clamped down.
4. **Measure what the model assumes.** The controller is only as good as R, L, ψ, the delay and the bridge
   behaviour it believes in. Measure each, feed the numbers back into one parameter set, rerun the sim.
5. **Build the instruments into the firmware.** A debug pin, a timing counter, a trace buffer and a status
   command cost little and replace guessing. Every one of them found a bug here.
6. **Write down every finding** (the engineering log, [LOG.md](LOG.md)): numbers, the cause, the fix. Half of this document is
   that log, reordered.

## Equipment

| Item | Used for |
|---|---|
| Lab supply with adjustable current limit | Everything with power. Set 12 V / 1.5 A here; the limit is the last line of defence |
| Oscilloscope, 2 channels, ≥ 50 MHz (a handheld 70 MHz unit was enough) | PWM alignment, ADC trigger, dead time, BEMF |
| Multimeter | Winding resistance, line voltages with a DC current, supply checks |
| Signal generator (or the scope's AWG), a few hundred mV at 1 kHz | Inductance without an LCR meter |
| Debug probe with SWD (on-board ST-LINK) + pyOCD | Flash, read registers and RAM while running |
| A clamp or vice for the motor | The rotor jumps during align and when tuning goes wrong |

---

## Stage 0: simulation and tests (no hardware)

**Goal:** a drive that works on a model with the hardware's timing, so the hardware stages only have to find
hardware problems.

- **Math core in plain C** (`lib/foc/`, no RTOS includes): transforms, SVPWM, PI with anti-windup, gains from
  motor parameters, observer, PLL, per-cycle controller and startup sequencer. Unit-testable on the host.
- **Plant model** (`lib/plant/`): surface PMSM in dq, double precision, RK4 sub-steps, inverter voltage
  held constant in the stationary frame over a period, and the **duty→sample delay as a FIFO** (the duty
  written now acts one period later, as with preload + update at the counter peak).
- **Drive harness** (`tests/sim/src/drive.c`): the per-cycle part every PWM period, the sequencer every
  20 periods, exchanging the same command/status structs the firmware uses. Deterministic: no threads.
- **Scenarios in CI**: current steps, speed and load steps, start from any rotor angle in both directions,
  parameter errors (Rs, Ls ±30 %), faults (over-current via injected offsets, NaN, under-voltage), noise.
- **Non-finite policy**: every function that keeps state or produces duties gets NaN, ±Inf, ±FLT_MAX and
  subnormals on every argument. A NaN speed once made the inverse Park use angle 0.
- **Simulated power stage** behind the real driver API, so the device layer, shell and sample run on the host
  before the STM32 driver exists.

**What the sim found here** (each would have been a confusing hardware session):

| Finding | Fix |
|---|---|
| PLL locked into a period-2 limit cycle when the sign came from its own output | Sign from the integrator |
| PLL pulled in slowly from a wrong-sign speed | Frequency aid (EMF rotation per step in the PLL frame) |
| A one-step align leaves a rotor 180° off where it is; I/f then ran with the PLL 180° off | Two-step align (turn the vector 90° in the third quarter) |
| In I/f an Rs error reads as EMF (ΔR·i_d); with Rs +30 % and handover at 15 rad/s the motor ran backwards | Handover where ω·ψ clearly exceeds R·i_start (30 rad/s here) |
| A wrong duty delay is invisible in the observer residual at constant speed | Verify the delay on the scope (stage 2), not via the observer |

**Go/no-go:** all scenarios pass, including under ASan/UBSan (`scripts/lint.sh`).

## Stage 1: board preparation (no power)

**Goal:** every signal reaches exactly one MCU pin, configured the way the firmware expects.

1. Map every power-board signal to the MCU pin **through both schematics** (power board and MCU board),
   including solder bridges and 0 Ω links. Expansion boards serve several MCU families, so one connector
   position often lands on two pins.
2. Remove links that put a signal on a second, conflicting pin. Here: R34 (phase W onto PA7, the same ADC
   input as phase V), R35 (EN/FAULT onto the USB D− pin), R42 (optional).
3. Check the board's default devicetree for peripherals on your pins: the Nucleo enabled USART1 on two bridge
   enables and SPI1 on the debug pin; the overlay disables both.
4. Check MCU-specific pin muxing: on the C542, ADC inputs 6 and 7 come up on PA6/PA7 and need a remap to
   PB0/PB1 (`adc-pin-remap`). This one was only found in stage 3, from wrong offsets.
5. Set the power board's jumpers for the topology (3 shunts, op-amp gain/offset, internal current limiter off).

**Go/no-go:** a pin table in HARDWARE.md with source references, every duplicated net listed and handled.

## Stage 2: PWM without motor, supply off (M5.1)

**Setup:** power board stacked, **no motor, supply off**. Firmware: `samples/power_stage_pwm`, which sets fixed
duties (25 % / 45↔55 % / 75 %), toggles a debug pin in the per-cycle callback and keeps the bridge disabled.

| Measure | How | Expected (20 kHz) | Here |
|---|---|---|---|
| Frequency | Any PWM pin | 50 µs period | 50 µs |
| Duties | PA8/PA9/PA10 high time | 12.5 / 25 / 37.5 µs | as expected |
| Centre alignment | All pulses on one screen | All centred on the same instant | centred |
| Update at the counter peak | Timer registers (CNT, DIR) via the debugger at the first update, debug pin vs pulse centre | Update on the peak, callback just after it | **valley** at first (bug) |
| Duty delay | Debug pin high = the wider duty was written; see which period gets it | Exactly one period later | one period |

**Found here:** loading the repetition counter with 1 put every update on the **valley**, not the peak (the
first overflow only decrements it). Fix: load 0 with the software update, then preload 1. The driver now checks
the first update's direction at init and refuses to start otherwise: put such checks in the driver, so a wrong
register sequence fails loudly instead of halving your timing margin.

**Go/no-go:** frequency, duties, alignment and update instant as designed; init check passes.

## Stage 3: sampling and offsets, supply on, no motor (M5.2)

**Setup:** still **no motor**; supply 12 V with a low current limit (0.3 A). The timer triggers the ADC
(channel 4 compare → TRGO2 → injected sequence ia, ib, ic, vbus) shortly before the peak.

| Measure | How | Expected | Here |
|---|---|---|---|
| Trigger instant | Route channel 4 to a pin, scope it with the PWM | Conversions centred on the peak, inside the low-side window | 0.65 µs before the peak, centred |
| Current offsets | Average the raw ADC counts with the bridge off | Amplifier mid-point (1.558 V here) on all phases | 1.40 / 1.28 V on two phases first, then 1.559 / 1.580 / 1.563 V |
| Offset noise | Min/max over 0.5 s | A few counts | ±4 counts (±6 mA) |
| Bus voltage | Against the supply | Within the divider tolerance | 12.10 V at 12 V |
| Callback latency | Timer counter at callback entry (ticks after the peak) | A few µs | 11–16 µs first, then 3.3 µs |
| Bridge on, no load | Scope OUTx | 0 ↔ V_bus with the set duties | as expected |

**Found here:**
- Two phases read nonsense offsets: the ADC inputs were still on their default pins (stage 1, item 4).
  Wrong offsets on some phases, right on others, point at pin muxing, not at the amplifier.
- The callback started 11–16 µs after the peak because the sample had no FPU enabled, so the driver's float
  conversion ran in soft-float. The driver now selects the FPU itself.

**Go/no-go:** all offsets within a few % of nominal; calibration accepts them; the bus voltage is right.

## Stage 4: measure the motor (passive)

Without the controller. These numbers decide the gains, the observer and the startup.

| Parameter | Method | FIT1036 |
|---|---|---|
| Rs | DMM line-to-line on all three pairs, halve. Equal pairs also confirm the windings | 3.8 / 3.9 / 3.9 Ω → 1.93 Ω |
| Ls | Small sine (30 mV pp at 1 kHz) line-to-line, measure the current: \|Z\| = V/I, X = √(Z² − R²), L = X/(2πf), halve | 1.27 mH → 0.63 mH |
| ψ | Turn the rotor by hand, scope one line-to-line voltage: E_ph,peak = V_pp/(2√3), ψ = E/ω_e with ω_e = 2π/period | 16 V pp at 13 ms → 9.6 mWb |
| Shape of the EMF | Same shot: a clean sine means PMSM behaviour; visible flattening means harmonics (see stage 9) | looked sinusoidal; 5th/7th found later |
| Inertia | Estimate from the rotor geometry; measure later from a speed step at known i_q | 6e-6 kg·m² (estimate) |

The datasheet values were off by up to 2× (wiki: 4.8 / 7.2 Ω). Cross-check: predicted no-load speed at the
rated voltage (1260 rpm at 24 V vs DFRobot's 1100).

## Stage 5: the bridge with a small DC current (M5.2)

**Goal:** the bridge's dead time and resistance as the controller sees them, with a current small enough to be
harmless.

**Setup:** motor connected, supply 12 V, current limit set. Fixed duties 50 / 47 / 53 % (one phase at the
mean, two ±3 % around it): 0.72 V across two windings, about 0.2 A. `CONFIG_SAMPLE_DC_CURRENT` in
`samples/power_stage_pwm`.

| Measure | How | Here |
|---|---|---|
| Edge delays without load | Scope PWM input vs bridge output, 200 ns/div, both edges | ↑ 540 ns, ↓ 290 ns: every pulse 250 ns short (same on all legs, cancels between phases) |
| Edge delays with current | Same, with current flowing into the leg | ↑ 370 ns, ↓ 280 ns: the current clamps the node during break-before-make, pulse 160 ns longer |
| Line voltages | DMM between phases, with and without the motor | 0.360 / 0.723 V without (ideal 0.363 / 0.726), 0.244 / 0.495 V with |
| Current | Console | 0.13 A, so 0.495 V / 0.13 A = 3.8 Ω = 2·Rs ✓ |

**Result:** each loaded leg loses ≈ 0.115 V against the ideal: ≈ 40 mV dead time + ≈ 75 mV resistive. So
**≈ 0.6 Ω per leg** (switch on-resistance + shunt) sits in series with the winding. The controller computes
voltages from duties, so it sees **Rs + 0.6 Ω = 2.53 Ω**, not 1.93 Ω. This matters most at low speed, where
R·i competes with the EMF (startup).

## Stage 6: hardware protection (M5.3)

**Goal:** an over-current or over-temperature in the gate driver switches the PWM off in hardware, and the
firmware notices.

The STSPIN830's open-drain EN/FAULT goes to the timer's break input (BKIN): the break clears the outputs within
nanoseconds without software; the ADC interrupt polls the break flag every period and reports it once; enable
refuses while the input is active.

**Test, without a motor** (the default duties would drive a large current through it):

1. Enable the bridge → enabled.
2. Touch EN/FAULT to GND briefly (it is open-drain with a pull-up, so this is safe) → one "hardware break"
   report, PWM pins low, the driver's fault LED blinks.
3. Hold it low, try to enable → refused (−EIO).
4. Release, enable → works again.

Also read back the break configuration registers once (polarity, filter, output idle state, pin mux): a
break input enabled without the pin muxed sees a constant level and latches forever.

## Stage 7: one parameter set, back to the sim (M5.4a)

Put the measured values in **one** place (`include/pmsm/motors/fit1036.h` for C,
`dts/common/pmsm/fit1036.dtsi` for the devicetree) and make every test, sim and overlay use it. Here ~12 copies
of the old estimates were replaced. Then rerun everything and recheck the decisions that depend on them:

| Check | Formula | Here |
|---|---|---|
| Current PI | Kp = L·ω_c, Ki = R·ω_c; bandwidth ≤ f_PWM/20 | 500 Hz: Kp 1.98 V/A, Ki 7.9 kV/(A·s), τ = 0.25 ms |
| Handover margin | p·ψ·ω_handover vs R·i_start | 3.17 V vs 2.53 V at 1 A (1.25×; 2.5× at 0.5 A) |
| Voltage limit | ω_max = v_max/(p·ψ), v_max = (2·d_max − 1)·V_bus/√3 | 118 rad/s at 24 V, ≈ 560 rpm at 12 V |
| Kt | 1.5·p·ψ | 0.158 Nm/A |

Tests that encoded the old voltage limit failed and were moved; that is the point of rerunning them.

## Stage 8: first spin on a current-limited supply (M5.4)

**Setup:** motor **clamped**, supply 12 V with a 1.5 A limit. Firmware limits deliberately low
(`samples/motor_basic/boards/nucleo_c542rc.overlay`):

| Setting | Value | Why |
|---|---|---|
| start-current (align, I/f) | 0.5 A | Enough torque unloaded; handover margin 2.5× |
| max-current | 0.8 A | Well below the supply limit |
| trip-current | 2 A | Below the gate driver's own 3 A trip |
| vbus-min | 9 V | 12 V supply |
| max-speed | 500 rpm | Below the 12 V voltage limit (≈ 560 rpm) |

**Sequence:**
1. `motor status` with the supply off → STOP, bus ≈ 0 V. Supply on → bus ≈ 12 V.
2. `motor start 400`: offset calibration, 0.1 s align (rotor jumps to position), I/f ramp to 290 rpm,
   handover, closed loop. Watch the supply current (it stays at a few tens of mA unloaded).
3. `motor status` a few times: speed near the reference, EMF ≈ p·ψ·ω, i_q small and positive.
4. `motor stop`, `motor start -400` (other direction).
5. **Repeat from a cold boot with the supply off first**, then on, then start.

**Found here:** step 5 failed with a "break" fault. Booting with the supply off holds EN/FAULT low (driver
under-voltage), so the break latched and the outputs stayed off. On start, enable set the main output bit and
read it back immediately, but the bit takes a few timer clocks to set; the read said "off", enable returned an
error and the motor reported it as a break. Booting with the supply on hid it (the bit was already set).
Found with temporary counters read over SWD, fixed with a bounded poll. **Test both power-up orders.**

Result: smooth closed loop at 400 rpm in both directions, 0.03 A from the supply, EMF 4.5–4.7 V (≈ 410 rpm by ψ:
the measured ψ fits).

## Stage 9: interrupt timing (M5.5)

**Goal:** the per-cycle work fits with margin. Budget here: < 50 % of the 50 µs period (since 2026-12-02: end before
the next peak, `late` = 0, and < 80 % of the period; see the zero-latency note below).

Two numbers per interrupt, built into the driver (`CONFIG_PMSM_POWER_STAGE_STM32_TIMING`, shell `ps timing`):
- **entry**: timer ticks after the counter peak at interrupt entry (latency + jitter);
- **run**: CPU cycle counter (DWT) from entry to exit, callback included.

| | Entry after the peak | Run | Latest end |
|---|---|---|---|
| Stopped | 1.9–11.2 µs | ≤ 7.6 µs (15 %) | 17 µs |
| Running 400 rpm | 1.9–13.5 µs | mean 14 µs, max 18–20 µs (37–40 %) | 29 µs |
| With the 60° speed average (stage 10) | 1.9–13.5 µs | mean 16 µs, max 20.6 µs (41 %) | 32 µs |

The next duty is only latched at the next peak, so ending by 32 µs still leaves 18 µs. The entry jitter (other
interrupts, kernel critical sections) is the larger share; a zero-latency interrupt removes it
(`CONFIG_PMSM_POWER_STAGE_STM32_ZLI`, default y). With it, `irq_lock()` no longer keeps the callback out: data shared
with it is guarded by masking the ADC line (`power_stage_stm32_cb_mask()`). `ps timing` also counts `late` interrupts
(ended after the next peak, from the timer update flag); any non-zero count means the duty was applied a period late.

**Found here:** the run time read 0 at first: pyOCD switches the cycle counter off again when it detaches after
flashing. The readout now re-enables it and warns that that window is invalid.

**Split cycle** (`control-divider` > 1): `ps timing` adds the deferred callback (the controller): run time (wall
clock, ADC preemptions included), latest **end after its pend**, and **over** (pended again while still pending or
running; must be 0). The end must stay below N periods. Stopped, fixed build, 40 kHz, N = 2: ADC run 7.6 µs,
deferred run 4.3 µs, end ≤ 17.8 µs of 50 µs, over 0.

**Found here:** the first split build read ADC run 12 µs, deferred 22 µs and ~2 % overruns, at standstill. A struct
assignment of the window (sized for divider 8, ~200 B) compiles to picolibc's byte-wise `memcpy()`, which runs from
flash: about 12 µs per copy, once in each path. Check hot RAM code for calls into flash (`__*_veneer` in the
disassembly).

## Stage 10: signal quality — trace, spectrum, cause, fix

**Symptom:** `motor status` at 400 rpm showed the speed anywhere from 355 to 462 rpm, while the EMF magnitude
stayed within ±2 %. Snapshots cannot tell noise from oscillation; a trace can.

### The instrument

`CONFIG_PMSM_MOTOR_TRACE`: the motor interrupt stores PLL speed, fed-back speed, EMF magnitude, i_d and i_q
every n-th cycle into a RAM buffer (1024 samples, 28 KB). `motor trace <n>` arms it and prints the address.
With the motor **stopped** (reading halts the core briefly), pyOCD's `savemem` copies the buffer, and numpy
gives the spectrum. [scripts/motor_trace.py](../scripts/motor_trace.py) does both:

```sh
scripts/motor_trace.py capture --rpm 400 --div 10 -o t400.bin   # serial port must be free
scripts/motor_trace.py analyse t400.bin t300.bin t500.bin --div 10 --psi 0.0096
```

`--div 4` (5 kHz, 0.2 s) resolves up to 2.5 kHz; `--div 10` (2 kHz, 0.5 s) gives 2 Hz resolution for lines
close together. The analysis reports the amplitude at exact multiples of the electrical frequency f_e and the
mechanical frequency f_m, not just FFT bins.

### Reading a spectrum: frequency says where, scaling with speed says what

Take traces at **three speeds** and convert each line to an angle wobble (Δθ ≈ speed ripple / (k·ω_e) for a
line at k·f_e) or to a relative EMF ripple:

| Line | Typical cause | How it scales |
|---|---|---|
| f_e | Current-sense offset (DC in αβ), unequal DC voltage per leg | Offset: with current; voltage: constant V, so falling relative to the EMF |
| 2·f_e | Phase imbalance: unequal current-sense gains, unequal back-EMF per phase, saliency | Sensor gain: with current. Motor imbalance: constant relative EMF ripple |
| 6·f_e (and 12·f_e) | 5th/7th harmonics: **back-EMF shape** or **dead time** | Back-EMF: constant angle wobble at any speed. Dead time: constant volts, so the wobble falls as 1/speed |
| slots·f_m | Stator slotting (here 24 slots: 24·f_m = 2·f_e + 2·f_m) | Constant relative EMF ripple; no mirror line at 2·f_e − 2·f_m |
| f_m, 2·f_m | Rotor eccentricity, mechanical load per revolution | Mechanical |
| Low frequency, not locked to speed | Speed-loop hunting (inertia/gains) | Changes with the speed bandwidth, not the speed |

Then check whether the motion is **real**: a torque ripple ΔT at frequency f moves the rotor by
ΔT/(J·2πf). Here 5 mNm at 440 Hz on 6e-6 kg·m² is ≈ 3 rpm, against 65 rpm in the estimate, and the EMF
magnitude barely moved: an estimator artefact, not a speed oscillation.

### What it found here

| Line (at 300 / 400 / 500 rpm) | PLL speed ripple | Diagnosis |
|---|---|---|
| 6·f_e (330 / 440 / 550 Hz) | 42 / 65 / 72 rpm, i.e. a constant ≈ 1.35° angle wobble | 5th/7th harmonics of the FIT1036's back-EMF (concentrated windings). Dead time would fall with speed |
| 24·f_m (120 / 160 / 200 Hz) | 9–13 rpm, EMF ripple 2.0–2.2 % constant | The 24 stator slots |
| exactly 2·f_e (110 / 147 / 183 Hz) | 14 / 11 / 10 rpm, EMF 3.0 / 1.4 / 0.8 % | Open (falls with speed; per-phase current-gain mismatch is the main suspect) |
| f_e, f_m, 2·f_m | < 1 rpm | No offset, eccentricity or load problem |

### The fixes, and how they were validated

1. **The cause of the visible spread:** the speed loop (1 kHz) used the PLL output of a single cycle out of
   every twenty. The PLL output contains Kp × the angle error of that cycle, so whatever wobbles the angle
   lands in the speed feedback, aliased.
2. **First fix, against white noise:** a first-order low-pass on the PLL speed in the interrupt. Reproduced in
   the sim by adding current-sense noise; 5× less feedback noise. On hardware it only halved the spread,
   because the dominant line (6·f_e) was above its corner. The trace showed why.
3. **Second fix, against the harmonic:** average the PLL speed over exactly **60° electrical**, a window
   synchronous to the angle, which cancels 6·f_e and its multiples at any speed: speed = (θ[k] − θ[k−x])/(x·T_s)
   from a ring of PLL angles, x fractional and derived from the speed (`speed-average-degrees`). To validate it,
   the **plant got 5th/7th flux harmonics** (`psi5`, `psi7`), sized to match the hardware trace; in the sim the
   fed-back ripple dropped 2.8 → 0.002 rad/s. The low-pass on top added too much delay for the load-step test
   and is now off by default.
4. **Hardware result at 400 rpm:** fed-back speed standard deviation 29 → 9 rpm, the 6·f_e line gone. The
   remaining ≈ 2 % is the slot line and the open 2·f_e line, which no short window can cancel. Left for v1,
   with follow-ups in [FEATURES.md](FEATURES.md).

General lesson: **reproduce a hardware effect in the plant before fixing it**. The sim then proves the fix,
keeps it from regressing, and shows its cost (here: the load-step test caught the extra delay).

## Stage 11: reference encoder (v2, Z1.1)

**Setup:** the AS5600 on the motor (I2C1, 3V3), `samples/hfi_bench`, motor connected, 24 V. The encoder is a
reference for the bench, never in the loop.

1. **Magnet and gap:** `enc watch` prints AGC, magnitude, its 2 s min..max and the status every 250 ms. Status must
   be `ok` (not "too weak"); turn the rotor by hand: a magnitude swing of a few % or less means the chip is on the
   axis. Here the stock spacers (≈ 2 mm) were too far; ≈ 1 mm gave status ok and magnitude ≈ 2100 (from ≈ 975),
   centred to ≤ 1 % swing with the play of the mounting holes. The upstream Zephyr driver refuses to read while the
   status is weak, so the sample reads RAW ANGLE directly.
2. **Rate and noise:** `enc rate`, `enc noise` with the bridge off and with `drive hold 0 0` (PWM on, no current).
   Here: 140 µs per read at 400 kHz; σ below one count (≤ 0.5° el even with the fastest filter), PWM adds nothing.
3. **Offset:** not from one align. The rotor stops where the hold torque balances cogging and friction, a few
   degrees off: three single aligns spread by 9° el. `enc map` holds 120 points per turn in both directions and
   averages them: offset repeatable to 0.02° el, plus a correction for the encoder's own error (≈ 4° el at 2 per
   turn here).
4. **Run the map at two currents.** Encoder errors stay the same; anything mechanical (cogging, friction, detent
   torque) doubles at half the current. Here it found a detent torque of 8 mNm at 2 per electrical period, the
   likely cause of the 2·f_e speed ripple of stage 10, which a running-motor spectrum could not explain.

## Stage 12: HF response — is the motor salient? (v2, Z1.2)

**Setup:** stage 11 done (calibrated encoder), `samples/hfi_bench`, 24 V. First the sim: the native_sim build checks
itself against the round-rotor plant (step = V_h·T_s/L_s within 1 %, k_s ≈ 0), which proves the sign pairing of
sample differences and injection before any hardware run.

1. **Sweep the injection axis, not the rotor:** `hfi sweep 2000` holds ±2 V along 36 axes over one electrical turn,
   100 ms each, rotor still. The fit gives L_d, L_q, k_s, the low-L axis against the encoder d axis, and the angle
   noise from 1 ms of averaging. Repeat at 1 and 4 V (noise ∝ 1/V_h) and with ±0.3 A on d.
2. **Polarity:** `hfi pol 2000 250 500 800`: injection on d with ±I_p on d. Saturation saliency shows as a lower L_d
   with +I_p than with −I_p.
3. **Cross-saturation:** sweeps with i_q up to the max current, rotor clamped (it makes torque); the axis shift per A.
4. **Prove it is the rotor:** `hfi turn 12` with the rotor free. The low-L axis must stay on the encoder d axis at
   every rotor position; a stator-fixed artefact (current-gain mismatch, phase asymmetry) would stay put instead.

Here: k_s 26 % (L_d 0.47, L_q 0.81 mH) where a surface-magnet gimbal motor was expected to be nearly round — the
magnet flux saturates the iron along d. Noise 0.35° el from 1 ms at 2 V, polarity contrast 4–14 % at 0.25–0.8 A,
≈ 9° el axis shift per A of i_q, axis within ±7° el of the encoder over a turn, k_s 22–36 % with position.

## Stage 13: zero-speed start against the encoder (v2, Z5.1)

**Setup:** stages 11–12 done, `samples/hfi_bench`, 24 V, rotor free. The bench runs the library's controller and
sequencer (`zs ...`), the encoder only watches.

1. **One start first:** `zs start 0`, `zs status` shows the state, the polarity ratio and the PLL angle against the
   encoder. Here: RUN, ratio 1.12, 5° el off.
2. **Many positions:** `zs pol 36` (then 72) holds the rotor at positions spread over one mechanical turn, releases
   it into the detent, and starts from each. Pass: every polarity right, motion before RUN < 5° mech.
3. **Split the motion by phase** (release settling, HF lock, polarity test) before changing anything. Here the motion
   came from the polarity bias: it makes torque wherever the HF axis is off the magnet axis (a few degrees on this
   motor), which the sim plant cannot show. Shortening the time under bias fixed it (5 ms windows); lowering the
   bias did too, but lost contrast at the weakest rotor position.
4. **The polarity contrast depends on the rotor position:** one spot (near 180° el here) had 2 %, the rest ≥ 4.5 %.
   Run enough positions to find it, and keep the bias where that spot stays well above the 1 % threshold.

Here: 72/72 correct, angle error +2 ± 4° el (the HF axis offset), motion ≤ 3° mech, RUN 66 ms after the start.

5. **Through zero and by hand** (Z5.2): `zs prof 100 -100 300 -300 0` logs PLL against encoder every 10 ms; set a
   fast encoder filter first and expect a direction-antisymmetric error from the sampling offset (subtract it
   by averaging the two directions). Then `zs prof 0 0 0 0 0` and twist the rotor by hand up to the current limit:
   the lock must hold. Here: no fault, error −13…+10° el at ±0.8 A.

## Stage 14: injection amplitude and interrupt timing with HFI (v2, Z5.3)

**Setup:** stage 13 done, `samples/motor_basic` with `zero-speed = "hfi"` (or `zs` in hfi_bench), 24 V.

1. **V_h by ear and by angle noise:** at standstill, step `hfi-voltage-millivolts` (hfi_bench: `zs vh <mV>`) and
   log the PLL angle against the encoder. Angle noise falls as 1/V_h, the 10 kHz tone rises with it. Here: σ 1.34 /
   0.92 / 0.72 / 0.47° el at 1 / 1.5 / 2 / 3 V; 1.5 V was no louder than 1 V, 2 V and up annoying. Check that the
   polarity ratio noise at the chosen V_h stays well below the weakest contrast of stage 13 (here 0.2 % vs 2.2 %).
2. **Timing as in stage 9**, at 0 rpm, in the blend region and above hfi-off: `ps timing` (3 s windows). HFI adds
   ≈ 2.3 µs here and costs the same in all regions (everything is computed every cycle).
3. **Look at the max, not the mean, and find what makes it.** Here the max was 25.8 µs (52 %) against a mean of
   21.4 µs. A DWT window around `foc_cycle_step` alone showed the tail: 2400 cycles normally, up to 2940 after thread
   code (shell, log, motor thread) had evicted the ISR from the direct-mapped instruction cache. Running the per-cycle
   code from SRAM (`CONFIG_PMSM_RAM_TEXT`) removed it: max 20.6 µs (41 %), mean − max < 0.5 µs.

Here: 1.5 V default; 41 % of the period with HFI, end ≤ 32.5 µs after the peak.

## Stage 15: inertia, before tuning any speed loop (v3, P4.2)

**Setup:** HFI start works (stage 13), encoder on (stage 11), rotor free, 24 V.

The speed-PI gains are J·ω_c/K_t: a wrong inertia in the devicetree scales every "bandwidth" by the same factor. Here
the estimate (6e-6 kg·m², from the rotor ring) was 4× too small, so all bench speed loops ran at a quarter of their
nominal bandwidth; tuning on top of that hid the error, and correcting J later made the tuned gains loud.

1. `zs inertia <mA> 120` (hfi_bench): from rest a constant i_q, encoder every ≈ 0.5 ms, ω² fitted against the angle
   over whole detent periods (the detent does no net work over a period, a short torque step would see it).
2. Two or more currents above the breakaway (here ≥ 100 mA; 50 mA did not move the rotor out of the detent), both
   directions: J = 2·K_t·Δi_q / Δslope, the offset gives the friction. Here 12 runs at ±100/150/200 mA: J = 2.4e-5
   kg·m², 3 % residual, 8–9 mNm effective friction.
3. Put J into the motor parameters, then rerun the sim and the tests: everything that depends on the dynamics moves.

## Stage 16: position loop on the bench (v3, P4)

**Setup:** stage 15 done, `samples/hfi_bench` (`zs`), someone listening at the motor.

1. **Gains by ear and by the i_q noise at hold** (`zs gains <speed> <pos> <J nano>`, `zs hold 2`, i_q column): step
   the speed bandwidth up from low; stop where the motor gets audible. Here: 25 Hz speed under 20 Hz position quiet
   (i_q sd 0.03 A), 30 Hz audible (0.05 A), 75 Hz loud. The sim did not predict this (it allows ≈ 150 Hz).
   **Hiss at hold** (LOG.md, hold hiss): record i_q at hold (`motor trace 9`, `motor trace dump`, needs
   `CONFIG_PMSM_MOTOR_TRACE`) and step the levers one at a time: `hfi-voltage-millivolts` (angle noise ∝ 1/V_h),
   `motor filter <hz>` (3–4 × the speed bandwidth) and `motor gains <speed> <pos>`. Here: 20 mA → 3.8 mA with 4.5 V
   and 70 Hz. Check every combination in the sim's snap-back, load-step and low-speed scenarios before keeping it.
2. **Acceptance runs** against the encoder: `zs step ±90` (overshoot, settling), `zs rep 20` (0 → ±10 turns → 0,
   every return against the start: here within 0.11°, no trend), `zs slow ±1 30` and `zs slow ±30 10` (lag spread
   split into control and estimate error), and `zs hold 20` while turning the rotor by hand (here 3.09 turns, back to
   0.00°). Positions from the raw encoder counts cancel the encoder's error on returns to the same place.
3. **Detent feedforward:** `zs detent 5` identifies the 2- and 4-per-period detent from i_q at constant speed (here
   8.1 mNm, as the encoder map); compare `zs slow` before and after (here 30 rpm 3.8 → 3.0°).

Check the supply and the encoder before each session: an under-voltage fault at the first start (bus 0 V) and "I2C
error" on every encoder read both happened here and looked like software problems at first.

## Stage 17: housing touch front end (v4, T1–T3)

**Setup:** `samples/motor_demo` running, the add-on front end on PA4 ([HARDWARE.md](HARDWARE.md#housing-touch-front-end-v4-prototype)),
24 V, laptop charger plugged in (earth for AC through its Y-capacitor), drive holding.

1. **Before connecting:** PA4 free on both boards (CN7-32, R39 on the IHM16M1 not fitted), no other load on the pin.
2. **Scope on N, then on P.** N must be a flat DC level (predicted from V_out = k(ΔV_h − 2V_f)/(1 + k)); a copy of
   the housing steps at N means C_L or D2 is not connected. Here: 1.56–1.62 V released, ±2 mV over 60 s; light
   touch −8 %, grip −19 %, a hand nearby −2.5 %. A ×1 probe (1 MΩ) on N lowers it by ≈ 4 %; a probe on the housing
   adds ≈ 15 pF to the divider, so measure the swing once and then take the probe off.
3. **At the ADC** (`demo touch`): level, noise per sample and on the 20 ms mean, the loop's real step time (here
   1.21–1.32 ms, not 1 ms: size the mean in time, not samples).
4. **Without R_m first, then with it** if the level moves with the motor: without R_m the level depended on the
   rotor angle (1.5 % at a 69 ms period) and rose 8 % at 0.8 A, because the pump rectified the edge ringing; with
   22 kΩ the spread fell to 0.3 % and the noise per sample to a quarter. Check with sounds up to the current limit
   (motor stopped, no hand) and speed steps.
5. **Record before tuning** (`demo touch log <s>`, `scripts/touch_log.py`): a play recording without the gesture
   (all applications, hands on and around the motor, the rotor turned by hand) and one with valid gestures, counted
   by the user. Tune on both and replay them as tests (`tests/touch`); the false events came from a hand turning
   the rotor (rhythmic grips 195–400 ms apart), not from noise: timing and the i_q gate separated them, not depth.
6. Rebuild the host replay from the sources before comparing it with the firmware: a stale build showed 43 events
   against the firmware's 57 and cost a detour.

## Checklist for the next project

| # | Stage | Power | Go/no-go |
|---|---|---|---|
| 0 | Sim + tests with the real delay | — | All scenarios, sanitizers, non-finite cases pass |
| 1 | Pin audit, board mods, jumpers | — | Every net on one pin; duplicates handled; MCU pin muxing checked |
| 2 | PWM, debug pin | Supply off, no motor | Frequency, duties, centre alignment, update instant, one-period delay |
| 3 | ADC trigger, offsets, bus voltage, callback latency | Low limit, no motor | Offsets ≈ nominal on all phases; latency a few µs |
| 4 | Rs, Ls, ψ, EMF shape | Passive | Three equal line pairs; predicted speed vs datasheet |
| 5 | Dead time and bridge resistance (small DC current) | Current limit | Edge delays with/without load; R_effective = Rs + R_leg |
| 6 | Hardware trip | Supply on, no motor | Trip, refuse while held, re-enable after release; registers read back |
| 7 | One parameter set; rerun sim | — | Handover margin, voltage limit, gains rechecked |
| 8 | First spin, low limits, clamped | 12 V, 1.5 A limit | Both directions; both power-up orders; EMF matches ψ |
| 9 | Interrupt timing | Running | End before the next latch (`late` = 0); max run time < 80 % of the period |
| 10 | Trace + spectrum at three speeds | Running | Every line explained (where, how it scales, real or estimated) |
| 11 | Reference encoder: gap, noise, offset map at two currents | 24 V, motor held | Status ok, offset from a map (not one align) |
| 12 | HF sweep, polarity, cross-saturation, rotor-fixed check | 24 V, rotor clamped / free | \|k_s\| ≥ a few %, low-L axis follows the rotor, contrast with ±i_d |
| 13 | Zero-speed starts at ≥ 36 positions, through zero, by hand | 24 V, rotor free | Every polarity right, motion < 5° mech, lock holds at the current limit |
| 14 | V_h by ear and noise; timing with HFI | Running | Angle noise acceptable, tone tolerable; `late` = 0, max run < 80 % |
| 15 | Inertia from torque steps (ω² vs angle, two currents) | 24 V, rotor free | J and friction consistent over currents and directions; in DT before tuning |
| 16 | Position loop: gains by ear, steps, repeatability, hand test, low speed | 24 V, rotor free | Quiet at hold; returns to the same place; snap back from turns |
| 17 | Housing touch: scope on N, level at the ADC, against current and angle; recordings | 24 V, earth for AC | Flat level, touch ≫ noise; no change with current; tuned on recordings with and without the gesture |

Firmware instruments worth having from day one: a debug pin per cycle, the per-cycle timing counters, a trace
buffer readable over SWD, a status command showing both raw and filtered estimates, and a built-in check of
every timer configuration assumption at init.

## Pitfalls collected along the way

- A serial monitor (e.g. a VS Code extension) holding the console port silently swallows shell commands; after it
  lets go, the shell may need a reset.
- Reading RAM with the core halted is fine with the motor stopped, but never while it runs: the PWM keeps the
  last duty.
- Register writes that take effect a few clocks later (main output enable, break polarity) read back stale
  immediately: poll with a bound.
- A debugger detaching may switch debug features (cycle counter) off again; so does every `pyocd commander` attach.
- A benchmark loop is not the ISR: with a plant model between the calls the instruction cache was cold every time and
  flash looked 30 % slower than SRAM; in the drive the difference was 2 % on the mean and only the max moved. Measure
  inside the real interrupt before deciding.
- Twister merges `common: platform_allow` into every scenario; keep it per scenario.
- Out of tree, a driver-class header must be registered with `zephyr_syscall_header()` or the API section is
  not generated.
- Comparing a saturated PI output with `==` passed only by luck: p + (hi − p) need not round to hi.
- A wrong inertia in the devicetree silently scales every speed-loop bandwidth (here by 4); gains tuned on top of it
  break when J is corrected. Measure J (stage 15) before tuning.
- A sim that tolerates far more loop gain than the hardware is missing delay or noise; tune on the bench, by ear.
