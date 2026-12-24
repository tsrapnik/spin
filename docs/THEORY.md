# Physics and control: how the drive works

The maths and physics behind the library: reference frames, the motor model, the control loops and their gains, the
sensorless angle estimation (back-EMF observer at speed, HF injection at standstill), position control and the
timing of one PWM cycle. Mostly diagrams and equations; the code that implements each part is named in the text.

Read it before changing an algorithm. For the API see [API.md](API.md), for the binding design decisions and why
the alternatives were rejected see [DESIGN.md](DESIGN.md), for the measurements behind the numbers see
[LOG.md](LOG.md) (cited as "LOG.md, <heading>").

Contents: [Control loop](#control-loop) · [Signal flow](#signal-flow) · [Startup and faults](#startup-and-faults) ·
[Reference frames](#reference-frames) · [Motor model](#motor-model) · [Timing](#timing) · [Gains](#gains) ·
[Observer](#observer) · [Zero speed: HF injection](#zero-speed-hf-injection) ·
[Position control](#position-control) · [Excitation with the motor stopped](#excitation-with-the-motor-stopped) ·
[Touch on the motor housing](#touch-on-the-motor-housing)

## Control loop

![Control P&ID](img/pid.svg)

Symbols and tags follow ISA-5.1.

Cascade: with `zero-speed = "hfi"` an outer position loop (ZIC 400) sets the speed reference, the speed loop sets
the q current, an inner current loop sets the voltage; with `"align-if"` the speed loop is the outer one. There is
no position sensor: an observer estimates angle and speed from the measured currents and the applied voltage, and
HF injection gives the angle at low speed; the position is that angle counted in turns (see
[Position control](#position-control)).

## Signal flow

![Signal flow](img/signal-flow.svg)

## Startup and faults

```mermaid
stateDiagram-v2
  direction TB
  [*] --> STOP
  STOP --> ALIGN: start (align-if)
  ALIGN --> IF: t_align
  IF --> RUN: |ω_f| ≥ ω_handover, preload speed PI
  STOP --> HF_LOCK: start (hfi)
  HF_LOCK --> POLARITY: t_lock
  POLARITY --> RUN: ratio > 1 keep θ̂, < 1 turn θ̂ by π
  POLARITY --> FAULT: contrast < 1 %
  ALIGN --> STOP: stop
  IF --> STOP: stop
  HF_LOCK --> STOP: stop
  POLARITY --> STOP: stop
  RUN --> STOP: stop
  RUN --> FAULT: OC / OV / UV / BRK (any active state)
  FAULT --> STOP: stop
```

The devicetree property `zero-speed` picks the start path per motor: `"align-if"` (default, any PMSM) or `"hfi"`
(motors with saliency; see [Zero speed: HF injection](#zero-speed-hf-injection)).

The per-cycle part (`foc_cycle`, ADC interrupt) and the sequencer (`foc_seq`, 1 kHz motor thread) each own one
struct: the sequencer writes the command (state, current reference, forced speed), the ISR the status (state,
faults, PLL angle and speed, δ). Both live in the math core; the default timings below are the sim's.

- **ALIGN** (0.1 s): d current ramps to i_start at θ = 0 over the first half, then the vector turns 90° in the
  start direction during the third quarter and holds. A rotor 180° off, which a one-step align leaves where
  it is, sees full torque in the second step.
- **IF**: the forced angle θ_f ramps open loop (300 rad/s² to the handover speed) with i_start on the forced d
  axis, current loop closed. The rotor lags by δ with K_t·i_start·sin δ = load. The observer runs all the
  time; the PLL is slaved to θ_f below half the handover speed, then runs free to lock before the switch.
- **Handover** at ω_handover (30 rad/s): the angle source switches to the PLL in one cycle. The current-PI
  integrators are rotated by δ = θ_f − θ̂ so the voltage vector does not jump; the speed-PI integrator starts
  at i_start·sin δ, the torque the rotor already gets, and the speed reference at the forced speed.
- **RUN**: speed reference ramped to the target; the speed PI sets i_q. The direction is fixed at start
  and the handover speed is the minimum speed (reversal = stop + start).

With `"hfi"` there is no align and no I/f: **HF_LOCK** (50 ms) injects and locks the PLL onto the saliency axis with
no fundamental current, **POLARITY** (≈ 16 ms) decides whether that axis is +d or −d, then **RUN** starts at 0 with
the speed PI at 0. The target may be anywhere in ±max speed, also 0, and the speed may cross zero. On the FIT1036 RUN
begins 66 ms after `start`, with the rotor moved ≤ 3° mechanical. With the position loop (the default for `"hfi"`,
see [Position control](#position-control)) RUN runs the position/speed cascade instead of the plain speed loop.

Why 30 rad/s: in I/f the observer reads an Rs error as EMF along d (ΔR·i_d), and for this motor R·i at 1 A
(2.5 V, winding plus bridge) exceeds the true EMF below ≈ 24 rad/s. Above the handover speed the true EMF dominates.

**Faults**, checked every cycle while the PWM is on, NaN-aware: any phase current beyond i_trip (OC), V_bus
above or below its limits (OV/UV), or an external trip (`foc_cycle_trip`, the hardware break input). The ISR
returns zero voltage in the same cycle and latches FAULT; the PWM goes off, and only `stop` clears it.

## Reference frames

![Reference frames](img/frames.svg)

**Amplitude-invariant** Clarke: a balanced set of peak amplitude *Î* maps to a vector of length *Î*, so dq
values read directly as phase peak values.

```math
\begin{bmatrix} x_\alpha \\ x_\beta \end{bmatrix}
= \frac{2}{3}\begin{bmatrix} 1 & -\tfrac12 & -\tfrac12 \\ 0 & \tfrac{\sqrt3}{2} & -\tfrac{\sqrt3}{2} \end{bmatrix}
\begin{bmatrix} x_a \\ x_b \\ x_c \end{bmatrix}
\qquad
\begin{bmatrix} x_d \\ x_q \end{bmatrix}
= \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} x_\alpha \\ x_\beta \end{bmatrix}
```

The price is a factor 3/2 in power and torque (power-invariant scaling would hide it in ψ and the currents):

```math
P = v_a i_a + v_b i_b + v_c i_c = \tfrac32\,(v_d i_d + v_q i_q)
\quad\Rightarrow\quad
T_e = \frac{P_{em}}{\omega_m} = \tfrac32\, p\, \psi\, i_q = K_t\, i_q
```

*K_t* is per ampere of **peak** phase current. Units are SI, angles electrical (θ = p·θ_m), duties 0..1.

## Motor model

PMSM in the rotor frame with **flux linkages as states**, used by the simulation plant ([lib/plant/](../lib/plant/)),
behind the simulated power stage. The controller treats the fundamental as round, L_d = L_q = L; only the HF
injection uses the incremental L_d and L_q.

```math
\begin{aligned}
\dot\lambda_d &= v_d - R\,i_d + \omega\,\lambda_q \\
\dot\lambda_q &= v_q - R\,i_q - \omega\,\lambda_d \\
J\,\dot\omega_m &= T_e + T_{det}(\theta) - B\,\omega_m - T_c\,\mathrm{sgn}(\omega_m) - T_{load}, \qquad \omega = p\,\omega_m
\end{aligned}
```

```math
\lambda_d = \psi + \frac{L_{d0}}{c}\left(1 - e^{-c\,i_d}\right) - \tfrac12 k\, i_q^2, \qquad
\lambda_q = (L_{q0} - k\, i_d)\, i_q, \qquad
T_e = \tfrac32\,p\,(\lambda_d\, i_q - \lambda_q\, i_d)
```

(plus the 5th/7th PM flux harmonics, see [include/pmsm/plant.h](../include/pmsm/plant.h)). With L_d0 = L_q0 = L and
c = k = 0 this is the round surface PMSM, *L di_d/dt = v_d − R i_d + ωL i_q*, *T_e = 3/2 p ψ i_q*.

L_d0, L_q0, c and k describe the **saturation saliency** that the zero-speed method uses (see
[Zero speed: HF injection](#zero-speed-hf-injection)). Incremental (∂λ/∂i) and apparent (λ/i) inductances differ once
c ≠ 0; flux states keep them consistent. Both λ follow from one co-energy, so the mutual terms are equal
(∂λ_d/∂i_q = ∂λ_q/∂i_d = −k·i_q) and T_e does no work over a closed current cycle.

T_c is Coulomb friction (a passive load, sign smoothed in the sim), T_load an active torque, T_det the detent
(cogging) torque with zero current, Σ T_n·sin(nθ + φ_n) (FIT1036: 6–8 mNm at n = 2, ≈ 2 mNm at n = 4; the encoder map's 5 mNm line is not at n = 24, LOG.md, P4.4). With the PWM off the
sim holds the currents at 0 (valid while the line-to-line EMF stays below V_bus). The simulated power stage can add
current-sense noise and ADC quantisation (seeded, off by default; the IHM16M1 values reproduce the bench's HF angle
noise).

Resistance in the plant: *R_s = R_w·(1 + α·(T_w − T_ref)) + R_bridge*, with one thermal node for the winding,
*C·dT_w/dt = 1.5·R_w·|i|² − (T_w − T_amb)/R_th*. With dead time each loaded leg loses *sgn(i_x)·V_bus·t_d/T_s*; when
the ripple flips the current between the two edges of a leg, the loss cancels (plant only, `t_dead`).

Bridge model for the estimator (`foc_bridge_dead_time()`, v5): each leg loses *V_bus·t_d/T_s·(g(i_rise) + g(i_fall))/2*,
*g* the leg current's sign, linear within ±i_dead (node capacitance), with the current at each edge rebuilt from the
samples at both ends of the period and the switching pattern (*L·di/dt = v_node − (e + R·i_0) − R·(i − i_0)*, edges
walked in time order with their delays). The leg with the lowest duty switches around the all-high zero vector, where
the current is flat: both its edges see the DC value, so the HF ripple does not smooth it, only i_dead does.

Inverter: *v_x = (d_x − mean(d))·V_bus*. SVPWM adds min/max zero-sequence injection; linear up to
|v| = (2·d_max − 1)·V_bus/√3.

## Timing

![PWM timing](img/timing.svg)

The high-side pulse is centred on the counter valley, so the low-side window (where the shunts carry the
current) is centred on the peak. Sampling there gives the average of the rippled current. A duty written in
ISR *k* is latched at the next peak, one PWM period of delay. The inverse Park uses
θ + ω·1.5 T_s, the angle at the centre of the period the duty acts in. The observer pairs each sample with the
duty that was actually applied before it. The simulation models the same delay.

The whole per-cycle path (ADC interrupt, `foc_cycle_step`, duty write) must end well before the next latch. On the
STM32C542 at 144 MHz it takes 20–21 µs with HF injection (`ps timing`), and 21.9 / 22.4 µs mean / max with the
HF angle correction (LOG.md, P4.4 library): at 36 kHz (27.8 µs period) about 81 %, just over the 80 % budget of
DESIGN.md. The ADC interrupt is zero-latency, so it starts ≈ 2 µs after the peak whatever the kernel does.
`CONFIG_PMSM_RAM_TEXT` (default with the STM32 power stage) runs that code from SRAM: from flash the mean is only
2 % higher, but a cycle after thread code evicted the instruction cache took up to 4 µs longer ([LOG.md](LOG.md),
Z5.3).

### Split cycle (`control-divider` N > 1)

![Split cycle, N = 2](img/timing-split.svg)

When the controller does not fit one PWM period, it runs once every N periods, as if at f_PWM / N, while the
sampling and the HF injection keep the PWM rate (power-stage window callback, `foc_cycle_win()`):

- **Store-only periods** (1..N−1 of a window, ADC interrupt, ≈ 2 µs on the C542): the driver stores the raw sample
  and writes the next set of the pair it holds. A = v + v_h·d̂, B = v − v_h·d̂: the square wave stays at f_PWM / 2.
  No conversion and no software checks; the hardware break stays the instant over-current backup.
- **Window step** (the window's last period, same interrupt, above every kernel interrupt): the driver takes the
  newest pair, writes its set, converts the N samples and calls the window callback. `foc_cycle_win()` checks the
  currents of all N samples and the bus voltage of the last, then runs the controller of the unsplit cycle once on
  the window's N + 1 samples (the last of the previous window kept). Per period m the HF response is the
  sign-weighted difference s·(i_m − i_{m−1}); the steps are summed in abc and demodulated once, in the mean axis
  of the pairs behind them. The fundamental is the last sample, or the mean of the last two while injecting (the
  triangle cancels). The observer gets the mean applied voltage of the window minus the mean injection. The current
  loop, observer and PLL run at T_c = N·T_PWM; HF thresholds use T_PWM. The step may run past the next peak: that
  period's store starts late, which the driver tolerates up to about one more period (`ps timing` `late2` / `lost`
  must stay 0).
- **Delay**: a pair computed from window w is taken at the end of window w + 1 and acts `delay` periods later
  over N periods, so the inverse Park advances by (1.5 N + delay)·T_PWM: one PWM period more than the unsplit
  cycle at the same controller rate. Which pair and set drove each sample follows from this pipeline.
- **Other interrupts** (UART, timers) run below the motor and wait up to one step (fixed core at 36 / 18 kHz:
  ≈ 37 µs).
- **HF noise**: at the same v_h the per-period Δi is 1/N of the unsplit one at T_c. Per window of N = 2 the error
  comes from 2i₁ − i₀ − i₂ (noise √6 σ) for the signal one unsplit difference i₁ − i₀ (√2 σ) gives: √3 the
  angle noise (sim: 0.071 against 0.042 rad rms at standstill). The mean is unbiased. On the bench (fixed,
  36 / 18 kHz, v_h 4.5 V) the angle noise is only ≈ 13 % above unsplit 20 kHz, because the current-sense noise is
  shared (LOG.md, v7 "S4 Bench: fixed 36 / 18 kHz -O2, ...").
- **Deferred scheme** (`CONFIG_PMSM_MOTOR_SPLIT_DEFERRED`, kept for comparison): a fast path every period
  (`foc_cycle_fast()`: sample with a tag, fault checks, A/B write) and the controller in a deferred interrupt one
  priority below (`foc_cycle_slow()`), preempted by the fast path; without a fresh pair the old one goes on and
  `FOC_LATE_MAX` (3) late windows in a row are a fault (`FOC_FAULT_LATE`). It costs more per period (tags) and lets
  the UART, at the same kernel priority, delay the controller.
- N = 1 is the unsplit cycle: `foc_cycle_step()` unchanged, bit for bit (tests/sim output identical).

## Gains

Derived from motor parameters at init (ω_c = 2π · bandwidth from devicetree):

| Loop | K_p | K_i | Result |
|---|---|---|---|
| Current (d, q) | L·ω_c | R·ω_c | PI zero cancels the R/L pole → 1st-order closed loop at ω_c |
| Speed | J·ω_c / K_t | K_p·ω_c / 4 | Crossover at ω_c, PI zero at ω_c/4 (≈ 76° phase margin) |
| Observer | — | — | Gains place a double pole of the error dynamics at z = e^(−ω_o T_s) (default 2 kHz) |
| PLL | 2·ω_n | ω_n² | Critically damped type-2 loop (default ω_n = 2π·150 Hz); frequency aid k_f = K_p/4 |

Rule of thumb: current bandwidth ≤ f_PWM / 20, speed bandwidth ≤ current bandwidth / 10. Observer
bandwidth well above R/(2πL) and the top electrical frequency; PLL well below the observer. The PLL angle
lags by asin(α/ω_n²) under an electrical acceleration α.

## Observer

Luenberger observer on the αβ current model, with a back-EMF model that rotates at the PLL speed:

```math
L\,\dot i = v - R\,i - e, \qquad \dot e = \omega\,\mathbf{J}\,e, \qquad
\mathbf J = \begin{bmatrix}0&-1\\1&0\end{bmatrix}, \qquad e = \omega\psi\,(-\sin\theta,\ \cos\theta)
```

![Luenberger observer](img/observer.svg)

The model runs the motor equations in parallel with the motor. Only i can be measured, so the current
error r drives both corrections: g_i pulls î onto i, g_e steers ê until the model explains the measured
current. The ω̂·J feedback turns the ê integrator into an oscillator at the PLL speed, so a rotating EMF
needs no steady correction (a plain integrator would leave ê lagging).

Discretised exactly over one PWM period (v constant in the stationary frame, as the inverter applies it;
e taken at mid-period). Each step predicts and then corrects with the prediction error r:

```math
\hat i^- = a\,\hat i + b\,(v - R_{\hat\omega T_s/2}\,\hat e), \quad a = e^{-RT_s/L},\ b = \tfrac{1-a}{R}
\qquad
r = i - \hat i^-, \quad \hat i = \hat i^- + g_i\,r, \quad \hat e = R_{\hat\omega T_s}\,\hat e - g_e\,r
```

v is the voltage applied during the period that ended at the sample, from a duty history (one period of
delay, see Timing). At constant speed the rotating model leaves no angle lag: the sim tracks the plant angle
to < 1 mrad from 5 to 90 rad/s, with and without load. Errors in R act along the EMF (only |ê| changes,
at i_d = 0); errors in L and in the assumed delay act across it and show up as angle error (±30 % L ≈ 11 mrad,
±1 period ≈ 32 mrad at 50 rad/s).

The PLL rotates ê into the estimated rotor frame and normalises:

```math
\varepsilon = \frac{-\hat e_d\,\mathrm{sign}(\hat\omega)}{\max(|\hat e|, e_{min})} \approx \sin(\theta-\hat\theta)
\;\xrightarrow{\text{PI}}\; \hat\omega \;\xrightarrow{\int}\; \hat\theta
```

![Back-EMF PLL](img/pll.svg)

The PLL is a virtual rotor (∫ω̂ → θ̂) that a PI steers until ê lies on its q axis (ê_d = 0, as for the
real EMF e = ωψ along q).

The sign comes from the PI integrator, not from its output: Kp·ε can flip the output every step, which
otherwise locks into a period-2 cycle. A phase detector alone pulls in slowly from a far-off or
wrong-sign speed, so a frequency detector aids the integrator: the rotation of ê between two steps,
seen in the PLL frame, is (ê_dq,prev × ê_dq)/(|ê|² T_s) ≈ ω − ω̂, whatever the angle error. It adds no bias in
lock and falls off as |ê|² below e_min. With it, acquisition from any preload takes < 20 ms above
≈ 100 rad/s electrical. At very low EMF (≲ 0.3 V) a wrong-sign preload may not lock; the startup preloads
the PLL from the forced angle.

**Speed feedback.** The PLL output carries Kp × the angle error of every cycle, and the speed loop samples it
once per millisecond. It therefore uses the PLL speed averaged over the last 60° of electrical rotation
(`speed-average-degrees`): (θ̂[k] − θ̂[k−x])/(x·T_s), x from the speed. That cancels the angle wobble at 6·f_e
from 5th/7th back-EMF harmonics at any speed (on the FIT1036: speed-feedback spread 29 → 9 rpm sd at 400 rpm,
see BRINGUP.md, stage 10). The ISR stores θ̂ every cycle; the 1 kHz thread forms the difference from that
history, so the window is exact to the cycle while the work runs once per millisecond.

## Zero speed: HF injection

At standstill there is no back-EMF, and a round PMSM is then unobservable from its currents: no estimator can tell
the angle. A motor with **saliency** (an inductance that depends on the direction relative to the rotor) gives the
angle away to a small high-frequency voltage, at any speed including 0. `zero-speed = "hfi"` uses that below a few
hundred rpm and fades over to the back-EMF observer above.

### Why a round surface-magnet rotor is salient for HF

The FIT1036 has surface magnets on a round rotor, so its fundamental inductance is the same along d and q. Its
**incremental** inductances still differ: L_d ≈ 0.47 mH, L_q ≈ 0.81 mH at i = 0, k_s = (L_q − L_d)/(L_q + L_d) ≈ 26 %
(22–36 % with the rotor position; [LOG.md](LOG.md), Z1.2 HF response).

- The magnets are magnetically almost air (μ_r ≈ 1.05), so there is no geometric saliency. The magnet flux, however,
  runs through the stator teeth, the yoke and the thin rotor back-iron along d and loads that iron towards
  saturation. A small current change along d works on a flatter part of the B–H curve than one along q, where the
  iron carries no magnet flux: **∂λ_d/∂i_d < ∂λ_q/∂i_q**.
- What a small HF signal sees is the incremental inductance ∂λ/∂i. What the fundamental (and torque) sees is the
  apparent inductance λ/i, which stays nearly equal on both axes. That is why the v1 controller can treat the motor
  as round while the HF method sees a strongly salient one.
- **Polarity.** The low-L axis repeats every 180°: the HF response alone cannot tell +d from −d. Saturation can: a
  current +i_d adds to the magnet flux and lowers the incremental L_d further, −i_d relieves the iron and raises it
  (plant model L_d,incr = L_d0·e^(−c·i_d), c ≈ 0.18 /A; bench 433 / 472 / 519 µH at +0.5 / 0 / −0.5 A). A geometric
  saliency would be symmetric in ±i_d.
- **Cross-saturation.** q current also loads the iron and turns the low-L axis: ½·atan(2k·i_q/(L_q0 − L_d0)), ≈ 9° el
  per A on the FIT1036. Under load the HF angle leads or lags by that much (≈ 7° at the 0.8 A limit, < 1 % torque),
  so no compensation is applied.

### Injection and sampling

![Square-wave HF injection](img/hfi-timing.svg)

A square wave ±V_h is added to the voltage along the estimated d axis d̂, after the current PIs (their voltage limit
shrinks by V_h), with the sign alternating every PWM period: f_h = f_PWM/2 = 10 kHz. Sampling stays as in v1, one
sample per period at the counter peak. Each sample pair gives:

```math
i_f = \tfrac12\,(i_k + i_{k-1}), \qquad \Delta i_k = s\,(i_k - i_{k-1})
```

with s the sign of the injection applied between the two samples (kept in an injection history, like the duty
history, so the pairing matches the write-to-apply delay). The fundamental current i_f goes to the current PIs and
the observer (with the applied voltage minus the injection); Δi is the HF response; the fault checks keep the raw
samples, since the peak includes the ripple. No band-pass or low-pass filter: a ramp of the fundamental cancels in
Δi, the triangle of the injection cancels in i_f.

### Angle error from the response

Over one period the injection dominates (ωL·i, R·i and the EMF change little in T_s = 50 µs), so the current change is
the inverse incremental inductance times the volt-seconds. In the rotor frame Γ = diag(1/L_d, 1/L_q); with the
rotor d axis at θ̃ = θ − θ̂ from the injection axis and u = ±V_h along it, the response in the injection frame is

```math
\begin{bmatrix}\Delta i_{\hat d}\\ \Delta i_{\hat q}\end{bmatrix}
= V_h T_s\,\mathbf R(\tilde\theta)\,\Gamma\,\mathbf R(-\tilde\theta)\begin{bmatrix}1\\0\end{bmatrix}
= V_h T_s\, S \begin{bmatrix}1 + k_s\cos 2\tilde\theta \\ k_s \sin 2\tilde\theta\end{bmatrix}
```

```math
S = \tfrac12\Big(\tfrac{1}{L_d} + \tfrac{1}{L_q}\Big), \qquad
k_s = \frac{1/L_d - 1/L_q}{1/L_d + 1/L_q} = \frac{L_q - L_d}{L_q + L_d}
```

(after s·Δi the sign of u drops out). The cross term vanishes on the low-L axis; the ratio removes V_h, T_s, S and
so the bus voltage:

```math
\varepsilon = \frac{1 + k_s}{2 k_s}\,\frac{\Delta i_{\hat q}}{\Delta i_{\hat d}}
= \frac{1 + k_s}{2}\,\frac{\sin 2\tilde\theta}{1 + k_s\cos 2\tilde\theta} \approx \tilde\theta
```

scaled to slope 1 at lock, like the back-EMF error, and limited to ±1 (k_s from the devicetree inductances). Δi is
demodulated in the axis that was injected in that period, not in the current PLL angle: in a frame turned by δ the
large along-axis term leaks into the cross term and biases ε by ≈ −δ·(1 + k_s)/(2k_s). The PLL gets ε plus the offset
of that axis to its own angle (`foc_pll_step_err`), taken modulo π because ε has period π.

Noise: ≈ 2.4 mA per sample across the axis on the IHM16M1 (1.5 ADC LSB), so the angle noise falls as 1/V_h: 0.9° el
at the default 1.5 V and 20 kHz PWM (a compromise with the audible 10 kHz tone, [LOG.md](LOG.md), Z5.3). The
tone is at half the PWM frequency; the nucleo samples run 36 kHz (18 kHz tone). There Δi per period is 20/36 as
large, so at the same V_h the angle noise grows by √(36/20) ≈ 1.34 (more samples per second make up part of it).

### Start, blend and fade

- **HF_LOCK**: injection on, no fundamental current, PLL on ε only. It settles on the nearest low-L axis, +d or −d.
- **POLARITY** (one-sided test): average the along-axis response per volt over a 5 ms window at i_d = 0, ramp a bias
  +I_p (0.5 A) onto d̂ in 3 ms, average again, ramp down. A larger response with the bias (ratio > 1) means d̂ is +d;
  smaller means −d, and the PLL angle, the speed-average history and the current-PI integrators turn by π. A contrast
  below 1 % faults (`FOC_FAULT_HFI`) instead of guessing. FIT1036: contrast 2.2–20 % depending on the rotor position,
  72/72 starts right on the bench. The windows are short on purpose: the bias makes torque wherever the HF axis is a
  few degrees off the magnet axis.
- **RUN**: the PLL error blends the two estimators, w·ε_HF + (1 − w)·ε_EMF (frequency aid × (1 − w)). The weight w is 1
  below `hfi-blend-low-rpm`, 0 above `hfi-blend-high-rpm`, linear between. The speed it is scheduled on is
  min(|ω̂_f|, |ê|/ψ): when the rotor stops from speed (a hand, a stall) the EMF estimate falls within the observer's
  time constant, while the averaged speed ω̂_f still reports the old speed for tens of milliseconds. Towards the HF
  estimate (injection level and weight up) the schedule acts at once; towards the EMF it is rate-limited to
  `hfi-fade-ms`, so a speed-estimate transient at standstill cannot hand the angle to an EMF that is not there. The
  injection fades out above `hfi-off-rpm` (the motor is silent there) and comes back below `hfi-blend-high-rpm`. The
  observer runs all the time on the fundamental, so the EMF estimate is ready when the weight moves.

Bench (FIT1036, 24 V, AS5600 as reference only): standstill angle error +2 ± 4° el (the HF axis sits a few degrees off
the magnet axis, repeatable per rotor position), held at 0 rpm against ±0.8 A by hand, ±100 and ±300 rpm through zero
and the blend region without a fault ([LOG.md](LOG.md), Z5.1 and Z5.2).

## Position control

With `zero-speed = "hfi"` the angle is known at any speed, also at standstill, so the drive runs a position loop
around the speed loop (`motor_set_position()`, shell `motor pos <deg> [rpm]`). Results on the FIT1036 bench against
the AS5600 ([LOG.md](LOG.md), P4.1–P4.3): turned 3 turns by hand and let go, it returns to 0.00°;
20 cycles of ±10 turns come back within 0.11° with no drift; ±90° steps overshoot ≤ 3 %.

**Position.** The ISR counts the electrical turns of the PLL angle θ̂; position = (turns·2π + θ̂)/p, mechanical,
relative to where the closed loop began after the start. No absolute position: the electrical angle repeats p times
per turn, and while stopped the rotor coasts.

**Loop**, every 1 ms in the motor thread:

```math
\omega^* = \omega_{prof} + \mathrm{sign}(e)\,\min\!\left(K|e|,\ \sqrt{2a|e|},\ \omega_{lim}\right), \qquad
i_q^* = \mathrm{PI}(\omega^* - \mathrm{LP}[\Delta\hat\theta/(p\,T)]) + \frac{J\,a_{prof}}{K_t} + i_{det}(\hat\theta)
```

e is the reference minus the estimate, K = 2π·`position-bandwidth-hz`. Near the target the controller is a
proportional gain; further out the square root brakes in time to stop at the acceleration limit a, and ω_lim caps
the speed, so an error of any size (a rotor pushed many turns away) returns along the limits without overshooting
from saturation. The speed feedback is the PLL angle difference over the 1 ms step: an exact mean with half a step
of delay (the v2 60° speed average is up to 6.4 ms late at low speed). The difference turns the HF angle noise into
broadband i_q noise through the speed-PI gain, audible as a hiss at hold; the optional first-order low-pass LP
(`position-speed-filter-hz`; FIT1036 board: 70 Hz) cuts it (bench, with 4.5 V injection: 20 → 3.8 mA at hold), at no
measurable cost in the sim at 25 Hz speed bandwidth. The speed-PI integrator takes a constant load,
so it leaves no position error.

**Profile.** An online trapezoid takes the reference to the target at up to the requested speed and
`acceleration-rpm-per-s`; every step checks the braking distance (discrete form
ω_brake = √((aT/2)² + 2a|d|) − aT/2), and the step that would pass the target lands on it. A new target applies at
once from the present reference position and speed.

**Speed mode** runs on the same loop: the position reference integrates the ramped speed reference, so 1 rpm does
not creep and a target of 0 holds the position. If the rotor stalls with a target other than 0, the reference is
dragged along at most `speed-mode-lag-degrees` (30°) ahead of it, so it does not make up the lost motion afterwards.
Holding 0 and position mode have no such limit: there is **no following-error fault**, the rotor comes back from any
distance.

**Detent feedforward** (core `foc_seq_set_detent()` and `foc_seq_fit_*`, DT `detent-feedforward`, bench
`zs detent`): the detent torque is a function of the electrical angle, so the i_q the loop needs at constant slow
speed, fitted against θ̂ (Fourier, mean of both directions), is fed forward, each order faded out with speed. On the
FIT1036: 6.8 mNm at twice and 2.8 mNm at four times the electrical frequency (identified at 5 rpm, refined at
1 rpm over whole turns). There is no 24-per-period slot cogging
worth taking out (≤ 1 mNm, LOG.md, P4.4).

**Per-turn detent** (core `foc_seq_set_detent_mech()`, `foc_seq_fit_*_mech`, `foc_seq_mech_align_*`, DT
`detent-feedforward-mech`, `motor_align_detent()` / `motor align`, bench `zs mech`): the rest of the detent repeats
per mechanical turn, not per electrical period: on the FIT1036 the 24-slot line and its harmonics 48, 72, 96 (2.0–2.5
mNm each) and the 23 / 25 sidebands of the magnet spread (0.6 / 1.4 mNm). A sensorless drive knows the mechanical
angle only up to a whole electrical period, so the terms live in a frame tied to the electrical angle
(θ_m·pp ≡ θ_e) and are placed once after power-up: a slow sweep (`motor_align_detent()`: 90° each way at a
few rpm; shell `motor align` defaults to 3 rpm, motor_demo uses 10 rpm) correlates the i_q the
loop needs with the terms shifted by each of the pp candidates and takes the best. Until then they stay off (a wrong
candidate adds cogging). After the electrical feedforward (refined over full turns) and these, the low-speed
detent left is 0.2 mNm rss (from 8 mNm without any).

**Speed observer** (core `foc_seq_set_observer()`, DT `speed-observer-hz`, `motor_status.observer_speed`): a model
of the rotor, J dω/dt = K_t (i_q − i_det + d), driven by the current it is given and corrected by the estimated
angle, with a disturbance d for the hand and friction (three poles, exact discrete placement). Its speed is quiet and
shows the drive's own torque without lag. Haptics damp on it: the knob demo's wall went from a buzzing 800 mA to
14 mA i_q p-p (15 Hz). The speed and position loops can run on it too, with their own, faster poles
(`speed-loop-observer-hz`, `motor_set_observer_loop()`, shell `motor observer <hz> <loop-hz>`; 0 = the low-passed
angle difference). FIT1036 bench: 60 Hz with speed 28 Hz, position hold i_q 5–20 % below the 70 Hz filter at
25 Hz with the same lag and steps (LOG.md, speed loop on the observer).

**HF angle correction** (DT `hfi-angle-offset-millidegrees`, `hfi-angle-harmonics`,
`hfi-cross-saturation-millidegrees-per-amp`): the HF axis is off the rotor by a repeatable function of the angle,
on the FIT1036 a 6th harmonic of 6° el (a saliency harmonic, the same at any injection level). Measured once
against an encoder, tabulated at init and subtracted before the PLL: the estimate spread drops from ≈ 1.5° to
0.4–0.5° mech.

**Limits.** At low speed the bench reaches 0.4° mech of lag spread at 1 rpm, 0.7° at 5 rpm, 1.9° at 30 rpm (target
was 1°): the estimate is 0.4–0.5° of it, the rest broadband loop error (HF angle noise), not detent. The speed loop gets audibly noisy
above ≈ 25 Hz on the bench while the sim allows ≈ 150 Hz. A slip of the estimate (e.g. a fast rotor stopped dead,
fixed for the sim cases in v3) would move the position without notice. See FEATURES.md, "Position control:
beyond v3". The gains assume the right inertia (`inertia-nano-kg-m2`): the FIT1036's was 4× the first estimate.

## Excitation with the motor stopped

`motor_excite_start()` (`CONFIG_PMSM_MOTOR_EXCITE`) plays sounds or vibrations through a stopped motor. It is a
separate current loop in the per-cycle callback (`excite_step()` in [subsys/motor/motor.c](../subsys/motor/motor.c)),
used only while the drive is in STOP; the startup, speed and position control are not touched.

- The axis is fixed: the last estimated d axis (with `"hfi"` and a stop from a hold, the real d axis, so a d current
  makes no torque), else electrical angle 0. `motor_excite_start_at()` turns it by an offset: at π/2 (the q axis)
  the current is all torque and shakes rotor and housing, much louder than the radial pull on d. The sounds in
  the samples play at 30° el (`SOUND_AXIS_DEG_DEFAULT`): q is loudest but the housing's resonances colour
  it. Off d the shaking pulls the rotor towards the nearest d axis (strongest at low notes), so re-estimate the axis
  (hold, stop) before each sound.
- An application callback returns the d-current reference for every PWM cycle (in the interrupt, so it must be
  short). An alternating current makes the windings and the rotor vibrate; the pitch is the current's frequency.
- The loop has its own gains (`excite-bandwidth-hz`, default 1 kHz, pole cancellation as the main current loop):
  tones above it come out quieter (the current falls as 1/f).
- Off the d axis a current makes torque, so references should be free of DC and ramped; the shaking itself gives a
  small mean torque towards the axis (∝ i²/f²) that the detent torque holds against (FIT1036: 0.3 A at 1 kHz moves
  the rotor < 0.1°).
- It only starts with the rotor still: the mean speed over the last 50–100 ms before the stop below
  `CONFIG_PMSM_MOTOR_EXCITE_STILL_RPM`, or `CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS` after the stop.
- Over-current, bus voltage out of range and the break input end it (`motor_status.excite_faults`).

The tunes themselves (a square-wave synthesiser) live in the samples, [samples/common/sound](../samples/common/sound/).

## Touch on the motor housing

`samples/motor_demo` uses the motor's own housing as a touch button (v4, [PLAN.md](PLAN.md); hardware in
[HARDWARE.md](HARDWARE.md#housing-touch-front-end-v4-prototype)). Nothing in the drive changes: the excitation is the
bridge's common mode, the read-out a regular ADC conversion in the application's loop.

![Housing touch](img/housing-touch.svg)

- **Excitation.** With centre-aligned PWM every leg switches up and down once per period, so the common-mode voltage
  of the windings, v_cm = (v_a + v_b + v_c)/3, climbs by V_bus in three V_bus/3 steps and falls the same way, at any
  duty and speed. No probe periods, no own signal.
- **Divider.** The housing floats between the windings (C_wh ≈ 450 pF) and everything else: its stray capacitance
  to board GND, the tap C_m, and a hand. Its swing is ΔV_h = V_bus · C_wh / C_total, ≈ 0.86–0.9 V_bus released. A
  hand adds the body's capacitance to earth (100–300 pF, in series with the skin contact, so it depends on the
  pressure) and lowers it: −1.6 … −2.5 % for the lightest taps, −8 … −13 % for firm ones, −19 % for a grip. It works
  only if earth reaches board GND for AC (≥ ≈ 1 nF; a laptop charger's Y-capacitor is enough).
- **Diode pump.** On every falling edge C_m charges through D1, on every rising edge it delivers the charge through
  D2 into R_L ∥ C_L: a mean current C_m (ΔV_h − 2V_f) f_PWM, smoothed to a DC level (τ ≈ 2 ms) with
  V_out = k (ΔV_h − 2V_f) / (1 + k), k = R_L f_PWM C_m. R_m (R_m C_m ≈ 1 µs) lets the pump see the settled housing
  voltage, not the ringing of the edges, which otherwise made the level depend on the motor current.
- **Normalisation.** The firmware inverts the pump to r = ΔV_h / V_bus with V_bus from `motor_status`: independent
  of the supply and the PWM frequency.
- **Detector** (`samples/motor_demo/src/touch.c`, plain C): 20 ms moving mean of r (one mains period, against hum),
  a touch is a dip against a local reference that follows the mean within 0.15 s, so slow shifts (a hand nearby,
  the operating point) do not count; a dip longer than 230 ms becomes the reference. Two taps of 20–180 ms, ≤ 190 ms
  apart, after 500 ms without a touch, give one event at the release of the second. While |i_q| ≥ 0.25 A (a hand
  forcing the rotor) nothing is evaluated. The thresholds come from bench recordings (LOG.md, v4).
