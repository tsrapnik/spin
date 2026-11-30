# spin

Sensorless field-oriented control (FOC) for PMSMs, as an out-of-tree Zephyr module.
Textbook algorithms, float32, MCU-agnostic except for one power-stage driver.

Current plan: [docs/PLAN.md](docs/PLAN.md) · design decisions: [docs/DESIGN.md](docs/DESIGN.md) · engineering log:
[docs/LOG.md](docs/LOG.md) · hardware: [docs/HARDWARE.md](docs/HARDWARE.md)
· bring-up method and measurements: [docs/BRINGUP.md](docs/BRINGUP.md) · backlog: [docs/FEATURES.md](docs/FEATURES.md).
Runs on a NUCLEO-C542RC + X-NUCLEO-IHM16M1 + DFRobot FIT1036, and on `native_sim` against a motor model.

API reference: Doxygen in the headers: the math core [include/pmsm/foc.h](include/pmsm/foc.h)
(including the ISR/thread split of the drive: `foc_cycle`, `foc_seq`), the motor device
[include/pmsm/motor.h](include/pmsm/motor.h) (`motor_start`, `motor_stop`, `motor_set_speed`,
`motor_get_status`; binding [dts/bindings/motor/pmsm,motor.yaml](dts/bindings/motor/pmsm,motor.yaml)) and the
power-stage class [include/pmsm/power_stage.h](include/pmsm/power_stage.h).

## Control loop

![Control P&ID](docs/img/pid.svg)

Symbols and tags follow ISA-5.1.

Cascade: an outer speed loop sets the q current, an inner current loop sets the voltage. There is no
position sensor: an observer estimates angle and speed from the measured currents and the applied voltage.

## Signal flow

![Signal flow](docs/img/signal-flow.svg)

## Startup and faults

```mermaid
stateDiagram-v2
  direction TB
  [*] --> STOP
  STOP --> ALIGN: start
  ALIGN --> IF: t_align
  IF --> RUN: |ω_f| ≥ ω_handover, preload speed PI
  ALIGN --> STOP: stop
  IF --> STOP: stop
  RUN --> STOP: stop
  ALIGN --> FAULT: OC / OV / UV / BRK
  IF --> FAULT: OC / OV / UV / BRK
  RUN --> FAULT: OC / OV / UV / BRK
  FAULT --> STOP: stop
```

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

Why 30 rad/s: in I/f the observer reads an Rs error as EMF along d (ΔR·i_d), and for this motor R·i at 1 A
(2.5 V, winding plus bridge) exceeds the true EMF below ≈ 24 rad/s. Above the handover speed the true EMF dominates.

**Faults**, checked every cycle while the PWM is on, NaN-aware: any phase current beyond i_trip (OC), V_bus
above or below its limits (OV/UV), or an external trip (`foc_cycle_trip`, the hardware break input). The ISR
returns zero voltage in the same cycle and latches FAULT; the PWM goes off, and only `stop` clears it.

## Reference frames

![Reference frames](docs/img/frames.svg)

**Amplitude-invariant** Clarke: a balanced set of peak amplitude *Î* maps to a vector of length *Î*, so dq
values read directly as phase peak values.

$$
\begin{bmatrix} x_\alpha \\ x_\beta \end{bmatrix}
= \frac{2}{3}\begin{bmatrix} 1 & -\tfrac12 & -\tfrac12 \\ 0 & \tfrac{\sqrt3}{2} & -\tfrac{\sqrt3}{2} \end{bmatrix}
\begin{bmatrix} x_a \\ x_b \\ x_c \end{bmatrix}
\qquad
\begin{bmatrix} x_d \\ x_q \end{bmatrix}
= \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} x_\alpha \\ x_\beta \end{bmatrix}
$$

The price is a factor 3/2 in power and torque (power-invariant scaling would hide it in ψ and the currents):

$$
P = v_a i_a + v_b i_b + v_c i_c = \tfrac32\,(v_d i_d + v_q i_q)
\quad\Rightarrow\quad
T_e = \frac{P_{em}}{\omega_m} = \tfrac32\, p\, \psi\, i_q = K_t\, i_q
$$

*K_t* is per ampere of **peak** phase current. Units are SI, angles electrical (θ = p·θ_m), duties 0..1.

## Motor model

PMSM in the rotor frame with **flux linkages as states**, used by the simulation plant ([lib/plant/](lib/plant/)),
behind the simulated power stage. The controller (v1) treats the motor as round, L_d = L_q = L.

$$
\begin{aligned}
\dot\lambda_d &= v_d - R\,i_d + \omega\,\lambda_q \\
\dot\lambda_q &= v_q - R\,i_q - \omega\,\lambda_d \\
J\,\dot\omega_m &= T_e - B\,\omega_m - T_c\,\mathrm{sgn}(\omega_m) - T_{load}, \qquad \omega = p\,\omega_m
\end{aligned}
$$

$$
\lambda_d = \psi + \frac{L_{d0}}{c}\left(1 - e^{-c\,i_d}\right) - \tfrac12 k\, i_q^2, \qquad
\lambda_q = (L_{q0} - k\, i_d)\, i_q, \qquad
T_e = \tfrac32\,p\,(\lambda_d\, i_q - \lambda_q\, i_d)
$$

(plus the 5th/7th PM flux harmonics, see [include/pmsm/plant.h](include/pmsm/plant.h)). With L_d0 = L_q0 = L and
c = k = 0 this is the round surface PMSM, *L di_d/dt = v_d − R i_d + ωL i_q*, *T_e = 3/2 p ψ i_q*.

**Saturation saliency.** The real FIT1036 is round only for the fundamental: its **incremental** inductances differ,
L_d0 ≈ 0.47 mH and L_q0 ≈ 0.81 mH at i = 0 (k_s ≈ 26 %; [docs/LOG.md](docs/LOG.md), Z1.2 HF response). The magnets are
magnetically almost air and the rotor iron is round, so this is not geometry: the magnet flux loads the iron on the d
path (stator teeth, yoke, rotor back-iron) towards saturation, so a small current change along d sees a lower
incremental inductance than along q, where the iron carries no magnet flux. It turns with the rotor, depends on i_d
(incremental L_d = L_d0·e^(−c·i_d), c ≈ 0.18 /A: +i_d lowers it, −i_d raises it, which is the polarity signal) and moves
with i_q (the mutual incremental inductance −k·i_q turns the low-L axis by ½·atan(2k·i_q / (L_q0 − L_d0)), ≈ 9° el
per A, k ≈ 53 µH/A). The incremental inductance (∂λ/∂i, what a small HF signal sees) and the apparent one (λ/i, what
the fundamental sees) differ once c ≠ 0; flux states keep them consistent. Both λ follow from one co-energy, so the
mutual terms are equal (∂λ_d/∂i_q = ∂λ_q/∂i_d = −k·i_q) and T_e does no work over a closed current cycle. Zero-speed
operation by HF injection (PLAN v2) relies on this saliency.

T_c is Coulomb friction (a passive load, sign smoothed in the sim), T_load an active torque. With the PWM off the
sim holds the currents at 0 (valid while the line-to-line EMF stays below V_bus). The simulated power stage can add
current-sense noise and ADC quantisation (seeded, off by default; the IHM16M1 values reproduce the bench's HF angle
noise).

Inverter: *v_x = (d_x − mean(d))·V_bus*. SVPWM adds min/max zero-sequence injection; linear up to
|v| = (2·d_max − 1)·V_bus/√3.

## Timing

![PWM timing](docs/img/timing.svg)

The high-side pulse is centred on the counter valley, so the low-side window (where the shunts carry the
current) is centred on the peak. Sampling there gives the average of the rippled current. A duty written in
ISR *k* is latched at the next peak, one PWM period of delay. The inverse Park uses
θ + ω·1.5 T_s, the angle at the centre of the period the duty acts in. The observer pairs each sample with the
duty that was actually applied before it. The simulation models the same delay.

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

$$
L\,\dot i = v - R\,i - e, \qquad \dot e = \omega\,\mathbf{J}\,e, \qquad
\mathbf J = \begin{bmatrix}0&-1\\1&0\end{bmatrix}, \qquad e = \omega\psi\,(-\sin\theta,\ \cos\theta)
$$

![Luenberger observer](docs/img/observer.svg)

The model runs the motor equations in parallel with the motor. Only i can be measured, so the current
error r drives both corrections: g_i pulls î onto i, g_e steers ê until the model explains the measured
current. The ω̂·J feedback turns the ê integrator into an oscillator at the PLL speed, so a rotating EMF
needs no steady correction (a plain integrator would leave ê lagging).

Discretised exactly over one PWM period (v constant in the stationary frame, as the inverter applies it;
e taken at mid-period). Each step predicts and then corrects with the prediction error r:

$$
\hat i^- = a\,\hat i + b\,(v - R_{\hat\omega T_s/2}\,\hat e), \quad a = e^{-RT_s/L},\ b = \tfrac{1-a}{R}
\qquad
r = i - \hat i^-, \quad \hat i = \hat i^- + g_i\,r, \quad \hat e = R_{\hat\omega T_s}\,\hat e - g_e\,r
$$

v is the voltage applied during the period that ended at the sample, from a duty history (one period of
delay, see Timing). At constant speed the rotating model leaves no angle lag: the sim tracks the plant angle
to < 1 mrad from 5 to 90 rad/s, with and without load. Errors in R act along the EMF (only |ê| changes,
at i_d = 0); errors in L and in the assumed delay act across it and show up as angle error (±30 % L ≈ 11 mrad,
±1 period ≈ 32 mrad at 50 rad/s).

The PLL rotates ê into the estimated rotor frame and normalises:

$$
\varepsilon = \frac{-\hat e_d\,\mathrm{sign}(\hat\omega)}{\max(|\hat e|, e_{min})} \approx \sin(\theta-\hat\theta)
\;\xrightarrow{\text{PI}}\; \hat\omega \;\xrightarrow{\int}\; \hat\theta
$$

![Back-EMF PLL](docs/img/pll.svg)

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
once per millisecond. The ISR therefore averages the PLL speed over the last 60° of electrical rotation
(`speed-average-degrees`): (θ̂[k] − θ̂[k−x])/(x·T_s), x from the speed. That cancels the angle wobble at 6·f_e
from 5th/7th back-EMF harmonics at any speed (on the FIT1036: speed-feedback spread 29 → 9 rpm sd at 400 rpm,
see docs/BRINGUP.md, stage 10).

## Layers

```mermaid
flowchart TB
  APP["application / shell"] -->|"start · stop · set_speed · get_status"| MOT
  subgraph PO["portable"]
    MOT["motor device<br/>pmsm,motor · thread + ISR glue"] --> CORE["FOC math core<br/>include/pmsm/foc.h · lib/foc/<br/>plain C99, no Zephyr"]
  end
  MOT -->|"set_duty · sample callback"| PSD
  subgraph PM["per MCU"]
    PSD["power-stage driver<br/>include/pmsm/power_stage.h<br/>sim (plant) · STM32 TIM1 + ADC1"]
  end
  PSD --> HW["inverter + shunts"]
```

## Integration guide

**1. Add the module.** In your west manifest (or use this repo as the manifest, see `west.yml`):

```yaml
- name: spin
  url: <this repository>
  path: modules/spin
```

It registers itself via `zephyr/module.yml` (Kconfig, CMake, devicetree bindings and `dts/common`).

**2. Describe the power stage and the motor in the devicetree.** The power stage is the only MCU-specific
part: `pmsm,stm32-power-stage` (child of an advanced timer) on STM32, `pmsm,sim-power-stage` on native_sim, or
your own driver for the API in `include/pmsm/power_stage.h`. A complete STM32 example is
[samples/motor_basic/boards/nucleo_c542rc.overlay](samples/motor_basic/boards/nucleo_c542rc.overlay). The motor:

```dts
#include <pmsm/fit1036.dtsi>          /* or write the five motor properties yourself */

/ {
	motor0: motor {
		compatible = "pmsm,motor";
		power-stage = <&ps>;
		FIT1036_DT_MOTOR;             /* resistance, inductance, flux linkage, pole pairs, inertia */
		max-current-milliamps = <800>;
		start-current-milliamps = <500>;
		trip-current-milliamps = <2000>;
		vbus-min-millivolts = <9000>;
		vbus-max-millivolts = <30000>;
		max-speed-rpm = <500>;
	};
};
```

Parameters are integers with unit suffixes (micro-ohms, nano-henries, micro-webers, nano-kg·m²), converted
once at init. **Resistance is what the controller sees**: winding plus the bridge in series (measure it as in
docs/BRINGUP.md, stage 5). All gains follow from these values and the bandwidth properties (defaults in
[dts/bindings/motor/pmsm,motor.yaml](dts/bindings/motor/pmsm,motor.yaml)).

| Property | Default | Change when |
|---|---|---|
| `current-bandwidth-hz` | 500 | ≤ f_PWM/20 |
| `speed-bandwidth-hz` | 50 | Inertia measured; slower for noisy loads |
| `observer-bandwidth-hz`, `pll-bandwidth-hz` | 2000, 150 | Rarely |
| `handover-speed-rpm` | 290 | p·ψ·ω_handover must clearly exceed R·i_start |
| `align-time-ms`, `start-acceleration-rpm-per-s` | 100, 3000 | Heavy loads / high inertia |
| `speed-average-degrees` | 60 | 0 if the back-EMF is a clean sine |
| `speed-filter-hz` | 0 (off) | Extra low-pass if noise remains |

**3. Kconfig.** `CONFIG_PMSM_MOTOR` follows from the devicetree; useful extras:

| Option | Purpose |
|---|---|
| `CONFIG_SHELL` | `motor start/stop/speed/status` commands |
| `CONFIG_PMSM_MOTOR_TRACE` | Per-cycle trace buffer, `motor trace <n>` ([scripts/motor_trace.py](scripts/motor_trace.py)) |
| `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` | Interrupt timing, `power_stage_stm32_timing()` (shell `ps timing` in motor_basic) |
| `CONFIG_PMSM_MOTOR_PERIOD_US` | Speed-loop period (whole kernel ticks) |

**4. Use the API** ([include/pmsm/motor.h](include/pmsm/motor.h)); speeds in mechanical rad/s, the sign is the
direction:

```c
#include <pmsm/motor.h>

static const struct device *const motor = DEVICE_DT_GET(DT_NODELABEL(motor0));

int ret = motor_start(motor, 40.0f);   /* calibrates the current offsets, then align, I/f, closed loop */
motor_set_speed(motor, 50.0f);

struct motor_status st;
motor_get_status(motor, &st);          /* state, faults, speed, currents, voltages, EMF */
motor_stop(motor);                     /* coast; also clears a latched fault */
```

**5. Bring it up** stage by stage, with the motor only after the PWM, sampling, bridge and trip are verified:
[docs/BRINGUP.md](docs/BRINGUP.md).

## Build and test

```sh
# from the west topdir (/workdir)
west twister -T spin/tests -T spin/samples -p native_sim -p native_sim/native/64 -p nucleo_c542rc -O <outdir>
LINT_OUT=<outdir> spin/scripts/lint.sh     # format, checkpatch, GCC analyzer, tests (+ ASan/UBSan)
```

With `CONFIG_SHELL=y` the motor device adds `motor start <rpm>`, `motor speed <rpm>`, `motor stop` and
`motor status` (optional device name last; speeds in mechanical rpm, the sign is the direction). Try it in
`samples/motor_basic` on native_sim, or on the NUCLEO-C542RC + IHM16M1 (see its README).

License: MIT.
