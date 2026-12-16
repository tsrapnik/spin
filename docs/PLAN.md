# Fixed-point core — plan (v6)

**Done 2026-12-16**, except the double tap in the fixed build (housing touch does not work at 20 kHz; accepted by
the user, FEATURES.md). Goal, results, decisions and the not-chosen list are in [DESIGN.md](DESIGN.md), "v6"; this file stays as
the record until the next plan replaces it.

Status legend: `[ ]` todo · `[~]` in progress · `[x]` done · `[-]` skipped (user) · `[!]` blocked/needs decision.

Living documents: this plan (current phase), [DESIGN.md](DESIGN.md) (binding decisions of v1–v4, module layout,
power-stage contract), [LOG.md](LOG.md) (engineering log: append findings after every step, section v6),
[FEATURES.md](FEATURES.md) (backlog), [HARDWARE.md](HARDWARE.md), [BRINGUP.md](BRINGUP.md). Anything not needed
for the v6 goal goes to FEATURES.md. When v6 is done, its decisions move into DESIGN.md and this file is
replaced by the next plan.

Reviewed with the user 2026-12-15 (branch `fixed-point`, from main after v4). v5 (winding resistance) runs on its own
branch; whichever merges second rebases its PLAN.md/LOG.md. An earlier attempt (`tmp/fixed-point.patch`, two
commits: Q32.32 in `int64_t`, then per-unit Q3.28 behind one shared `foc.h`) is reference only, not applied: see
"Not chosen".

## Goal (v6 done =)

The whole module runs on a **Cortex-M33 without FPU** (e.g. NXP MCXA153) with a fixed-point build chosen by **one
Kconfig option**:

1. A second, independent FOC core in integer arithmetic: current loop, observer, PLL, HF injection, cycle and
   sequencer. No float anywhere in the fixed build's core, motor subsystem or driver hot paths.
2. The application uses `motor.h` in both builds with the **same functions, states and commands**; only the number
   types differ (float SI in the float build, `int32_t` milli-SI in the fixed build). Switching means changing the
   app's arithmetic, nothing structural.
3. All scales are compile-time constants **derived from the devicetree** the user already writes; the build fails
   with a clear message when a parameter does not fit.
4. Readable code: two separate cores with their own headers and C files, no `#if` forest. Shared code (kernel glue,
   drivers, tests) is shared without number-type macros.

Acceptance (nucleo_c542rc + IHM16M1 + FIT1036, 24 V; the fixed build runs with `CONFIG_FPU=n`):

| Test | Target |
|---|---|
| No float | `motor_basic` fixed build for nucleo_c542rc links no soft-float routines (`nm`: no `__aeabi_f*`, `__aeabi_d*`, `__addsf3` …) |
| Speed | `ps timing` ISR mean in the fixed build ≤ 3 × the FPU build; 1 ms sequencer step measured. Numbers for both builds in LOG.md, against the F0.2 baseline |
| Flash / RAM | Fixed core text ≤ 1.5 × float core text (user, 2026-12-16; was ≤ 1 ×: every fixed operation saturates inline, LOG.md "F9.1 Sizes"); whole-image flash and RAM of `motor_basic` and `motor_demo` for both builds in LOG.md |
| Tests | Every `tests/lib/foc`, `tests/sim`, `tests/motor` case runs in both builds, or its fixed equivalent is tested (user, 2026-12-16: the float-only `tests/sim/src/sim.c` suites are covered by `tests/lib/foc` shared bodies and `tests/lib/foc_fixed`) on native_sim and native_sim/native/64 (ASan/UBSan); tolerances loosened only where quantisation needs it, each change listed in LOG.md |
| Float build | Behaviour unchanged: existing tests pass without new tolerances, except where the Q16 duty (F1) shows |
| Bench | Fixed build on hardware: start, speed 30 rpm up to `max-speed-rpm` (1000 on the nucleo; user, 2026-12-16), position hold, HFI start from standstill, all five motor_demo applications incl. the double tap (F8.4) |
| Docs | Scale guide in INTEGRATION.md: how each scale is derived, what the build errors mean, what to change |

## Decisions

The v1–v4 decisions in [DESIGN.md](DESIGN.md) stay binding unless a row here replaces one.

| Topic | Decision |
|---|---|
| Target (user) | Cortex-M33 without FPU (`SMULL`/`SMLAL`, 32×32→64 in one cycle). Measured on the existing nucleo_c542rc with `CONFIG_FPU=n`: same board, comparison float (FPU) vs fixed. Soft float dropped as a comparison (user, 2026-12-15): it cannot run the motor (LOG.md, "F0.2 Baseline"). Cortex-M0 (no 64-bit multiply; Q15 variant, maybe back-EMF only) goes to FEATURES.md |
| Build option | Kconfig choice `PMSM_FOC_FLOAT` (default) / `PMSM_FOC_FIXED`. Only the float choice selects `FPU`/`FPU_SHARING` |
| Two cores | Float: `include/pmsm/foc.h` + `lib/foc/` as now. Fixed: `include/pmsm/foc_fixed.h` + `lib/foc_fixed/`, written separately, same structure and function names (only one core is linked). No shared `foc_real` type, no macros switching arithmetic |
| Number format (fixed) | Per unit in Q3.28 `int32_t` (range ±8 bases, keeps headroom for sums); electrical angle `uint32_t` with 2<sup>32</sup> = one turn (wraps for free); `int64_t` only where values outgrow the bases (multi-turn position, long times, accumulators). Products via `SMULL` + shift, rounding and saturation where a result can leave the range. Gains format decided in F3 |
| Non-finite policy (fixed) | No NaN/Inf in integers: the equivalent is saturation. Every API function of the fixed core is tested with extreme values (`INT32_MIN`/`MAX`, ± full scale, angle wrap) instead of the `bad[]` float set |
| Scales | Compile-time constants from devicetree, no Kconfig, nothing new for the user: current base = the power stage's full-scale current (`adc-vref-millivolts`, `current-sense-micro-ohms`, `current-amp-gain-permille`; sim: `current-lsb-microamps` × 2<sup>11</sup>); voltage base from `vbus-max-millivolts`; speed base = `max-speed-rpm` × `pole-pairs` × 2 (headroom); time, R, L, ψ derived (T = 1/ω, R = V/I, L = R·T, ψ = V·T); cycle time from `pwm-frequency-hz`. Several motors: the largest over all `pmsm,motor` nodes. `BUILD_ASSERT` checks that Rs, Ls, ψ·ω and the gains fit, its message names the DT property to change |
| `motor.h` API (user) | Same functions, states and commands in both builds. Fixed build: `int32_t` milli-SI units (mA, mV, mrad/s, mrad, mΩ …); position in millirad (±2.1·10<sup>6</sup> rad, 0.057°); `motor_status` the same. Excitation callback returns mA; trace samples in the same units. No float convenience wrappers in the fixed build |
| `motor.c` split (user: b) | `subsys/motor/motor.c` keeps the kernel glue (device, thread, cmd/status buffers, start/stop, excite and trace switching) and never touches a number type. The numeric part (DT → gains, `motor_set_*` → `foc_cmd`, `foc_status` → `motor_status`, excitation current loop, still-rotor check) goes to `motor_float.c` / `motor_fixed.c` behind a small internal interface; CMake picks one. `motor_shell.c` split the same way (parse and print in the numeric file) |
| Power-stage class (user) | One driver code path for both builds, in **raw hardware units**: sample = ADC counts with the offset removed (`int16_t`), duty = Q16 (`uint16_t`, 0..65535 = 0..1); `power_stage_info` gives the scales (A and V per count, as integers in µA/µV per count). The core converts (float: one multiply; fixed: one constant multiply and shift). Driver hot paths have no float; offset calibration integer; timing statistics may stay float outside the ISR. Replaces the float sample/duty of the DESIGN.md power-stage contract |
| Unit tests (user: a) | One adapter header per core (`tests/lib/foc/include/`): conversions SI ↔ core types and tolerances; the test bodies are shared. `tests/sim`, `tests/motor` share their sources and get a fixed scenario each in `testcase.yaml` |
| hfi_bench | Bench tool using `foc.h` directly: float build only (`filter` in `sample.yaml`) |
| Plant | Stays double precision (simulation only), unchanged |
| Sim sample scale (F1) | Counts need a step: `pmsm,sim-power-stage` `current-lsb-microamps` default 1000 (was 0 = no quantisation), new `vbus-lsb-microvolts` (default 1000). `power_stage_info` all-integer (`ts_ns`, `dead_time_ns`, LSBs, Q16 `max_duty`) so the STM32 init links no float either. Q16 duty = value / 65536 (0.5 = 32768 exact) |
| Gains (fixed, F3) | Mantissa + shift, `struct foc_q_gain {int32_t m; uint8_t sh;}`, value m·2⁻ˢʰ, sh 1..62: applied like `foc_q_mul` (SMULL, add, shift, no branch), 30–31 significant bits from 2⁻³¹ to 2³⁰ per unit. Q16.16 rejected (a 1e-3 gain gets 66 steps). Built at init from integer ratios (`foc_q_gain_ratio`) |
| PWM frequency (fixed, user, 2026-12-16) | 20 kHz, max duty 950 ‰ on the nucleo (`samples/motor_basic/boards/nucleo_c542rc_fixed.overlay`, extra DT overlay of the fixed scenarios); the fixed ISR (35.8 µs) does not fit the 27.8 µs of 36 kHz. The float build stays at 36 kHz |

## IP

Fixed-point arithmetic, per-unit scaling and table sine/cosine are textbook. The existing rule applies with extra
weight here, because vendor FOC libraries are mostly Q15/per-unit: never copy code, structure or naming from ST
MCSDK, TI MotorWare/C2000 IQmath, NXP RTCESL/AMMCLIB or similar.

## Not chosen (recorded so they are not re-evaluated from scratch)

- **One `foc.h` with a scalar type `foc_real`** (float or fixed by Kconfig; both earlier attempts): the type leaked
  into the app (`motor_excite_fn`, trace samples, `foc_to_si()` with bases), `hfi_bench/zs.c` alone changed ≈ 190
  lines, and every core line became a helper call. Harder to read than two plain cores.
- **Q32.32 in `int64_t`** (first attempt): 10.0 k instructions per `foc_cycle_step` vs 23.0 k soft float and 1.1 k
  with FPU, core text 60 KB vs 18 KB. Too slow and too large for the target.
- **Bases in Kconfig** (second attempt, 4 A / 32 V / 4000 rad/s): a second place for numbers the devicetree already
  knows.
- **Float `motor.h` in the fixed build** (convert inside the library): makes the no-FPU user second class and
  pulls soft float into every app.
- **Float sequencer in the fixed build** (only the ISR path fixed): halves the duplicated code, but keeps soft float
  in flash and the 1 ms step slow on the target (user: whole core fixed).
- **Q15 data for Cortex-M0**: backlog (FEATURES.md); the M33 is the target.

## Milestones

### F0 Plan and baseline
- [x] F0.1 This plan (user, 2026-12-15); LOG.md section v6
- [x] F0.2 Baseline on nucleo_c542rc, float build with FPU and with `CONFIG_FPU=n`: flash/RAM of `motor_basic` and
  `motor_demo`, core text, `ps timing`, 1 ms step time. Record in LOG.md (LOG.md, "F0.2 Baseline": float 0 rpm
  ISR 21.8 / 22.0 µs, `foc_cycle_step` 2565 cyc, `foc_seq_step` 2117 cyc mean, core text 17 348 B). Soft float:
  sizes only; it cannot run the motor, and the user dropped it as a comparison (float vs fixed matters)

### F1 Power stage in raw units (float build only)
- [x] F1.1 `power_stage.h`: counts and Q16 duty, scales in `power_stage_info`; `power_stage_clamp_duty` in Q16
- [x] F1.2 `power_stage_stm32.c` and `power_stage_sim.c`: integer hot paths and calibration; float core and
  `motor.c` convert; `samples/power_stage_pwm` adapted
- [x] F1.3 All tests pass; Q16 duty effect measured (sim) and recorded; `ps timing` within noise of F0.2

### F2 Build option and scales
- [x] F2.1 Kconfig choice; `FPU` selected only by the float core; empty `lib/foc_fixed/` builds
- [x] F2.2 Scale header from DT macros (bases, derived bases, cycle time), `BUILD_ASSERT` with messages naming the
  property; host tests of the derivation

### F3 Q primitives
- [x] F3.1 `foc_fixed.h` basics: Q3.28 multiply/divide (rounding, saturation), `uint32_t` angle, sin/cos (table +
  interpolation), sqrt, atan2, gain format; ztests against double references, extreme-value tests
- [x] F3.2 Test adapter headers for both cores; first shared test bodies (transforms)

### F4 Per-cycle path
- [x] F4.1 Transforms, SVPWM, PI, current loop, duty history; shared tests
- [x] F4.2 Observer, PLL; shared tests
- [x] F4.3 `cycle.c` without HFI (faults, forced angle, angle select); shared tests

### F5 Sequencer
- [x] F5.1 Harmonic tables and fit, `seq.c` (startup, speed, position, torque, detents); shared tests

### F6 HF injection
- [x] F6.1 `hfi.c` and its use in `cycle.c`/`seq.c`; shared tests incl. `tests/sim` HFI start

### F7 Motor glue split (float build, no behaviour change)
- [x] F7.1 `motor.c` glue + `motor_float.c`; internal interface header
- [x] F7.2 `motor_shell.c` split the same way; `tests/motor` unchanged and passing

### F8 Fixed motor API
- [x] F8.1 `motor.h` fixed variant (milli-SI), `motor_fixed.c`, fixed shell part
- [x] F8.2 `tests/sim`, `tests/motor`, `tests/lib/foc` fixed scenarios on native_sim and native_sim/native/64;
  tolerance changes in LOG.md. `tests/sim`: the drive-based suites run on both cores (`pmsm.sim.fixed`,
  `.fixed.sanitize`); `sim.c` and the suites on it test float building blocks and stay float-only (LOG.md, "F8.2,
  F8.4 Sim drive and motor_demo in both builds")
- [x] F8.3 `motor_basic` fixed scenario (native_sim, nucleo_c542rc with `CONFIG_FPU=n`); "No float" check
- [x] F8.4 `motor_demo` in both builds (user, 2026-12-15): `demos.c`, `touch.c` and `main.c` in integers for
  both builds (`main.c` converts at the `motor_value` boundary only); `tests/touch` and new `tests/demos` (integer
  demos against double references); fixed scenarios for native_sim and nucleo_c542rc (no soft float)

Last twister run (2026-12-16): all of `tests` and `samples` on native_sim, native_sim/native/64 and nucleo_c542rc
(see LOG.md, "F8.2, F8.4").

### F9 Measure and bench
- [x] F9.1 Float (FPU) vs fixed numbers: flash, RAM, core text, ISR, 1 ms step. LOG.md, "F9.1 Sizes and
  stopped-state timing". Done: flash/RAM of both apps, core text (fixed 1.42 × float), stopped-state step cycles, running ISR at 20 kHz (35.8 µs, 1.63 × float at 36 kHz). Running
  step cycles (LOG.md "F9.1 Running-state"): `foc_cycle_step` 1.6 ×, `foc_seq_step` 1.7–2.0 ×, ISR 35.8 vs 24.4 µs at
  20 kHz. Decided (user,
  2026-12-16): core text ≤ 1.5 × float (1.42 ×, met); the fixed build runs at 20 kHz
  (`samples/motor_basic/boards/nucleo_c542rc_fixed.overlay`, used by the fixed nucleo scenarios), float stays at
  36 kHz.
- [x] F9.2 Bench run of the fixed build (acceptance "Bench"). At 20 kHz (2026-12-16, LOG.md "F9.2 Bench"): HFI start,
  speed 30–1000 rpm, position moves and hold (±720°, 3600°), all five motor_demo applications via the shell: OK.
  Earlier problems resolved: `motor speed 3000` → 1000 rpm is the DT clamp (`max-speed-rpm = <1000>`, same in the
  float build; acceptance changed to max-speed-rpm, user 2026-12-16), `motor pos 360` reached and held 360° (not
  reproduced), `late` +21 per `motor start` is the offset calibration under the motor lock (both builds).
  motor_demo fixed at 24 V (LOG.md "F9.2 motor_demo fixed"): all apps OK, ISR max 71 %, late 0. Known issue (user
  2026-12-16: accepted, in FEATURES.md): the housing touch does not work in the fixed build, 1 of ≈ 25 double taps by
  hand, false double tap at 2 of 20 switches (float 0).

### F10 Docs and close
- [x] F10.1 Done (2026-12-16): API.md (fixed core, `motor_value`, Kconfig choice), DESIGN.md module layout,
  REVIEW_GUIDE.md (step 11b, R-24…R-26, moved references), README.md status, INTEGRATION.md §8 (scale guide, from
  F2), CLAUDE.md conventions per core (F8), FEATURES.md (M0/Q15). At the close: v6 goal, results and decisions in DESIGN.md
  (v1 "Numerics" row points there, power-stage contract was updated in F1), CHANGELOG final, this plan marked done. Original item:
  DESIGN.md (v6 decisions, power-stage contract), API.md, INTEGRATION.md (scale guide), CLAUDE.md
  (conventions per core), REVIEW_GUIDE.md, README.md, CHANGELOG.md; FEATURES.md (M0/Q15); lint clean
