# Split-rate cycle — plan (v7)

**Done 2026-12-24** (rates changed by the user: fixed 36 / 18 / 18 kHz at `-O2` in place of 40 / 20 / 20; no
bridge temperature numbers, judged OK by the user). Goal, results, decisions and the not-chosen list are in
[DESIGN.md](DESIGN.md), "v7"; this file stays as the record until the next plan replaces it.

Status legend: `[ ]` todo · `[~]` in progress · `[x]` done · `[-]` skipped (user) · `[!]` blocked/needs decision.

Living documents: this plan (current phase), [DESIGN.md](DESIGN.md) (binding decisions of v1–v4 and v6, module
layout, power-stage contract), [LOG.md](LOG.md) (engineering log: append findings after every step, section v7),
[FEATURES.md](FEATURES.md) (backlog), [HARDWARE.md](HARDWARE.md), [BRINGUP.md](BRINGUP.md). Anything not needed
for the v7 goal goes to FEATURES.md. When v7 is done, its decisions move into DESIGN.md and this file is
replaced by the next plan.

Agreed with the user 2026-12-16 (branch `v7-split-rate`, from `fixed-point` after v6). The v6 plan is closed; its
goal, results and decisions are in DESIGN.md ("v6 goal", "Decisions (v6)"). v5 (winding resistance) still runs on
its own branch; whichever merges later rebases its PLAN.md/LOG.md.

## Why

The fixed build runs at 20 kHz PWM because its ISR (35.8 µs, LOG.md "F9.1 Running-state") does not fit the 27.8 µs
of 36 kHz. HF injection at f_PWM / 2 = 10 kHz is audible. The float build runs at 36 kHz PWM with injection at
18 kHz. A cheaper MCU must be able to inject at an inaudible frequency without running the whole controller at
that rate.

## Goal (v7 done =)

**PWM and HF injection at a high rate; the controller at half that rate**, in both builds, chosen by the
devicetree:

1. A **fast path**, run every PWM period in the ADC ISR: faults/break, take the current sample, write the next
   duty set (A = v + v_h or B = v − v_h along the injection axis). The PWM rate and the injection rate stay the
   same as now (f_h = f_PWM / 2).
2. A **slow path**, run every second period at **one priority below the ADC ISR**. The fast path can pre-empt it.
   It does the rest of today's cycle: HFI split and demodulation over the sample pair, Clarke/Park, current PI,
   observer, PLL, angle select, SVPWM of both duty sets.
3. Reference config: fixed build on nucleo_c542rc at **40 kHz PWM / 20 kHz injection / 20 kHz control**, which
   replaces today's 20 / 10 / 20. The float build may use the same split, e.g. 72 / 36 / 36.
4. **Unsplit mode stays** (today's behaviour, the default). Its tests and its numbers stay unchanged.

Acceptance (nucleo_c542rc + IHM16M1 + FIT1036, 24 V):

| Test | Target |
|---|---|
| Fit | Fixed build at 40 kHz: fast ISR + slow path within budget (2 × 25 µs), no slow-path overrun in 10 min of `motor_demo`; `ps timing` reports fast ISR, slow path and overruns |
| Signal | HF current amplitude at 40 kHz ≈ 0.9 × the float build's at 36 kHz (Δi = v_h · T_PWM / L); `hfi sweep` or trace numbers in LOG.md |
| Bench | Fixed build split: HFI start from standstill, speed 30 rpm up to `max-speed-rpm`, position hold, all five motor_demo applications |
| Noise | Injection no longer audible at standstill (user judges, both builds) |
| Losses | Bridge temperature after 10 min at standstill with HFI and at 1000 rpm, 20 kHz vs 40 kHz, in LOG.md |
| Tests | Every existing scenario passes unchanged in unsplit mode; split scenarios for `tests/lib/foc*`, `tests/sim`, `tests/motor` on native_sim and native_sim/native/64 (ASan/UBSan) |
| Docs | THEORY.md timing diagram, API.md, INTEGRATION.md (how to choose the rates), DESIGN.md power-stage contract |

## Design sketch (N = 2 shown)

```
PWM period   k (even)                      k+1 (odd)
ADC ISR      sample i[k], write B          sample i[k+1], write A, pend slow
slow (N+1)                                 HFI(i[k], i[k+1]), PI, observer, PLL,
                                           SVPWM → publish duty pair A/B
```

- **Slow-path trigger:** Zephyr has no generic software interrupt. The driver uses a spare NVIC vector
  (`IRQ_CONNECT`, pended with `NVIC_SetPendingIRQ()`), with priority = ADC ISR priority + 1. That works on
  Cortex-M0+ and M33. The vector comes from the power stage's devicetree node (S0.2).
- **Handoff:** double buffer in both directions with a sequence counter. The fast path never reads a half-written
  duty pair, and the slow path never reads a half-written sample pair. No locks in the fast path.
- **Overrun:** if the slow path has not published by the next odd period, the fast path keeps alternating the
  old A/B pair, so injection and sampling go on. It counts the overrun. Several overruns in a row raise a fault
  (threshold in S0).
- **Latency:** the controller output applies one PWM period later than in unsplit mode. The duty history
  (`foc_duty_hist`) and the observer's voltage reconstruction use the **fundamental duty** (without ±v_h), one
  entry per controller step. Check the PI and delay compensation in the sim.
- **Time bases:** the controller, observer, PLL and gain derivation use T_c = N · T_PWM. HFI demodulation uses
  T_PWM. `power_stage_info` keeps `ts_ns` = T_PWM, and the core gets T_c explicitly.
- **Fault path:** BRK and the fault checks that read the sample stay in the fast path. Their latency is
  unchanged.
- **FPU (float build):** the slow path is pre-empted by an ISR that may use the FPU. Lazy stacking covers this,
  and `FPU_SHARING` is already selected. Measure the cost.
- **Low-side shunts:** sampling stays at the counter peak, once per period. Updating twice per period with 20 kHz
  PWM was not chosen (see below).

## Decisions

The v1–v4 and v6 decisions in [DESIGN.md](DESIGN.md) stay binding unless a row here replaces one.

| Topic | Decision |
|---|---|
| Split (user, 2026-12-16) | Heavy calculation at one interrupt priority below the ADC ISR, pre-emptible by it; not inside the ADC ISR (would need heavy < 25 µs, no gain for low-end MCUs) |
| HF signal (user, 2026-12-16) | Δi halves from 20 to 40 kHz in the fixed build, but stays at ≈ 0.9 × the float build at 36 kHz, which works: v_h unchanged at first |
| Divider (user, 2026-12-16) | General N ≥ 1, one controller step every N PWM periods; N = 1 is today's unsplit cycle. DT property on the power stage, `control-divider` (default 1), carried in `power_stage_info`; compile-time constant for the scales (`BUILD_ASSERT`s at T_c = N · T_PWM). Injection stays at f_PWM / 2 for every N. The slow path demodulates all N consecutive-sample differences of its window (the sample before the window is kept), so N need not be even |
| Slow-path vector (Claude, 2026-12-17) | STM32: `interrupts` on the power-stage node, pended with `NVIC_SetPendingIRQ()`; on the C542 TIM1_CC (39): the power stage owns TIM1 and enables no compare interrupt. Priority from the node, checked below the ADC's without ZLI; with the zero-latency ADC interrupt priority 0 (highest kernel level) |
| Overrun (Claude, 2026-12-17) | A pair is taken only at a window's end (deterministic: duty sets never mix within a window). A window whose pair does not answer the previous one is late: the old pair goes on (A, B). `FOC_LATE_MAX` = 3 late windows in a row while on → `FOC_FAULT_LATE`, outputs off |
| Delay and duty history (Claude, 2026-12-17) | No A/B mean in `foc_duty_hist`: each sample carries a tag (pair, set, on) of the write that drove its period, the slow path keeps the last `FOC_PAIR_HIST` = 4 pairs (duties, injection, axis) and rebuilds the window's applied voltage and HF signs from them. Angle advance (1.5 N + delay) T_PWM |
| Build switch (Claude, 2026-12-17) | `CONFIG_PMSM_FOC_SPLIT` (default n; a `BUILD_ASSERT` asks for it with `control-divider` > 1): with `CONFIG_PMSM_RAM_TEXT` the relocated split code took ≈ 4 KiB SRAM even unused, and the fixed motor_basic on the C542 was at 98 % RAM |
| Excitation (Claude, 2026-12-17) | `motor_excite_*` keeps its own current loop every PWM period in the fast interrupt (gains from T_PWM) |
| Where the split lives (user left it to Claude, 2026-12-16) | **Numerics in the cores, trigger in the power stage.** Both cores get `foc_cycle_fast()` (sample capture, fault checks, next duty of the A/B pair) and `foc_cycle_slow()` (the rest); `foc_cycle_step()` stays for N = 1. The power-stage class gets a second, deferred callback at one priority below the per-cycle one, pended by `power_stage_pend_deferred()` from the per-cycle callback; the MCU-specific part (NVIC vector, priority) stays in the driver. `motor_*.c` wires both and pends every N periods. Why: the A/B pair, HFI and fault checks are core logic and testable on the host without Zephyr; only the interrupt mechanism is per MCU, which is the power stage's job |
| Window callback replaces the deferred interrupt (user, 2026-12-22) | **As if the controller ran at f_PWM / N.** In periods 1..N−1 the driver only stores the raw ADC values and writes the next set of the pair it holds (no conversion, no checks; the hardware break is the instant over-current backup). At the window's end one callback (`power_stage_register_win_cb()`, highest priority, above every kernel interrupt) runs `foc_cycle_win()`: one step on the N samples, checks on the last one, the pair to the driver (`power_stage_set_pair()`, taken at the next window's end). The step may run past the next peak; that period's interrupt starts late (`ps timing` `late2`/`lost` must stay 0). All other interrupts (UART…) run below the motor. Why: no fast path, tags or second callback per period: the split costs one 2 µs interrupt per extra period. `CONFIG_PMSM_MOTOR_SPLIT_DEFERRED` keeps the deferred scheme for comparison |
| Fixed-point-only MCUs run N = 2, fast math by default (user, 2026-12-23) | **A fixed-point-only MCU must be able to run 40 kHz PWM / 20 kHz HFI (N = 2), with the duty pair updated at 20 kHz, at a cost near the unsplit 20 kHz cycle; a little accuracy may be given for it.** `CONFIG_PMSM_FOC_FIXED_FAST` defaults to y (24-bit products, DSP saturation; n keeps the exact 28-bit products, tested in the `*.exact` scenarios). The symmetric range (no `INT32_MIN`) stays: the core negates raw values. Why: 20 kHz is an audible tone; the fast arithmetic gives 6–7 % (LOG.md, S4 Fast fixed-point arithmetic) |

## Not chosen (recorded so they are not re-evaluated from scratch)

- **20 kHz PWM with duty update and sampling at peak and valley** (asymmetric PWM, injection at 20 kHz without
  more switching): with low-side shunts the high sides conduct at the valley, so there is no current to sample.
- **Heavy part inside the ADC ISR on every second period:** it must then finish within one PWM period (25 µs at
  40 kHz), which is the very limit this plan removes.

## Milestones

### S0 Plan and design
- [x] S0.1 This plan (user, 2026-12-16); LOG.md section v7
- [x] S0.2 Decided (user, 2026-12-16): general N by DT, numerics in the cores and trigger in the power stage
  (Decisions). Vector TIM1_CC, overrun threshold 3 windows (Claude, 2026-12-17)
- [-] S0.3 (skipped, user, 2026-12-24; covered by LOG.md "S4 Per-function benchmark, fixed core") Baseline: fixed build at 20 kHz, the fast and slow parts' cycle counts measured separately in today's
  ISR; float build the same. Record in LOG.md

### S1 Power stage
- [x] S1.1 Slow-path software IRQ in `power_stage_stm32.c` and `power_stage_sim.c` (sim: run the slow path after
  the fast path of the odd period, deterministic)
- [x] S1.2 `ps timing`: fast ISR, slow path, overruns; `power_stage_info` carries the divider (bench numbers: S4.1)

### S2 Cores (float and fixed)
- [x] S2.1 Fast path: duty-pair output, sample-pair capture, fault checks; shared tests
- [x] S2.2 Slow path: HFI over the pair, controller at T_c, duty pair from SVPWM; duty history with the A/B mean
  (done as tags + pair history, Decisions); shared tests in both modes
- [x] S2.3 Gains and scales from T_c (fixed: `BUILD_ASSERT`s re-checked at the new rates)

### S3 Motor glue and sim
- [x] S3.1 `motor_float.c` / `motor_fixed.c` wire both paths; handoff buffers; overrun fault
- [x] S3.2 `tests/sim`, `tests/motor`, `tests/lib/foc*` split scenarios on native_sim and native_sim/native/64; HFI
  start, speed and position in the sim, against unsplit

### S4 Bench
- [x] S4.1 (bench) Fixed build at 40 / 20 / 20 kHz on nucleo_c542rc: timing, overruns, HF amplitude, acceptance "Bench".
  Window callback (LOG.md, "S4 Window callback: store-only periods, one step per window"): fixed 40 / 20 kHz runs
  (HFI hold, 150, 400 rpm), ≈ 43 µs per 50 µs window (87 %), `late2`/`lost` 0; unsplit fixed 20 kHz 32.5 µs. Split
  HF angle bias: HF noise, tests fixed (LOG.md, "S4 Split angle bias: HF noise"). Dead `foc_cycle_fast/slow` out of
  the window build (2026-12-24, LOG.md "S4 Fixed split at 36 / 18 kHz, -O2"). **Rates (user, 2026-12-24): fixed
  36 / 18 / 18 kHz at `-O2`** (`nucleo_c542rc_fixed_split.overlay`): 37.7 µs per 55.6 µs window (68 %), `late2` /
  `lost` 0, motor_basic and motor_demo run; UART drops (R-28) gone at 36 kHz; v_h kept 4.5 V (5.0 V = the cap
  gives the unsplit angle noise) (LOG.md, "S4 Bench: fixed 36 / 18 kHz -O2, UART, HF amplitude, float 72 / 36").
  Does not fit: slow step 5 350 cycles vs 3 581 unsplit, LATE at start (LOG.md, "S4 Bench"). Cheaper slow path
  tried: best −9 % (`-O2`), no exact rewrite above −2 % (LOG.md, "S4 Cheaper fixed slow path: tried"). Divider 3
  (40 / 20 / 13.3 kHz) fits at ≈ 80 %; 36 / 18 / 18 with `-O2` at ≈ 85 % (chosen).
- [x] S4.2 (bench, user) Float build split (e.g. 72 / 36 / 36): timing, FPU stacking cost; noise and bridge temperature for both
  Float 40 / 20 kHz done: deferred 28..30 µs, end ≤ 44 µs, over 0 when quiet; overruns while typing (UART at
  priority 0). Window callback: end ≤ 34.5 µs. 72 / 36 does not fit (every window lost, LOG.md "S4 Bench: fixed
  36 / 18 kHz ..."). Noise and bridge temperature OK (user, 2026-12-24)
- [x] S4.3 (bench, user) Housing touch in the fixed split build (now 36 kHz; motor_demo `fixed.split.nucleo`):
  works (user, 2026-12-24) (the pump output scales with f_PWM, LOG.md "F9.2 Double tap by
  hand"): retest, may fix the v6 known issue

### S5 Docs and close
- [x] S5.1 Done (2026-12-24): THEORY.md "Split cycle" and `timing-split.svg` (`scripts/gen_split_svg.py`) on the
  window callback, API.md contexts, REVIEW_GUIDE.md (step 5 and 8, R-29), FEATURES.md, INTEGRATION.md §9 (rates and
  bench numbers), DESIGN.md (v7 goal, results, decisions, power-stage contract), CHANGELOG.md, README.md status.
  Original item: THEORY.md (timing diagram), API.md, INTEGRATION.md (choosing the rates), DESIGN.md (power-stage
  contract, v7 decisions), REVIEW_GUIDE.md, CHANGELOG.md, README.md status; lint clean
