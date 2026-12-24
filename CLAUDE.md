# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

Sensorless PMSM field-oriented control as an out-of-tree Zephyr module. Target: nucleo_c542rc +
X-NUCLEO-IHM16M1 + DFRobot FIT1036; CI runs on `native_sim`.

## Living docs — update after every step

- `docs/PLAN.md`: the **current phase** (v7 split-rate cycle done 2026-12-24; the next plan replaces it): goal, decisions (binding),
  IP rules and rejected alternatives, milestones (S0…) with status markers. Mark progress as you go.
- `docs/DESIGN.md`: **binding decisions of finished phases** (v1–v4, v6 and v7 tables, post-v3 follow-ups), module layout,
  power-stage contract, verification. Read it and the plan's decisions before designing anything.
- `docs/LOG.md`: **engineering log**, append-only: findings with numbers, cause and fix after every step, in the
  current phase's section. Refer to entries as "LOG.md, <heading>".
- `docs/FEATURES.md`: backlog. Anything not needed for v1 goes here, not into code.
- `docs/HARDWARE.md`: BOM, board mods, pin map, motor parameters (many marked ⚠ unverified/estimate).
- `docs/BRINGUP.md`: the staged bring-up method with the measurements (sim → PWM → sampling → motor
  parameters → bridge → trip → first spin → timing → trace/spectrum). Add to it when a stage teaches something.
- `README.md`: short signpost only (what, where it runs, status, one link per reader). Keep it short.
- `docs/THEORY.md` + `docs/img/*.svg`: physics and control strategy, mostly diagrams. Update when an
  algorithm, frame convention or timing changes.
- `docs/API.md`: map of the API (headers, contexts, DT groups, Kconfig, shell commands); update with every new
  function, property, option or command. Reference = Doxygen in the headers (`doxygen docs/Doxyfile`).
- `docs/INTEGRATION.md` (own motor), `docs/EXAMPLE_BOARD.md` (reference board and samples),
  `docs/CONTRIBUTING.md` (build, tests, lint, conventions, doc map).
- `docs/REVIEW_GUIDE.md`: walk-through of the code base for human review, with open review points; update the
  points when code they name changes.
- `CHANGELOG.md`: every user-visible change.

## Workspace and commands

T2 west workspace: topdir `/workdir` (holds `.west/`, `zephyr/`, `modules/hal/{cmsis_6,stm32}`),
this repo at `/workdir/spin` is the manifest repo (`west.yml` pins Zephyr v4.5.0 by SHA). Run west
from `/workdir`. The devcontainer (`.devcontainer/`) sets this up; `post-create.sh` runs
`west init -l spin && west update`.

```sh
# before committing: clang-format, checkpatch, GCC analyzer, all tests (incl. ASan/UBSan)
LINT_OUT=<outdir> spin/scripts/lint.sh          # --fix reformats; step names run a subset

# all tests + samples: native_sim runs them, native_sim/native/64 runs them under ASan + UBSan,
# nucleo_c542rc is build-only (catches ARM warnings)
west twister -T spin/tests -T spin/samples -p native_sim -p native_sim/native/64 -p nucleo_c542rc -O <outdir>

# one scenario
west twister -T spin/tests/lib/foc -p native_sim -s pmsm.lib.foc

# one ztest case, fastest loop
west build -p -b native_sim spin/tests/lib/foc -d <builddir>
<builddir>/zephyr/zephyr.exe -test="foc_pi::test_anti_windup"   # suite::test, '*' wildcards ok

# target build and flash (pyOCD; the C5 pack is installed by post-create.sh)
west build -b nucleo_c542rc <app> -d <builddir>
pyocd flash -t stm32c542rct6 <builddir>/zephyr/zephyr.hex
# console: /dev/ttyACM0, 115200 baud. Live registers: pyocd commander -t stm32c542rct6 -M attach
# -c halt -c "read32 <addr> <bytes>" -c go (reads return 0 while the core sleeps in idle)
```

USB access from the devcontainer needs a host udev rule for the ST-LINK (vendor 0483), see
`docs/HARDWARE.md`.

Keep build/twister output out of the repo (use a scratch dir). Zephyr compiles with
`-Wdouble-promotion -Werror`: use `f` suffixes, cast explicitly to `double` in test references.

To check codegen, disassemble the twister ARM build:
`/opt/toolchains/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-objdump -d <build>/zephyr/zephyr.elf`.

## Architecture

Layers (see the module layout and power-stage API in `docs/DESIGN.md`):

1. **Math core** — `include/pmsm/foc.h` + `lib/foc/` (`CONFIG_PMSM_FOC`). Plain C99, float32,
   **no Zephyr includes**, so it is portable and testable as-is. Contains the current loop (`foc.c`),
   duty history + observer (`observer.c`), PLL (`pll.c`), square-wave HF injection (`hfi.c`, `foc_hfi`; v2),
   the per-cycle ISR part (`cycle.c`: faults, forced angle, angle select) and the 1 kHz startup/speed sequencer (`seq.c`), which exchange
   `foc_cmd`/`foc_status`. Sim harness for the whole drive: `tests/sim/src/drive.c`. The plant model
   (`include/pmsm/plant.h`, `lib/plant/`, `CONFIG_PMSM_PLANT`) is plain C too, double precision, sim only.
2. **Motor subsystem** (`include/pmsm/motor.h`, `subsys/motor/motor.c`, `CONFIG_PMSM_MOTOR`, binding
   `dts/bindings/motor/pmsm,motor.yaml`) — `pmsm,motor` device: `foc_cycle_step` in the power-stage
   callback (no kernel calls), `foc_seq_step` in a motor thread every `CONFIG_PMSM_MOTOR_PERIOD_US`
   (must be whole kernel ticks: native_sim needs `CONFIG_SYS_CLOCK_TICKS_PER_SEC` raised). Single-writer
   `cmd`/`status` double buffers switched by an atomic counter. Shell commands in `motor_shell.c`
   (`CONFIG_PMSM_MOTOR_SHELL`). Excitation with the motor stopped (`motor_excite_*`,
   `CONFIG_PMSM_MOTOR_EXCITE`): its own current loop in the callback while STOP, source from the app (sounds:
   `samples/common/sound`, used by motor_basic and motor_demo). Tests: `tests/motor` (timer-driven sim power stage, simulated kernel
   time; `test_shell.c` via the dummy shell backend). Sample: `samples/motor_basic` (shell, native_sim).
3. **Power-stage driver class** (`include/pmsm/power_stage.h`, `drivers/power_stage/`,
   `CONFIG_PMSM_POWER_STAGE`) — the only per-MCU part: synchronised PWM + current/Vbus sampling, one
   callback per PWM cycle in ISR context, BRK reported in the sample flags. Deliberately not Zephyr's
   `pwm`/`adc` APIs. Done: `pmsm,sim-power-stage` (wraps the plant; extras in
   `include/pmsm/power_stage_sim.h`; `tick-period-us = 0` for deterministic stepping);
   `pmsm,stm32-power-stage` (`power_stage_stm32.c`, child of the TIM1 node: centre-aligned PWM, TIM1
   TRGO2 → ADC1 injected sequence ia/ib/ic/vbus before the peak, callback from the JEOS interrupt, GPIO
   half-bridge enables; C542 ADC pin remap via `adc-pin-remap`; sample `samples/power_stage_pwm`, user
   button toggles the bridge; optional `break-input`: TIM1 BKIN clears MOE in hardware, the ADC ISR polls
   BIF and reports `POWER_STAGE_FLAG_BREAK` once; `CONFIG_PMSM_POWER_STAGE_STM32_TIMING` measures the ADC
   interrupt, `power_stage_stm32_timing()` / shell `ps timing` in motor_basic). The header is registered with
   `zephyr_syscall_header()` so the `__subsystem` API section gets generated (out-of-tree requirement).

Demo sample `samples/motor_demo` (nucleo_c542rc; native_sim with `demo pot` / `sim load`): user button cycles five
applications driven by the IHM16M1 pot R17 (PC2, `aux-adc-channels` → `power_stage_stm32_read_aux()`): speed,
position, multiturn, haptic detent knob and zero friction (both torque mode, `motor_set_torque()` =
`FOC_SEQ_CURRENT`; 1 ms loop). Logic in plain C integers for both builds (`src/demos.c`, `tests/demos`), I/O and
shell in `src/main.c` (converts at the `motor_value` boundary only). A double tap on
the motor housing switches like the button (`src/touch.c`, plain C, `tests/touch`; front end on PA4 as the second
aux channel, `demo touch`, `scripts/touch_log.py`; bench recordings replayed as `tests/touch/src/trace_*.h`). On a switch: hold, stop, the
application's sound, restart. Printable guide `doc/motor_demo.pdf` from `scripts/gen_demo_pdf.py` (reportlab).

Bench sample `samples/hfi_bench` (v2, nucleo_c542rc; native_sim self-check): AS5600 reference encoder on I2C1 (`enc`
shell commands, calibration in `src/enc_cal.h`), a fixed-angle current loop with square-wave HF injection in its own
power-stage callback (`drive`), and the HF measurements (`hfi sweep/pol/turn`), no `pmsm,motor` device. Bench only:
the encoder never goes into the control loop.

`zephyr/module.yml` registers the module (cmake, Kconfig, `dts_root`; bindings and
`dts/bindings/vendor-prefixes.txt` with `pmsm`). Two cores, one per build (v6): Kconfig choice
`PMSM_FOC_FLOAT` (default; selects `FPU` + `FPU_SHARING`: ISR and thread both use float) / `PMSM_FOC_FIXED`
(`include/pmsm/foc_fixed.h` + `lib/foc_fixed/`, per unit Q3.28, for a Cortex-M33 without FPU). Same structure and
function names; only one is linked. The per-unit bases come from the devicetree at compile time
(`include/pmsm/scale.h`). `motor.h` uses `motor_value` (float SI / `int32_t` milli-SI); the numeric glue is
`subsys/motor/motor_float.c` or `motor_fixed.c` behind `motor_num.h`. The power-stage API is in raw units for both
(ADC counts, Q16 duties).

## Core conventions (`foc_fixed.h`, fixed build)

- Per unit Q3.28 `foc_q` (`int32_t`, ±8 bases), electrical angle `foc_ang` (`uint32_t`, 2³² = one turn, wraps
  for free), `int64_t` only where values outgrow the bases (multi-turn position, accumulators). Products by
  `foc_q_mul` (SMULL + rounding shift), saturating where a result can leave the range (`foc_q_sat`).
- Gains `struct foc_q_gain {m, sh}` (m · 2⁻ˢʰ), built at init from integer ratios (`foc_q_gain_ratio`); never
  float, not even at init (the fixed build must link no soft-float routine: check with `nm`).
- No division in the per-cycle path (`foc_q_recip`); 64-bit division only at init and in the 1 ms sequencer.
- Non-finite policy becomes saturation: every API function gets extreme-value tests (`INT32_MIN`/`MAX`, ±full
  scale, ±1 LSB, angle wraps) in `tests/lib/foc_fixed/src/test_extreme.c`; the sanitize scenario catches UB
  (no left shift of negative values: multiply).
- `foc_fixed.h` reuses the `foc.h` type and function names: never include both in one file.
- Shared test bodies in `tests/lib/foc` go through `tests/lib/foc/include/foc_test_core.h` (adapter per core);
  float tolerances never change for the fixed build's sake.

## Core conventions (`foc.h`)

- Amplitude-invariant Clarke; d at θ, q leads by 90°; electrical radians, SI units; duties 0..1.
- Vectors are small float structs passed/returned by value (FPU registers under hard-float ABI).
- Hot-path helpers are `FOC_INLINE` (`always_inline`): at `-Os` GCC otherwise emits out-of-line calls.
  Prefer forms that map to FPv5 instructions (`fminf`/`fmaxf` → VMAXNM/VMINNM, `roundf` → VRINTA,
  `sqrtf` with a provably non-negative argument → VSQRT without errno check). Verify in disassembly.
- **Non-finite policy**: functions that keep state, set limits or produce duties must always return
  finite, in-range values (NaN → neutral value, ±Inf saturates; `foc_sanitizef`). Linear transforms
  propagate NaN on purpose so faults stay visible; fault checks must be NaN-aware
  (`!(x >= min && x <= max)` or `isfinite()`). Add cases to `tests/lib/foc/src/test_nonfinite.c`:
  every new API function goes through its `bad[]` set (NaN, ±Inf, ±FLT_MAX, overflow-when-squared,
  sincos range, subnormals), each argument alone and all at once.
- Gains are derived from motor parameters (`foc_gains_*`); DT parameters are integers with unit
  suffixes, converted to float once at init.
- The FIT1036 + IHM16M1 parameters live once: `include/pmsm/motors/fit1036.h` (`FIT1036_RS`… in C) and
  `FIT1036_DT_MOTOR` from `dts/common/pmsm/fit1036.dtsi` (overlays). Use them, never copy the numbers.

## Rules

- Implement from first principles (textbook algorithms). Never copy code or structure from ST MCSDK,
  TI or other vendor motor libraries; avoid vendor-branded observers and single-shunt schemes.
- Doxygen comments use backslash commands (`\brief`, `\p`, `\param`, `\pre`, `\return`), never `@`.
- Source files start with `SPDX-License-Identifier: MIT`.
- Code follows Zephyr style: `zephyr/.clang-format` and `checkpatch.pl` with Zephyr's
  `.checkpatch.conf` (`scripts/lint.sh` checks both). `lib/` has no Zephyr includes, so no
  `ARRAY_SIZE` etc. there.
- Tests: one ztest suite per file in `tests/<area>/src/`; `testcase.yaml` lists tags as YAML lists
  (twister rejects space-separated strings).
