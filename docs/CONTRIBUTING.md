# Contributing: build, test, lint, conventions

How the repository is organised for development, how to run the tests and checks, and the rules code has to
follow. The design rules that are binding for new work are in [DESIGN.md](DESIGN.md) (finished phases) and
[PLAN.md](PLAN.md) (current phase); read both before designing anything.

## Workspace

A west T2 workspace: the topdir holds `.west/`, `zephyr/` and `modules/hal/{cmsis_6,stm32}`; this repository is the
manifest repository (`west.yml` pins Zephyr by SHA). Run west from the topdir. The devcontainer
(`.devcontainer/`) sets it up (`post-create.sh`: `west init -l spin && west update`, pyOCD target pack). USB access
to the ST-LINK from the container needs a host udev rule ([HARDWARE.md](HARDWARE.md#flashing-from-the-devcontainer)).

Keep build and twister output out of the repository (use a scratch directory; `build/` is ignored).

## Tests

```sh
# everything: native_sim runs the tests, native_sim/native/64 runs them under ASan + UBSan,
# nucleo_c542rc builds them (catches ARM warnings)
west twister -T spin/tests -T spin/samples -p native_sim -p native_sim/native/64 -p nucleo_c542rc -O <outdir>

# one scenario
west twister -T spin/tests/lib/foc -p native_sim -s pmsm.lib.foc

# one ztest case, the fastest loop
west build -p -b native_sim spin/tests/lib/foc -d <build>
<build>/zephyr/zephyr.exe -test="foc_pi::test_anti_windup"   # suite::test, '*' wildcards
```

| Suite | Directory | Tests |
|---|---|---|
| `pmsm.lib.foc` | [tests/lib/foc](../tests/lib/foc/) | Unit tests of the math core, one file per module, plus `test_nonfinite.c` (every API function against NaN, ±Inf, ±FLT_MAX, subnormals); `test_split.c` (split cycle) |
| `pmsm.sim` | [tests/sim](../tests/sim/) | Closed-loop scenarios: plant + `foc_cycle` + `foc_seq` in a plain loop (`src/drive.c`), no devices, deterministic: current loop, startup, speed loop, faults, observer, HF injection (start, robustness, saliency), low speed, position control. `pmsm.sim.fixed`: the drive suites on the fixed-point core (`src/drive_fixed.c`). `pmsm.sim.split`, `.split3`, `.fixed.split`: the same with the split cycle (`CONFIG_TEST_DRIVE_DIV` = N) |
| `pmsm.power_stage.sim` | [tests/power_stage](../tests/power_stage/) | The sim power-stage driver against the API contract, closed loop through the API, sense noise |
| `pmsm.touch` | [tests/touch](../tests/touch/) | The double-tap detector of `samples/motor_demo` (`src/touch.c`) on synthetic housing traces |
| `pmsm.demos` | [tests/demos](../tests/demos/) | The integer applications of `samples/motor_demo` (`src/demos.c`) against double-precision references: speed and position maps, knob profile and damping, zero friction, int32 extremes |
| `pmsm.motor`, `pmsm.motor.hfi` | [tests/motor](../tests/motor/) | The motor device on the sim power stage (timer-driven, simulated kernel time): start/stop, faults, HFI, position, excitation, shell (dummy backend), trace. `*.split` (`split.overlay`): 40 kHz PWM with `control-divider` 2, overrun fault |
| `pmsm.sample.*` | samples | Build checks; the native_sim samples have console self-checks |

Every suite also runs as `.sanitize` (ASan + UBSan on native_sim/native/64); `pmsm.lib.foc` and `pmsm.motor` also
as `.build` on nucleo_c542rc. The sim scenarios take minutes (`timeout: 900`).

Rules: one ztest suite per file in `tests/<area>/src/`; `testcase.yaml` lists tags as YAML lists (twister rejects
space-separated strings). Zephyr compiles with `-Wdouble-promotion -Werror`: use `f` suffixes, cast explicitly to
`double` in test references.

## Lint (before every commit)

```sh
LINT_OUT=<outdir> spin/scripts/lint.sh          # all steps
spin/scripts/lint.sh --fix format               # reformat
```

Steps: `format` (clang-format with `zephyr/.clang-format`), `checkpatch` (Zephyr's checkpatch configuration), `sca`
(GCC `-fanalyzer` on the nucleo build; only findings in this module fail), `tests` (the twister run above).

## Hardware

```sh
west build -b nucleo_c542rc <app> -d <build>
pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex
# console: /dev/ttyACM0, 115200 baud
# live registers: pyocd commander -t stm32c542rct6 -M attach -c halt -c "read32 <addr> <bytes>" -c go
```

Check the per-cycle codegen by disassembling the ARM build
(`arm-zephyr-eabi-objdump -d <build>/zephyr/zephyr.elf`) and the interrupt budget with `ps timing` (motor_basic):
`late` must stay 0, the run time below 80 % of the PWM period.

## Code conventions

- Implement from first principles (textbook algorithms). Never copy code or structure from vendor motor libraries
  (ST MCSDK, TI, …); no vendor-branded observers or single-shunt schemes. Check the IP rules in DESIGN.md and
  PLAN.md before adding a technique.
- `lib/` is plain C99 without Zephyr includes (no `ARRAY_SIZE` etc.), so it stays portable and host-testable.
- Non-finite policy: functions that keep state, set limits or produce duties return finite, in-range values (NaN →
  neutral, ±Inf saturates, `foc_sanitizef`); linear transforms propagate NaN; fault checks are NaN-aware
  (`!(x >= min && x <= max)`). Every new API function goes through `tests/lib/foc/src/test_nonfinite.c`.
- Hot-path helpers are `FOC_INLINE` (always inline); prefer forms that map to FPv5 instructions and verify in the
  disassembly.
- Gains are derived from motor parameters; devicetree parameters are integers with unit suffixes.
- Motor parameters of the reference motor live once (`fit1036.h`, `fit1036.dtsi`): use them, never copy numbers.
- Doxygen comments use backslash commands (`\brief`, `\p`, `\param`, `\pre`, `\return`), never `@`.
- Every source file starts with `SPDX-License-Identifier: MIT`; Zephyr code style.

## Documentation

| File | Content | Update when |
|---|---|---|
| [README.md](../README.md) | Signpost: what, where it runs, status, links | Status or scope changes |
| [THEORY.md](THEORY.md) + `img/*.svg` | Physics, maths, control strategy, diagrams | An algorithm, frame convention or timing changes |
| [API.md](API.md) | Map of the API, contexts, DT, Kconfig, shell | An API, property, option or command is added or changed |
| [INTEGRATION.md](INTEGRATION.md) | Own motor and board, step by step | The integration steps change |
| [EXAMPLE_BOARD.md](EXAMPLE_BOARD.md), [HARDWARE.md](HARDWARE.md) | The reference hardware | The setup changes |
| [BRINGUP.md](BRINGUP.md) | Staged bring-up with measurements | A stage teaches something |
| [DESIGN.md](DESIGN.md) | Binding decisions of finished phases, module layout, power-stage contract | A phase ends, or a decision changes |
| [PLAN.md](PLAN.md) | The current phase | Progress |
| [LOG.md](LOG.md) | Engineering log, append-only | After every step |
| [FEATURES.md](FEATURES.md) | Backlog | Something is deferred |
| [REVIEW_GUIDE.md](REVIEW_GUIDE.md) | Walk-through for reviewing the code base | Structure or a reviewed area changes |
| [CHANGELOG.md](../CHANGELOG.md) | User-visible changes | Every change users see |

The diagrams `img/timing.svg`, `timing-half.svg`, `timing-split.svg` and `hfi-timing.svg` are generated by
[scripts/gen_timing_svg.py](../scripts/gen_timing_svg.py), [scripts/gen_split_svg.py](../scripts/gen_split_svg.py)
and [scripts/gen_hfi_svg.py](../scripts/gen_hfi_svg.py);
the motor_demo guide PDF by [scripts/gen_demo_pdf.py](../scripts/gen_demo_pdf.py) (reportlab); the GitHub social
preview `img/social-preview.png` by [scripts/gen_social_preview.py](../scripts/gen_social_preview.py) (Pillow).
