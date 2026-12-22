# spin

> [!WARNING]
> **For educational and research purposes only. No warranty, no liability.** This software is provided "as is",
> without warranty of any kind, as stated in the MIT license. It drives power electronics and moving parts: it can
> damage hardware and cause injury, and it is not designed, tested or certified for any product or safety-related
> use. The authors make no claim that it is free of third-party patents or other rights. Motor-control techniques
> are widely patented; checking whether a use infringes any patent in your jurisdiction is your responsibility.
> You use, build on or distribute it entirely at your own risk; the authors and contributors are not liable for any
> damage, loss or claim arising from it.

Sensorless field-oriented control (FOC) for permanent-magnet synchronous motors (PMSMs), as an out-of-tree Zephyr
module. Textbook algorithms, float32 or (without an FPU) fixed point, MCU-agnostic except for one power-stage
driver.

- Starts and runs **through zero speed** without a position sensor on motors with saliency (square-wave HF
  injection), and with align + I/f on any PMSM.
- On HF-injection motors it is **position-controlled**: multi-turn moves, a rotor turned away by hand returns to its
  position; plus a torque mode for haptics, detent-torque feedforward and sounds played through the stopped motor.

**Runs on** a NUCLEO-C542RC + X-NUCLEO-IHM16M1 + DFRobot FIT1036 (STM32 TIM1 + ADC1 power stage, three low-side
shunts), and on `native_sim` against a motor model in CI.

**Status:** v1 (sensorless speed control, 2026-11-29), v2 (zero speed, 2026-12-01), v3 (position control,
2026-12-02; low-speed accuracy target missed), v4 (touch on the motor housing, 2026-12-11) and v6 (fixed-point
build for MCUs without an FPU, 2026-12-16) are done, with bench tuning in between; v7 (split cycle: PWM and HF
injection at twice the controller rate) is implemented and tested in the simulation; on the bench the float build runs, the fixed build does not fit yet ([docs/LOG.md](docs/LOG.md), v7). Most of the code is not yet human-reviewed: see
[docs/REVIEW_GUIDE.md](docs/REVIEW_GUIDE.md). Changes: [CHANGELOG.md](CHANGELOG.md).

## Where to read on

| You want to… | Read |
|---|---|
| Use the API | [docs/API.md](docs/API.md) (map of headers, contexts, devicetree, Kconfig, shell); reference: Doxygen in [include/pmsm/](include/pmsm/), `doxygen docs/Doxyfile` |
| Understand the physics and maths | [docs/THEORY.md](docs/THEORY.md): frames, motor model, loops and gains, observer and PLL, HF injection, position control, timing, the housing touch, diagrams |
| Run your own motor | [docs/INTEGRATION.md](docs/INTEGRATION.md), then [docs/BRINGUP.md](docs/BRINGUP.md) (staged bring-up with the measurements) |
| Play with the example board | [docs/EXAMPLE_BOARD.md](docs/EXAMPLE_BOARD.md), [docs/HARDWARE.md](docs/HARDWARE.md) and the samples ([motor_basic](samples/motor_basic/README.rst), [motor_demo](samples/motor_demo/README.rst)) |
| Know why it is built this way | [docs/DESIGN.md](docs/DESIGN.md) (binding decisions, rejected alternatives, patents), [docs/LOG.md](docs/LOG.md) (engineering log) |
| Review or change the code | [docs/REVIEW_GUIDE.md](docs/REVIEW_GUIDE.md), [docs/CONTRIBUTING.md](docs/CONTRIBUTING.md) (build, tests, lint, conventions), [docs/FEATURES.md](docs/FEATURES.md) (backlog) |

License: MIT.
