.. SPDX-License-Identifier: MIT

Power-stage PWM check
#####################

Milestone M5.1 (``docs/PLAN.md``): the ``pmsm,stm32-power-stage`` driver
outputs fixed duties of 25, 50 and 75 % on TIM1 channels 1..3 (PA8, PA9,
PA10). The per-cycle callback rewrites them and toggles PA5 (CN10-11, LED
LD1). The bridge enables stay off, so it is safe with or without the
X-NUCLEO-IHM16M1.

Build and flash (from ``/workdir``)::

   west build -b nucleo_c542rc spin/samples/power_stage_pwm
   west flash

What to see on the scope:

- PA8/PA9/PA10 at 20 kHz (50 us), high 12.5/25/37.5 us, all pulses centred
  on the same instant (centre alignment).
- PA5 edges every 50 us, half-way between the high pulses: the update event
  at the counter peak, centre of the low-side on-time.
