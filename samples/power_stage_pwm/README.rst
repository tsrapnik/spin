.. SPDX-License-Identifier: MIT

Power-stage check
#################

v1 milestones M5.1 and M5.2 (``docs/LOG.md``) on nucleo_c542rc + X-NUCLEO-IHM16M1:
the ``pmsm,stm32-power-stage`` driver runs TIM1 at 20 kHz and samples the three
shunt currents and the bus voltage every period.

- Phase a: 25 %, phase c: 75 %. Phase b alternates between 45 and 55 % every
  period; PA5 (CN10-11) goes high when the callback has just written 55 %.
- PA11 (CN10-14): ADC trigger, a pulse centred on the counter peak; its rising
  edge starts the conversions.
- The console prints currents and bus voltage averaged over 0.5 s, before and
  after offset calibration.
- The bridge starts disabled; the user button toggles it. **No motor**: the
  fixed duties would drive a DC current through the windings.

``CONFIG_SAMPLE_DC_CURRENT=y`` holds phases a, b, c at 50, 47 and 53 % instead:
with the motor connected about 0.13 A flows into phase b, which shows the
gate driver's dead time on OUTV (compare its edge delays against PA9 with and
without the motor).

Build and flash (from ``/workdir``)::

   west build -b nucleo_c542rc spin/samples/power_stage_pwm -d <build>
   pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex
