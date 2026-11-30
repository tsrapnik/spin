.. SPDX-License-Identifier: MIT

HFI bench
#########

Bench sample for the v2 measurements (``docs/PLAN.md``, Z1): the AS5600 on
the DFRobot FIT1036 as the reference encoder (I2C1, PB6/PB7, 400 kHz), and a
fixed-angle current hold on the X-NUCLEO-IHM16M1. No ``pmsm,motor`` device:
the sample registers its own power-stage callback. ``nucleo_c542rc`` only.

.. code-block:: sh

   west build -b nucleo_c542rc spin/samples/hfi_bench -d <builddir>
   pyocd flash -t stm32c542rct6 <builddir>/zephyr/zephyr.hex

Encoder (``enc``):

- ``enc angle``: raw counts, mechanical angle, electrical angle once
  aligned, magnet status, AGC and magnitude.
- ``enc rate [n]``: time per read for ``n`` RAW ANGLE reads (one I2C
  transaction) and ``n`` fetches of the upstream ``ams,as5600`` driver (STATUS
  plus RAW ANGLE).
- ``enc noise [n]``: spread of ``n`` back-to-back reads at standstill, in
  counts, mechanical and electrical degrees. Run it with the bridge off and
  with ``drive hold 0 0`` (PWM switching, zero current).
- ``enc filter [sf [fth]]``: show or set the AS5600 slow filter (0 = 16x
  ... 3 = 2x) and fast-filter threshold (0 = off). Volatile: a power cycle
  restores the defaults; nothing is burned.
- ``enc align [mA [ms]]``: holds the current at 0, 90, 180, 270 and 0
  degrees electrical, averages 64 reads per point, prints each step against
  90 degrees, the direction and a quick electrical offset (about +-5 degrees
  electrical: cogging and friction stop the rotor short). Clears the
  correction of ``enc map``.
- ``enc map [mA [ms]]``: holds the current at 120 points per mechanical turn
  (default 1 A, 250 ms each), forward then backward, about 70 s. Prints each
  point (``map,f|b,<index>,<raw>``), then the offset, the friction
  hysteresis, the encoder error at 1 to 4 per turn, the cogging line and the
  residual. Sets the offset and the encoder correction for ``enc angle``
  (RAM only). Run it at two currents: encoder errors stay, mechanical ones
  double at half the current.
- ``enc watch``: toggles a line every 250 ms with AGC, magnitude (and its
  range over 2 s) and the magnet status, for setting the sensor's gap and
  centring it.

Current hold (``drive``):

- ``drive hold <deg el> <mA>``: the current loop holds a d current on a
  fixed angle (at most 1 A; trip at 2 A or on the break input). Calibrates
  the current offsets when the bridge is off.
- ``drive off``: bridge off, clears a trip.
- ``drive status``: on/off, trip reason, 10 ms averages of i_d, i_q, v_d,
  v_q and the bus voltage.
