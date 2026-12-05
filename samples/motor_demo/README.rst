.. SPDX-License-Identifier: MIT

Motor demos
###########

Five small applications on the sensorless motor (``zero-speed = "hfi"``,
so the rotor is controlled down to standstill). The user button (B1)
cycles through them; the IHM16M1 speed trimmer R17 drives each one. The
green LED blinks the number of the running application every 2.5 s.

#. **Speed**: pot centre is 0 rpm (a small dead band holds position), right
   end +1000 rpm, left end -1000 rpm.
#. **Position**: the rotor follows the pot angle 1:1 over the pot's travel
   (``CONFIG_DEMO_POT_RANGE_DEG``, default 270°). Entering keeps the rotor
   where it is: that position belongs to the present pot angle.
#. **Multiturn**: pot in the lower half is the base position, in the upper
   half exactly 10 turns further clockwise (hysteresis 45/55 %). Entering in
   the upper half makes the present position the far one.
#. **Knob**: four detents 80° apart over 240°, detent 0 where the
   application starts, the others clockwise. A haptic detent in torque
   mode: between the end detents a detent torque that is 0 on a detent,
   rises stiffly to 50 mNm 8° away, falls to 15 mNm by 20° and stays there
   up to the midpoint, where it changes sign (no rest between two detents),
   with the friction compensated, so a detent is clearly felt, turning from
   detent to detent is light and it always snaps in; past detent 0 or
   3 a stiff wall reaching the full current within 10°. Damped on the 1 ms
   speed. The pot is not used.
#. **Zero friction**: torque mode (``motor_set_torque()``). The motor
   supplies the friction, so the rotor keeps any speed it is given by hand
   and stops when stopped by hand. The pot is not used. See below.

Build and flash (from the west topdir), then watch the console at 115200
baud::

   west build -b nucleo_c542rc spin/samples/motor_demo -d <build>
   pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex

The motor starts at power-up (HF lock and polarity test, about 0.3 s, the
rotor must be free) and stays running; the application switch keeps it in
closed loop. After a fault the button restarts it. The setup is that of
``samples/motor_basic`` (24 V, 0.8 A, 1000 rpm), plus R17 on PC2
(ADC1_IN10) as ``aux-adc-channels`` of the power stage.

Shell commands (the same on hardware and in the simulation):

.. code-block:: none

   uart:~$ demo next          # as the button
   uart:~$ demo app 3         # select directly
   uart:~$ demo pot           # show the pot reading
   uart:~$ demo pot 750       # override the pot (permille); "demo pot off" ends it
   uart:~$ demo show          # running application, last command, observer state

Check on the bench (Kconfig, ``prj.conf`` or ``-D`` on the build line):

- ``CONFIG_DEMO_CW_NEGATIVE``: set if positive motor positions turn
  counter-clockwise (depends on the phase wiring). Multiturn and knob count
  clockwise, the right half of the pot is clockwise.
- ``CONFIG_DEMO_POT_INVERT``: set if turning the pot to the right lowers
  ``demo pot``. R17 on the IHM16M1 does: ``boards/nucleo_c542rc.conf``
  sets it.
- ``CONFIG_DEMO_POT_RANGE_DEG``: the trimmer's mechanical travel. 270° is
  typical for single-turn trimmers but not checked for R17.

Zero friction
*************

Feeding the measured speed back as the speed setpoint does not make the
rotor free: the cascade holds position within ``speed-mode-lag-degrees``,
and the speed PI's integrator is itself a position spring, so a hand meets
up to the full current until the setpoint catches up. The application
therefore commands torque:

- friction feedforward from the friction curve measured on the drive
  (steady-state i_q in speed mode over speed; about 11 mNm from 30 to
  700 rpm, 17 mNm at 900 rpm on the bench, five times the 2.1 mNm
  standstill bearing friction), interpolated over the speed;
- plus the residual friction the curve misses, learnt per 100 rpm of
  speed (at most 5 mNm) from the unexplained torque J·dw/dt while the
  rotor coasts, with a 3 s time constant;
- an unexplained torque above 1 mNm is the hand, not friction: nothing is
  learnt from it, nor for 0.5 s after it. Friction is a function of the
  speed, a hand is not: learnt from the speed change alone, a light brake
  would be compensated and the rotor would speed up again once let go.
  Now a brake by hand slows the rotor like a real one, and it keeps the
  lower speed it reached;
- below 10 rpm the torque is 0: a stopped rotor stays stopped and starts
  freely.

This is the usual "transparency" scheme of haptic devices and
exoskeletons: an identified friction model as feedforward, an observer for
what it misses. The table is in ``src/main.c``; measure it again for
another motor or supply. Below about 70 rpm the detent torque (8 mNm,
not compensated by the motor device yet) can still stop the rotor.

A brake below 1 mNm is partly learnt as friction (slowly, like a real
residual), so the rotor creeps back up a little after it. ``demo show``
prints the unexplained torque and ``(hand)`` while learning is off: if the
speed noise on the bench trips the 1 mNm gate while coasting, raise
``DEMO_FREE_HAND_NM`` in ``src/demos.h``.
Above max-speed-rpm the drive cuts the torque in the direction of motion.

Simulation
**********

On ``native_sim`` the motor is the simulated FIT1036 with saliency and
sense noise (as ``tests/motor`` scenario ``pmsm.motor.hfi``), with low
viscous friction. There is no button or pot: use ``demo next`` and
``demo pot``. ``sim load <mNm>`` is the hand (a constant torque; negative
pushes forwards), ``sim friction 2`` adds the bearing friction::

   west build -b native_sim spin/samples/motor_demo -d <build>
   <build>/zephyr/zephyr.exe -uart_stdinout

   uart:~$ sim friction 2
   uart:~$ demo app 5
   uart:~$ sim load -10      # push for a moment ...
   uart:~$ sim load 0        # ... and let go: it keeps the speed
   uart:~$ demo show
