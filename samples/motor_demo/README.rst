.. SPDX-License-Identifier: MIT

Motor demos
###########

Five small applications on the sensorless motor (``zero-speed = "hfi"``,
so the rotor is controlled down to standstill). The user button (B1) or a
**double tap on the motor** (housing or rotor, one hand) cycles through
them. The housing is the touch electrode: the bridge's switching edges
drive it through the winding capacitance, a hand loads it, and a small
add-on circuit on PA4 (``docs/HARDWARE.md``, "Housing touch front end")
turns its swing into a voltage (``src/touch.c``; it works in every
application while the drive is on). Two quick taps (20 to 180 ms each,
the second starting within 0.19 s of the first, the first after 0.5 s
without a touch, or 0.3 s after a double tap) count when the second is
released; one tap, a grab, a
hand close to the motor or a hand turning the rotor do not. While the
motor current is above 0.25 A (a hand forcing the rotor) taps are not
evaluated. Without the add-on only the button
switches. The IHM16M1 speed trimmer R17 drives each
application. The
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
   mode, always: around the present detent a detent torque that is 0 within
   0.5° of it (above the HFI angle noise at rest; cogging and friction hold
   the rotor), rises to 58 mNm 19° further, falls to 15 mNm by 28° and
   stays there up to the midpoint, with the friction compensated
   beyond 4°, so a detent is clearly felt, turning from detent to detent is
   light and it always snaps in. The present detent changes only 3° past
   the midpoint (angle noise there cannot flip the torque); there the
   torque snaps round at once: the next detent pulls with at least 30 mNm
   until the rotor reaches its peak, then along the profile. Past detent 0
   or 3 the same rise to 58 mNm, then a wall reaching the full current 10°
   further. Damped with ζ 0.7: in the 0.5° band on the drive's smooth speed,
   from 3° past it on the 1 ms speed. Above 600 rpm the knob only brakes,
   never drives. The pot is not used.
#. **Zero friction**: torque mode (``motor_set_torque()``). The motor
   supplies the friction, so the rotor keeps any speed it is given by hand
   and stops when stopped by hand. The pot is not used. See below.

Each application has its own sound. On a switch the motor holds at 0 and
stops, plays the new application's sound through the motor itself
(``samples/common/sound``, ``CONFIG_DEMO_SOUND_MA``), then starts again: a
new HF lock, so the positions count from there. Speed revs up, position
locks on, multiturn winds up, the knob clicks, zero friction glides. At
power-up and on a restart after a fault the motor first runs briefly
(start, hold, stop) so the sound plays on a known axis (30 deg el off the
rotor's d axis), then the same. ``doc/motor_demo.pdf`` is a
one-page A4 sheet to print and put next to the demo: per application its
sound as a picture and a pitch curve, what to do, how it works, and a
storyboard of the motion (``scripts/gen_demo_pdf.py`` makes it from the
tunes in ``sound.c``; needs reportlab).

Build and flash (from the west topdir), then watch the console at 115200
baud::

   west build -b nucleo_c542rc spin/samples/motor_demo -d <build>
   pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex

Fixed-point build (no FPU needed; 20 kHz PWM, see the overlay)::

   west build -b nucleo_c542rc spin/samples/motor_demo -d <build> -- \
      -DCONFIG_PMSM_FOC_FIXED=y -DCONFIG_FPU=n \
      -DEXTRA_DTC_OVERLAY_FILE=$PWD/spin/samples/motor_basic/boards/nucleo_c542rc_fixed.overlay

The motor starts at power-up (HF lock and polarity test, about 0.3 s, the
rotor must be free), and again after each switch. Once after power-up it
turns 90° forward and back at 10 rpm (about 4.5 s, leave the knob alone) to
place the per-turn detent feedforward (``motor_align_detent()``,
``detent-feedforward-mech``); the console prints the result. After a fault the button restarts it. The setup is that of
``samples/motor_basic`` (24 V, 0.8 A, 1000 rpm), plus R17 on PC2
(ADC1_IN10) and the touch front end on PA4 (ADC1_IN4) as
``aux-adc-channels`` of the power stage.

Shell commands (the same on hardware and in the simulation):

.. code-block:: none

   uart:~$ demo next          # as the button
   uart:~$ demo app 3         # select directly
   uart:~$ demo pot           # show the pot reading
   uart:~$ demo pot 750       # override the pot (permille); "demo pot off" ends it
   uart:~$ demo show          # running application, last command, observer state
   uart:~$ demo log 10        # i_q and speed every 10 ms for 10 s (diagnostics, CSV)
   uart:~$ demo touch         # housing touch: ratio, baseline, state; cost of the ADC read and
                              # the detector since the last call (min = no PWM interrupt inside)
   uart:~$ demo touch cost    # nucleo: cost of one detector step without the PWM interrupt
   uart:~$ ps timing          # nucleo: ADC interrupt timing since the last call
   uart:~$ demo touch log 10  # the touch input every 1 ms for 10 s (scripts/touch_log.py)
   uart:~$ demo touch 100     # no front end (simulation): lower the ratio by 100 permille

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
therefore commands torque.

Friction compensation alone ("transparency": the measured friction curve
as feedforward plus a learnt residual) does not keep the speed either: any
error of the friction model drives the speed to where model and real
friction agree, and a finger looks just like friction, so it is learnt and
the rotor speeds up again once let go. What the demo should do (a hand
sets the speed, the rotor keeps it) is a speed hold that a hand overrides:

- **free** (a hand on it, or just let go): friction curve feedforward
  (bench: 5 mNm at 10 rpm, 9 mNm at 100–200 rpm, rising to 17 mNm at
  900 rpm) plus the residual estimate, nothing else; the hand moves the
  rotor freely;
- once J·dw/dt stays steady (within 1 mNm) and below 1.5 mNm for 0.2 s,
  the hand is gone: the present speed is **held**. Nothing is learnt
  from that window: a steady finger looks just like friction;
- holding: feedforward, residual and 1 mNm per 8 rpm back towards the
  held speed; more than 8 rpm off is a hand: free again. Within 3 rpm the
  residual the curve misses keeps being learnt (1 s, at most 5 mNm),
  further off not, so a finger is not learnt as friction;
- below 10 rpm the torque is 0: a stopped rotor stays stopped and starts
  freely; below 30 rpm no speed is held.

So a hard spin keeps spinning, a finger slows it and it keeps the lower
speed, a push speeds it up again. ``demo show`` prints whether it is
holding, the held speed, the residual and J·dw/dt; ``demo kick <mNm> <ms>``
adds a torque as a hand would. The friction curve must be right: an error
of 1–2 mNm is a speed every coast drifts to. The table is in
``src/main.c``; measure it again for another motor or supply (app 1,
``demo pot``, mean i_q over ``demo log 3``). Below about
70 rpm the detent torque (8 mNm, not compensated by the motor device yet)
can still stop the rotor. Above max-speed-rpm the drive cuts the torque in
the direction of motion.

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
