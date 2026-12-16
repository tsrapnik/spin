.. SPDX-License-Identifier: MIT

Motor basic
###########

A ``pmsm,motor`` device on a power stage, commanded from the shell. On
``native_sim`` the power stage is ``pmsm,sim-power-stage`` (the plant model
of a DFRobot FIT1036, see ``docs/HARDWARE.md``); on ``nucleo_c542rc`` it is
the X-NUCLEO-IHM16M1 with a real FIT1036 (``pmsm,stm32-power-stage``).

Build and run (from the west topdir):

.. code-block:: sh

   west build -b native_sim spin/samples/motor_basic -d <builddir>
   <builddir>/zephyr/zephyr.exe -uart_stdinout

Commands (speeds in mechanical rpm, the sign is the direction; the device
name is optional and defaults to the first motor; the full list is in
``docs/API.md``, "Shell"):

.. code-block:: none

   uart:~$ motor start 500
   uart:~$ motor speed 700
   uart:~$ motor status
   motor: run
     speed   700.0 rpm (ref 700.0, target 700.0), pll 700.0
     i_dq    0.000 0.404 A
     v_dq    -0.49 10.32 V
     vbus    24.00 V, emf 8.87 V
     late    0
   uart:~$ motor stop

``motor start`` calibrates the current-sense offsets, then runs align, I/f
and closed loop (the native_sim overlay; the nucleo overlay starts with HF
injection instead); ``motor stop`` lets the motor coast and clears a fault.
With HF injection (``zero-speed = "hfi"``) there are also ``motor pos <deg>
[rpm]`` (position relative to where the closed loop began), ``motor filter``,
``motor observer``, ``motor gains`` and ``motor align`` (places the per-turn
detent feedforward after power-up).

On native_sim, ``sim`` acts on the simulated motor (1 mNm per rad/s viscous
friction from the overlay):

.. code-block:: none

   uart:~$ sim load 100       # 100 mNm load step: iq rises, speed dips and recovers
   uart:~$ sim show           # true speed, current, torque and loads
   uart:~$ sim friction 20    # Coulomb friction, mNm
   uart:~$ sim vbus 8000      # bus to 8 V: under-voltage fault ("motor stop" clears it)

At 24 V the bridge runs out of voltage at about 980 rpm with this friction:
higher targets settle there (``v_dq`` at about 12.5 V).

Sounds
******

With the motor stopped, ``sound`` plays short arcade-style effects through
the motor (``samples/common/sound``): a square-wave synthesiser runs once per PWM
cycle as the motor's excitation source (``motor_excite_start()``) and sets
an alternating d current, which makes the windings and the rotor vibrate
without turning it. The motor library only drives the current; the tunes
live here.

.. code-block:: none

   uart:~$ sound list
   uart:~$ sound play coin          # 300 mA by default
   uart:~$ sound play powerup 500   # amplitude in mA, clamped to max-current
   uart:~$ sound play coin 300 0    # axis in deg el from the d axis (default 30)
   uart:~$ sound axis 45            # axis for every later sound
   uart:~$ sound stop

``sound play`` refuses while the motor runs, and for a few seconds after a
stop from speed (the rotor may still be coasting;
``CONFIG_PMSM_MOTOR_EXCITE_SETTLE_MS``). Tones well above the excitation
loop's bandwidth (``excite-bandwidth-hz``, 1 kHz by default) come out
quieter.

On the NUCLEO-C542RC + IHM16M1 the overlay is set up for a 24 V supply
with a current limit of about 1.5 A: 0.8 A maximum, 2 A trip, 20 V
under-voltage trip, 1000 rpm maximum (the 24 V no-load voltage limit is
about 1130 rpm). For 12 V runs lower ``vbus-min`` to 9 V and
``max-speed-rpm`` to 500 (the 12 V voltage limit is about 560 rpm). It
starts and runs through zero speed with HF injection (``zero-speed =
"hfi"``): the motor hums below the HFI off speed and holds at
``motor start 0``. Remove those two lines from the overlay for the v1
align and I/f start (0.5 A). Secure the motor, then::

   west build -b nucleo_c542rc spin/samples/motor_basic -d <build>
   pyocd flash -t stm32c542rct6 <build>/zephyr/zephyr.hex

Fixed-point build (no FPU needed; 20 kHz PWM, see the overlay)::

   west build -b nucleo_c542rc spin/samples/motor_basic -d <build> -- \
      -DCONFIG_PMSM_FOC_FIXED=y -DCONFIG_FPU=n \
      -DEXTRA_DTC_OVERLAY_FILE=$PWD/spin/samples/motor_basic/boards/nucleo_c542rc_fixed.overlay

and on the console (``/dev/ttyACM0``, 115200 baud): ``motor status`` (vbus
should read the supply), ``motor start 400``, ``motor status``,
``motor stop``. ``ps timing`` prints the ADC interrupt timing
(``late`` must stay 0) and ``motor trace <n>`` records a per-cycle trace
(``scripts/motor_trace.py``). EN/FAULT going low (STSPIN830 over-current or
over-temperature) stops the motor with a ``break`` fault.
