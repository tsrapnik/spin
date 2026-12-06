#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Capture a per-cycle motor trace on the target and analyse its spectrum.

Needs a firmware with CONFIG_PMSM_MOTOR_TRACE (samples/motor_basic on
nucleo_c542rc has it), the shell on a serial port nobody else holds, and
pyOCD for reading the buffer. See docs/BRINGUP.md, stage 10.

  capture: motor start <rpm>, wait, motor trace <div>, motor stop, then read
           the buffer over SWD (pyOCD savemem; the core is halted briefly, so
           only after the motor is stopped)
  analyse: statistics and line amplitudes at multiples of the electrical and
           mechanical frequency

  scripts/motor_trace.py capture --rpm 400 --div 10 -o t400.bin
  scripts/motor_trace.py analyse t400.bin --div 10 --pole-pairs 11 --psi 0.0096

Run it with python3 -I from outside the build tree.
"""

import argparse
import re
import subprocess
import sys
import time

SAMPLE_FLOATS = 7  # omega, omega_f, e_mag, id, iq, hf_eps, hf_w (struct motor_trace_sample)


def capture(args):
    import serial

    s = serial.Serial(args.port, 115200, timeout=0.3)

    def cmd(c, wait):
        s.reset_input_buffer()
        s.write((c + "\r").encode())
        time.sleep(wait)
        out = s.read(20000).decode(errors="replace")
        print(out.strip())
        return out

    if not cmd("motor status", 0.5):
        sys.exit("no shell answer: is a serial monitor holding the port? (reset may help)")
    cmd("motor stop", 0.5)
    cmd(f"motor start {args.rpm}", args.settle)
    out = cmd(f"motor trace {args.div}", 3.0)
    cmd("motor status", 0.5)
    cmd("motor stop", 0.5)
    m = re.search(r"(\d+) samples every \d+ cycles at (0x[0-9a-f]+) \((\d+) bytes", out)
    if not m:
        sys.exit("no trace address in the output")
    size = int(m.group(1)) * int(m.group(3))
    subprocess.run(["pyocd", "commander", "-t", args.target, "-M", "attach", "-c", "halt",
                    "-c", f"savemem {m.group(2)} {size} {args.output}", "-c", "go"],
                   check=True, capture_output=True)
    print(f"saved {size} bytes to {args.output}")


def line(x, f, fs):
    """Amplitude of the sinusoid at f (Hann window, single-frequency DFT)."""
    import numpy as np

    n = len(x)
    w = np.hanning(n)
    t = np.arange(n) / fs
    return 2.0 * abs(np.sum((x - x.mean()) * w * np.exp(-2j * np.pi * f * t))) / w.sum()


def analyse(args):
    import numpy as np

    fs = args.f_pwm / args.div
    rpm = 2.0 * np.pi / 60.0
    for fn in args.files:
        a = np.fromfile(fn, dtype="<f4").reshape(-1, SAMPLE_FLOATS)
        om, omf, e, i_d, i_q, _eps, _hw = a.T
        pp = args.pole_pairs
        fe = om.mean() / (2.0 * np.pi)
        fm = fe / pp
        sig = {
            "pll rpm": om / pp / rpm,
            "fed back rpm": omf / pp / rpm,
            "emf V": e,
            "id mA": i_d * 1e3,
            "iq mA": i_q * 1e3,
        }
        print(f"{fn}: {len(a)} samples at {fs:.0f} Hz ({len(a) / fs:.3f} s), "
              f"f_e {fe:.1f} Hz, f_m {fm:.2f} Hz")
        for k, x in sig.items():
            print(f"  {k:13s} mean {x.mean():9.3f}  sd {x.std():8.3f}  "
                  f"min {x.min():9.3f}  max {x.max():9.3f}")
        lines = [("f_m", fm), ("2 f_m", 2 * fm), ("f_e", fe), ("2 f_e", 2 * fe),
                 ("2 f_e - 2 f_m", 2 * fe - 2 * fm), ("2 f_e + 2 f_m", 2 * fe + 2 * fm),
                 ("6 f_e", 6 * fe), ("12 f_e", 12 * fe)]
        if args.slots:
            lines.append((f"{args.slots} f_m", args.slots * fm))
        print(f"  {'line':14s} {'Hz':>7s} {'pll rpm':>8s} {'emf %':>7s} {'iq mA':>7s} {'id mA':>7s}")
        for name, f in lines:
            if f >= fs / 2:
                continue
            print(f"  {name:14s} {f:7.1f} {line(sig['pll rpm'], f, fs):8.2f} "
                  f"{100.0 * line(e, f, fs) / e.mean():7.2f} {line(sig['iq mA'], f, fs):7.1f} "
                  f"{line(sig['id mA'], f, fs):7.1f}")
        if args.psi:
            print(f"  speed from the EMF: {e.mean() / (pp * args.psi) / rpm:.1f} rpm "
                  f"(psi {args.psi} Wb)")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--rpm", type=int, default=400)
    c.add_argument("--div", type=int, default=10, help="PWM cycles per sample")
    c.add_argument("--settle", type=float, default=3.0, help="s from start to trace")
    c.add_argument("--port", default="/dev/ttyACM0")
    c.add_argument("--target", default="stm32c542rct6")
    c.add_argument("-o", "--output", required=True)
    a = sub.add_parser("analyse")
    a.add_argument("files", nargs="+")
    a.add_argument("--div", type=int, default=10)
    a.add_argument("--f-pwm", type=float, default=36000.0,
                   help="PWM frequency, Hz (pwm-frequency-hz; traces before 2026-12-02: 20000)")
    a.add_argument("--pole-pairs", type=int, default=11)
    a.add_argument("--psi", type=float, default=0.0, help="flux linkage, Wb (optional)")
    a.add_argument("--slots", type=int, default=24, help="stator slots (0: skip that line)")
    args = p.parse_args()
    capture(args) if args.cmd == "capture" else analyse(args)


if __name__ == "__main__":
    main()
