#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Model of the motor housing with a resistor or capacitor to GND (LOG.md, v4, "Grounding the housing").

The windings drive the housing through C_wh with the bridge's common mode (three V_bus/3 edges each way per PWM
period). To GND: the stray C_s, the grounding part (R or C_g) and, touched, the body as R_b + C_b in series.
Prints the housing voltage and how much a touch changes two readings of it: the peak-to-peak value and the mean
of the rectified voltage. Assumed, not measured: edge time 50 ns, body resistance 1 kOhm.
"""
import numpy as np

C_WH = 450e-12  # windings to housing (measured)
C_S = 26e-12  # stray, from r = 0.945 released
V_BUS = 24.0
T_PWM = 1 / 36e3
DT = 1e-9
TAP = 36e-12  # body capacitance that gives the -7 % of a short tap
GRIP = 125e-12  # firm grip


def run(r, c_b=0.0, r_b=1e3, t_r=50e-9, spacing=3e-6, c_g=0.0):
    """One PWM period in the periodic steady state; states: housing and body capacitor voltage."""
    n = int(round(T_PWM / DT))
    c = C_WH + C_S + c_g
    if c_b:
        a = np.array([[-(1 / r + 1 / r_b) / c, 1 / (r_b * c)], [1 / (r_b * c_b), -1 / (r_b * c_b)]])
    else:
        a = np.array([[-1 / (r * c), 0], [0, -1e3]])
    b = np.array([C_WH / c, 0.0])
    w, v = np.linalg.eig(a)
    e = ((v * np.exp(w * DT)) @ np.linalg.inv(v)).real
    f = np.linalg.solve(a, (e - np.eye(2)) @ b).real
    du = np.zeros(n)  # dv_cm/dt, constant per step: the stepping is exact
    n_r = int(round(t_r / DT))
    for k in range(3):
        i = int((2e-6 + k * spacing) / DT)
        du[i : i + n_r] += V_BUS / 3 / t_r
        i += n // 2
        du[i : i + n_r] -= V_BUS / 3 / t_r

    def period(x):
        out = np.empty(n)
        for i in range(n):
            x = e @ x + f * du[i]
            out[i] = x[0]
        return x, out

    x_end, _ = period(np.zeros(2))
    x0 = np.linalg.solve(np.eye(2) - np.linalg.matrix_power(e, n), x_end)
    _, vh = period(x0)
    return {"pk": np.abs(vh).max(), "pp": vh.max() - vh.min(), "rms": np.sqrt((vh**2).mean()),
            "avg": np.abs(vh).mean()}


def row(name, **kw):
    rel = run(**kw)
    tap = run(c_b=TAP, **kw)
    grip = run(c_b=GRIP, **kw)
    close = run(**{**kw, "spacing": 0.2e-6})
    slow = run(**{**kw, "t_r": 70e-9})
    pct = lambda x, key: 100 * (x[key] / rel[key] - 1)
    print(f"{name:>8} {rel['pk']:6.2f} {rel['rms']:6.2f} | {pct(tap, 'pp'):6.2f} {pct(grip, 'pp'):6.2f} |"
          f" {pct(tap, 'avg'):6.2f} {pct(grip, 'avg'):6.2f} | {pct(close, 'pp'):7.1f} {pct(slow, 'pp'):7.1f}")


print("          V_pk  V_rms | peak-to-peak  | rectified mean| peak-to-peak, no touch")
print("                      |    tap   grip |    tap   grip | edges 0.2 us  edge 70 ns")
for r_g in (1e6, 220e3, 47e3, 10e3, 2.2e3, 470, 100, 33, 10):
    row(f"{r_g:.0f} R", r=r_g)
for c_g in (1e-9, 4.7e-9, 10e-9):
    row(f"{c_g * 1e9:.1f} nF", r=1e6, c_g=c_g)
