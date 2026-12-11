#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""One-page A4 sheet for samples/motor_demo: per demo a picture of its sound
(with the pitch curve of the real tune, parsed from samples/common/sound/sound.c),
what it does, and a storyboard of the motion.

    python3 scripts/gen_demo_pdf.py [out.pdf]   # needs reportlab

Default output: samples/motor_demo/doc/motor_demo.pdf
"""

import math
import re
import sys
from pathlib import Path

from reportlab.lib.colors import Color, HexColor, white
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfgen.canvas import Canvas
from reportlab.platypus import Paragraph

ROOT = Path(__file__).resolve().parent.parent
SOUND_C = ROOT / "samples/common/sound/sound.c"
OUT = ROOT / "samples/motor_demo/doc/motor_demo.pdf"

INK = HexColor("#1d2330")
GREY = HexColor("#7a8191")
LIGHT = HexColor("#e7e9ee")

DEMOS = [
    {
        "n": 1, "name": "Speed", "tune": "speed", "color": HexColor("#d9480f"),
        "say": "vroom – VROOOM", "hint": "an engine revving",
        "do": [
            ("Pot right", "clockwise, faster up to 1000 rpm"),
            ("Pot left", "counter-clockwise"),
            ("Pot centre", "stops and holds"),
        ],
    },
    {
        "n": 2, "name": "Position", "tune": "position", "color": HexColor("#1971c2"),
        "say": "ping · ping · PIIING", "hint": "a target locking on",
        "do": [
            ("Turn the pot", "the rotor follows 1:1"),
            ("Push the rotor away", "it springs back"),
        ],
    },
    {
        "n": 3, "name": "Multiturn", "tune": "multiturn", "color": HexColor("#2f9e44"),
        "say": "whoop whoop whoop↑", "hint": "winding up",
        "do": [
            ("Pot past the middle", "<b>10 turns</b> clockwise"),
            ("Pot back", "10 turns back home"),
        ],
    },
    {
        "n": 4, "name": "Knob", "tune": "knob", "color": HexColor("#9c36b5"),
        "say": "click · click · click · THUD", "hint": "clicks, then a stop",
        "do": [
            ("Turn the rotor by hand", "4 clicks, 80° apart"),
            ("Past the ends", "a wall"),
        ],
    },
    {
        "n": 5, "name": "Zero friction", "tune": "freewheel", "color": HexColor("#0c8599"),
        "say": "wheeee…", "hint": "gliding on ice",
        "do": [
            ("Spin the rotor by hand", "it keeps spinning"),
            ("Stop it with a finger", "it stays stopped"),
        ],
    },
]


def parse_tunes(path):
    """{name: [(f0, f1, ms)]} from the NOTE/GLIDE/REST arrays of sound.c (f = 0: rest)."""
    src = path.read_text()
    tunes = {}
    for m in re.finditer(r"static const struct note (\w+)\[\] = \{(.*?)\};", src, re.S):
        notes = []
        for t in re.finditer(r"(NOTE|GLIDE|REST)\(([^)]*)\)", m.group(2)):
            a = [int(x) for x in t.group(2).split(",")]
            kind = t.group(1)
            if kind == "NOTE":
                notes.append((a[0], a[0], a[1]))
            elif kind == "GLIDE":
                notes.append((a[0], a[1], a[2]))
            else:
                notes.append((0, 0, a[0]))
        tunes[m.group(1)] = notes
    return tunes


def fade(c, a):
    """Colour c mixed towards white, a = 1: c, 0: white."""
    return Color(1 - a * (1 - c.red), 1 - a * (1 - c.green), 1 - a * (1 - c.blue))


def pol(cx, cy, r, deg):
    """Point at angle deg (0 = up, clockwise positive), mm -> points."""
    t = math.radians(deg)
    return (cx + r * math.sin(t)) * mm, (cy + r * math.cos(t)) * mm


def arc_arrow(c, cx, cy, r, a0, a1, col, w=1.2, head=1.8):
    """Arc from a0 to a1 (deg, clockwise positive) with an arrow head at a1."""
    c.setStrokeColor(col)
    c.setFillColor(col)
    c.setLineWidth(w)
    p = c.beginPath()
    n = max(8, int(abs(a1 - a0) / 6))
    for k in range(n + 1):
        x, y = pol(cx, cy, r, a0 + (a1 - a0) * k / n)
        p.moveTo(x, y) if k == 0 else p.lineTo(x, y)
    c.drawPath(p, stroke=1, fill=0)
    # Head: tangent direction at a1.
    s = 1 if a1 > a0 else -1
    tip = pol(cx, cy, r, a1 + s * 4)
    base = math.radians(a1)
    nx, ny = math.sin(base), math.cos(base)
    b1 = ((cx + (r + head * 0.6) * nx) * mm, (cy + (r + head * 0.6) * ny) * mm)
    b2 = ((cx + (r - head * 0.6) * nx) * mm, (cy + (r - head * 0.6) * ny) * mm)
    p = c.beginPath()
    p.moveTo(*tip)
    p.lineTo(*b1)
    p.lineTo(*b2)
    p.close()
    c.drawPath(p, stroke=0, fill=1)


def rotor(c, cx, cy, r, ang, col, ghosts=(), label=None):
    """Motor seen from the front: disc, hub, pointer at ang; faded ghost pointers for motion."""
    c.setLineWidth(0.6)
    c.setStrokeColor(INK)
    c.setFillColor(LIGHT)
    c.circle(cx * mm, cy * mm, r * mm, stroke=1, fill=1)
    for k, g in enumerate(ghosts):
        a = 0.15 + 0.5 * (k + 1) / (len(ghosts) + 1)
        c.setStrokeColor(fade(col, a))
        c.setLineWidth(1.6)
        c.line(cx * mm, cy * mm, *pol(cx, cy, r * 0.85, g))
    c.setStrokeColor(col)
    c.setLineWidth(2.0)
    c.line(cx * mm, cy * mm, *pol(cx, cy, r * 0.85, ang))
    c.setFillColor(col)
    c.circle(*pol(cx, cy, r * 0.85, ang), 0.9 * mm, stroke=0, fill=1)
    c.setFillColor(INK)
    c.circle(cx * mm, cy * mm, r * 0.18 * mm, stroke=0, fill=1)
    if label:
        small(c, cx, cy - r - 3.2, label, center=True)


def pot(c, cx, cy, r, frac, col):
    """Trimmer: scale over 270 deg, knob with an indicator at frac (0 left .. 1 right)."""
    c.setStrokeColor(GREY)
    c.setLineWidth(0.5)
    for k in range(11):
        a = -135 + 27 * k
        c.line(*pol(cx, cy, r * 1.15, a), *pol(cx, cy, r * 1.35, a))
    c.setFillColor(white)
    c.setStrokeColor(INK)
    c.setLineWidth(0.6)
    c.circle(cx * mm, cy * mm, r * mm, stroke=1, fill=1)
    a = -135 + 270 * frac
    c.setStrokeColor(col)
    c.setLineWidth(1.4)
    c.line(*pol(cx, cy, r * 0.25, a), *pol(cx, cy, r * 0.95, a))


def small(c, x, y, s, center=False, size=6.2, col=GREY, bold=False):
    c.setFillColor(col)
    c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
    (c.drawCentredString if center else c.drawString)(x * mm, y * mm, s)


def frame_box(c, x, y, w, h, k=None):
    c.setStrokeColor(LIGHT)
    c.setLineWidth(0.6)
    c.roundRect(x * mm, y * mm, w * mm, h * mm, 1.5 * mm, stroke=1, fill=0)
    if k is not None:
        small(c, x + 1.2, y + h - 3.0, str(k), size=5.5)


def hand(c, x, y, ang, col=INK, k=1.0):
    """A fingertip pushing in direction ang (deg, 0 = up): a rounded stub, scaled by k."""
    c.saveState()
    c.translate(x * mm, y * mm)
    c.rotate(-ang)
    c.scale(k, k)
    c.setFillColor(HexColor("#f3d2b3"))
    c.setStrokeColor(col)
    c.setLineWidth(0.5)
    c.roundRect(-1.4 * mm, -6.5 * mm, 2.8 * mm, 6.5 * mm, 1.4 * mm, stroke=1, fill=1)
    c.line(-1.4 * mm, -2.5 * mm, 1.4 * mm, -2.5 * mm)
    c.restoreState()


def double_tap(c, x, y, w, h):
    """Header picture: a finger taps the motor twice, the touch signal dips twice -> next demo."""
    frame_box(c, x, y, w, h)
    small(c, x + 2, y + h - 3.6, "Double tap = next demo", size=7.2, col=INK, bold=True)
    r = 4.6
    cy = y + h / 2 - 2.2
    for k, cx in enumerate((x + 9, x + 27)):
        rotor(c, cx, cy, r, 0, GREY)
        tx, ty = (v / mm for v in pol(cx, cy, r, 45))
        hand(c, tx, ty, 225, k=0.8)
        c.setStrokeColor(INK)
        c.setLineWidth(0.5)
        for a in (-40, 130):  # impact marks beside the fingertip
            x1, y1 = pol(tx, ty, 1.4, a)
            x2, y2 = pol(tx, ty, 2.6, a)
            c.line(x1, y1, x2, y2)
        small(c, cx, y + 2.2, f"tap {k + 1}", center=True, size=6.4, col=INK)
    small(c, x + 18, cy - 0.8, "quick", center=True, size=5.6)
    # Touch signal: level, two short dips, back.
    sx, sw, top, dip = x + 40, w - 43, cy + 3.5, cy - 2.5
    c.setStrokeColor(INK)
    c.setLineWidth(0.9)
    pts = [(0, top), (0.18, top), (0.22, dip), (0.36, dip), (0.40, top), (0.52, top),
           (0.56, dip), (0.70, dip), (0.74, top), (1.0, top)]
    p = c.beginPath()
    for k, (u, v) in enumerate(pts):
        (p.moveTo if k == 0 else p.lineTo)((sx + u * sw) * mm, v * mm)
    c.drawPath(p, stroke=1, fill=0)
    small(c, sx, top + 1.6, "touch signal", size=5.6)
    small(c, sx + 0.29 * sw, dip - 3, "< 0.2 s", center=True, size=5.6)
    small(c, sx + 0.46 * sw, top + 1.4, "< 0.2 s", center=True, size=5.6)
    small(c, sx + 0.63 * sw, dip - 3, "< 0.2 s", center=True, size=5.6)
    small(c, sx + sw - 7, dip - 3, "→ next", size=5.6, col=INK, bold=True)
    small(c, x + 2, y - 3.4, "One finger on the rotor or the housing. Holding or turning it does nothing.",
          size=5.6)


# ---------------------------------------------------------------- sound pictures


def sound_speed(c, x, y, s, col):
    """Speedometer, the needle sweeping up (ghosts)."""
    cx, cy, r = x + s / 2, y + s * 0.38, s * 0.42
    c.setStrokeColor(INK)
    c.setLineWidth(0.8)
    p = c.beginPath()
    for k in range(41):
        px, py = pol(cx, cy, r, -120 + 240 * k / 40)
        p.moveTo(px, py) if k == 0 else p.lineTo(px, py)
    c.drawPath(p, stroke=1, fill=0)
    for k in range(9):
        a = -120 + 30 * k
        c.setStrokeColor(col if k >= 6 else INK)
        c.line(*pol(cx, cy, r * 0.82, a), *pol(cx, cy, r, a))
    for k, a in enumerate((-100, -60, -20, 20, 55, 85)):
        c.setStrokeColor(fade(col, 0.15 + 0.85 * (k + 1) / 6))
        c.setLineWidth(1.0 + 0.25 * k)
        c.line(cx * mm, cy * mm, *pol(cx, cy, r * 0.78, a))
    c.setFillColor(INK)
    c.circle(cx * mm, cy * mm, 1.0 * mm, stroke=0, fill=1)
    # Exhaust puffs.
    for k, (dx, rr) in enumerate(((0.10, 1.1), (0.2, 1.6), (0.32, 2.2))):
        c.setFillColor(fade(GREY, 0.25 + 0.15 * k))
        c.circle((x + dx * s) * mm, (y + 0.08 * s) * mm, rr * mm, stroke=0, fill=1)


def sound_position(c, x, y, s, col):
    """Crosshair with ping rings."""
    cx, cy = x + s / 2, y + s / 2
    for k, r in enumerate((s * 0.17, s * 0.29, s * 0.41)):
        c.setStrokeColor(fade(col, 1.0 - 0.3 * k))
        c.setLineWidth(1.4 - 0.35 * k)
        c.circle(cx * mm, cy * mm, r * mm, stroke=1, fill=0)
    c.setStrokeColor(INK)
    c.setLineWidth(0.7)
    g = s * 0.08
    for a in (0, 90, 180, 270):
        c.line(*pol(cx, cy, g, a), *pol(cx, cy, s * 0.47, a))
    c.setFillColor(col)
    c.circle(cx * mm, cy * mm, 1.3 * mm, stroke=0, fill=1)


def sound_multiturn(c, x, y, s, col):
    """A spring winding upwards, the last loop highest."""
    cx = x + s / 2
    c.setLineWidth(1.1)
    turns, n = 5, 300
    prev = None
    for k in range(n + 1):
        t = k / n
        a = 2 * math.pi * turns * t
        r = s * (0.12 + 0.26 * t)
        px = cx + r * math.cos(a)
        py = y + s * 0.10 + s * 0.70 * t + 0.25 * r * math.sin(a)
        if prev:
            c.setStrokeColor(fade(col, 0.35 + 0.65 * t))
            c.line(prev[0] * mm, prev[1] * mm, px * mm, py * mm)
        prev = (px, py)
    arc = s * 0.43
    c.setStrokeColor(INK)
    c.setFillColor(INK)
    c.setLineWidth(0.7)
    c.line((x + s - 2) * mm, (y + s * 0.15) * mm, (x + s - 2) * mm, (y + s * 0.9) * mm)
    p = c.beginPath()
    p.moveTo((x + s - 2) * mm, (y + s * 0.95) * mm)
    p.lineTo((x + s - 3.2) * mm, (y + s * 0.86) * mm)
    p.lineTo((x + s - 0.8) * mm, (y + s * 0.86) * mm)
    p.close()
    c.drawPath(p, stroke=0, fill=1)
    del arc


def sound_knob(c, x, y, s, col):
    """Knob with clicks at its detents and the thud at the end stop."""
    cx, cy, r = x + s * 0.45, y + s * 0.45, s * 0.28
    c.setFillColor(LIGHT)
    c.setStrokeColor(INK)
    c.setLineWidth(0.7)
    c.circle(cx * mm, cy * mm, r * mm, stroke=1, fill=1)
    # Grip ridges.
    for k in range(12):
        c.line(*pol(cx, cy, r * 0.82, k * 30), *pol(cx, cy, r, k * 30))
    for k, a in enumerate((-60, 20, 100, 180)):
        p0, p1 = pol(cx, cy, r * 1.12, a), pol(cx, cy, r * 1.30, a)
        c.setStrokeColor(INK)
        c.setLineWidth(1.0)
        c.line(*p0, *p1)
        # Click sparks on the first three, a heavy block at the end.
        if k < 3:
            c.setStrokeColor(col)
            c.setLineWidth(0.7)
            for da in (-14, 0, 14):
                c.line(*pol(cx, cy, r * 1.42, a + da), *pol(cx, cy, r * 1.62, a + da))
    c.setFillColor(INK)
    bx, by = pol(cx, cy, r * 1.45, 215)
    c.rect(bx - 2.2 * mm, by - 1.4 * mm, 4.4 * mm, 2.8 * mm, stroke=0, fill=1)
    c.setStrokeColor(col)
    c.setLineWidth(2.0)
    c.line(cx * mm, cy * mm, *pol(cx, cy, r * 0.75, 100))


def sound_free(c, x, y, s, col):
    """A puck gliding on ice: swoosh up, long glide down."""
    c.setStrokeColor(fade(col, 0.35))
    c.setLineWidth(0.8)
    for k in range(4):
        c.line((x + 2 + 6 * k) * mm, (y + 3) * mm, (x + 6 + 6 * k) * mm, (y + 3) * mm)
    c.setStrokeColor(LIGHT)
    c.setLineWidth(1.5)
    c.line(x * mm, (y + 2) * mm, (x + s) * mm, (y + 2) * mm)
    p = c.beginPath()
    pts = []
    for k in range(61):
        t = k / 60
        px = x + 2 + (s - 6) * t
        py = y + 6 + s * 0.62 * (math.sin(math.pi * min(t / 0.35, 1) / 2) if t < 0.35
                                 else math.exp(-(t - 0.35) * 2.2))
        pts.append((px, py))
    for k, (px, py) in enumerate(pts):
        p.moveTo(px * mm, py * mm) if k == 0 else p.lineTo(px * mm, py * mm)
    c.setStrokeColor(col)
    c.setLineWidth(1.4)
    c.drawPath(p, stroke=1, fill=0)
    px, py = pts[-1]
    c.setFillColor(INK)
    c.ellipse((px - 3) * mm, (y + 2) * mm, (px + 3) * mm, (y + 5) * mm, stroke=0, fill=1)
    c.setFillColor(GREY)
    c.ellipse((px - 3) * mm, (y + 4) * mm, (px + 3) * mm, (y + 6) * mm, stroke=0, fill=1)


SOUND_PICS = {
    "speed": sound_speed,
    "position": sound_position,
    "multiturn": sound_multiturn,
    "knob": sound_knob,
    "freewheel": sound_free,
}


def pitch_curve(c, x, y, w, h, notes, col):
    """The tune as pitch (log) over time; glides slope, rests are gaps."""
    total = sum(n[2] for n in notes)
    lo, hi = math.log(150), math.log(2100)
    c.setStrokeColor(LIGHT)
    c.setLineWidth(0.4)
    c.line(x * mm, y * mm, (x + w) * mm, y * mm)
    t = 0
    c.setStrokeColor(col)
    c.setLineWidth(1.6)
    c.setLineCap(1)
    for f0, f1, ms in notes:
        if f0 > 0:
            x0 = x + w * t / total
            x1 = x + w * (t + ms) / total
            y0 = y + h * (math.log(f0) - lo) / (hi - lo)
            y1 = y + h * (math.log(f1) - lo) / (hi - lo)
            if x1 - x0 < 0.6:
                x1 = x0 + 0.6
            c.line(x0 * mm, y0 * mm, x1 * mm, y1 * mm)
        t += ms
    c.setLineCap(0)
    small(c, x + w, y - 2.6, f"{total} ms", size=5.2)


# ---------------------------------------------------------------- storyboards


def story_speed(c, x, y, w, h, col):
    fw = w / 3
    frames = ((0.05, -1, "left: CCW, fast"), (0.5, 0, "centre: holds"), (0.95, 1, "right: CW, fast"))
    for k, (f, d, lab) in enumerate(frames):
        fx = x + k * fw
        frame_box(c, fx + 0.5, y, fw - 1, h, k + 1)
        pot(c, fx + fw / 2, y + h - 8.2, 3.4, f, col)
        cy = y + h * 0.40
        if d == 0:
            rotor(c, fx + fw / 2, cy, 6.5, 30, col)
        else:
            gh = [30 - d * 25 * j for j in (4, 3, 2, 1)]
            rotor(c, fx + fw / 2, cy, 6.5, 30, col, ghosts=gh)
            arc_arrow(c, fx + fw / 2, cy, 8.6, 30 - d * 60, 30 + d * 80, col)
        small(c, fx + fw / 2, y + 1.6, lab, center=True)


def story_position(c, x, y, w, h, col):
    fw = w / 3
    for k, f in enumerate((0.25, 0.5, 0.85)):
        fx = x + k * fw
        frame_box(c, fx + 0.5, y, fw - 1, h, k + 1)
        a = -135 + 270 * f
        pot(c, fx + fw / 2, y + h - 8.2, 3.4, f, col)
        rotor(c, fx + fw / 2, y + h * 0.40, 6.5, a, col)
        small(c, fx + fw / 2, y + 1.6, f"pot {a:+.0f}° → rotor {a:+.0f}°", center=True)


def story_multiturn(c, x, y, w, h, col):
    fw = w / 3
    # 1: home, 2: winding (spiral), 3: there.
    frame_box(c, x + 0.5, y, fw - 1, h, 1)
    pot(c, x + fw / 2, y + h - 8.2, 3.4, 0.2, col)
    rotor(c, x + fw / 2, y + h * 0.40, 6.5, 0, col)
    small(c, x + fw / 2, y + 1.6, "left half: home", center=True)

    fx = x + fw
    frame_box(c, fx + 0.5, y, fw - 1, h, 2)
    pot(c, fx + fw / 2, y + h - 8.2, 3.4, 0.8, col)
    cx, cy = fx + fw / 2, y + h * 0.40
    c.setLineWidth(0.9)
    prev = None
    for k in range(361):
        t = k / 360
        a = 360 * 3 * t
        r = 2.0 + 6.0 * t
        px, py = pol(cx, cy, r, a)
        if prev:
            c.setStrokeColor(fade(col, 0.3 + 0.7 * t))
            c.line(*prev, px, py)
        prev = (px, py)
    small(c, cx, cy - 1.5, "×10", center=True, size=8, col=INK, bold=True)
    small(c, fx + fw / 2, y + 1.6, "right half: 10 turns", center=True)

    fx = x + 2 * fw
    frame_box(c, fx + 0.5, y, fw - 1, h, 3)
    pot(c, fx + fw / 2, y + h - 8.2, 3.4, 0.8, col)
    rotor(c, fx + fw / 2, y + h * 0.40, 6.5, 0, col)
    small(c, fx + fw / 2 + 5.0, y + h * 0.40 + 5.2, "+10", size=6, col=col, bold=True)
    small(c, fx + fw / 2, y + 1.6, "there: +10 turns", center=True)


def story_knob(c, x, y, w, h, col):
    # Left: the dial with detents and walls; right: torque over angle.
    dw = w * 0.42
    frame_box(c, x + 0.5, y, dw - 1, h)
    cx, cy, r = x + dw / 2, y + h * 0.50, 9.0
    det = (-120, -40, 40, 120)  # 80 deg apart, clockwise.
    c.setStrokeColor(INK)
    c.setLineWidth(2.2)
    for a in (det[0] - 22, det[-1] + 22):
        c.line(*pol(cx, cy, r * 1.05, a), *pol(cx, cy, r * 1.45, a))
    for k, a in enumerate(det):
        c.setStrokeColor(col)
        c.setLineWidth(1.0)
        c.line(*pol(cx, cy, r * 1.08, a), *pol(cx, cy, r * 1.32, a))
        small(c, *[v / mm for v in pol(cx, cy, r * 1.55, a)], str(k), center=True, size=5.5,
              col=col)
    rotor(c, cx, cy, r * 0.9, 5, col, ghosts=(-30, -18, -8))
    arc_arrow(c, cx, cy, r * 0.62, 10, 36, col, w=0.9, head=1.4)
    hand(c, *[v / mm for v in pol(cx, cy, r * 0.95, 5)], 205)
    small(c, cx, y + 1.6, "snaps to the next detent", center=True)

    gx, gw = x + dw + 1.5, w - dw - 2
    frame_box(c, gx - 0.5, y, gw + 0.5, h)
    ox, oy, pw, ph = gx + 3, y + h / 2 + 1.0, gw - 6, h * 0.30
    c.setStrokeColor(GREY)
    c.setLineWidth(0.4)
    c.line(ox * mm, oy * mm, (ox + pw) * mm, oy * mm)
    small(c, gx + 1.5, y + h - 3.4, "torque on the rotor", size=5.2)
    # Angle span: wall .. detent 0..3 .. wall; detent profile as in demos.c.
    a0, a1 = -40, 280
    peak = 0.2

    def shape(u):
        return (math.sin(0.5 * math.pi * u / peak) if u < peak
                else math.cos(0.5 * math.pi * min((u - peak) / (0.5 - peak), 1)))

    p = c.beginPath()
    for k in range(321):
        a = a0 + (a1 - a0) * k / 320
        if a < 0:
            tq = min(1.0, -a / 10.0) * 1.0
        elif a > 240:
            tq = -min(1.0, (a - 240) / 10.0)
        else:
            u = a / 80 - round(a / 80)
            tq = -math.copysign(0.45 * shape(abs(u)), u)
        px = ox + pw * (a - a0) / (a1 - a0)
        py = oy + ph * tq
        p.moveTo(px * mm, py * mm) if k == 0 else p.lineTo(px * mm, py * mm)
    c.setStrokeColor(col)
    c.setLineWidth(1.1)
    c.drawPath(p, stroke=1, fill=0)
    for k in range(4):
        px = ox + pw * (k * 80 - a0) / (a1 - a0)
        c.setFillColor(col)
        c.circle(px * mm, oy * mm, 0.8 * mm, stroke=0, fill=1)
        small(c, px, oy - ph - 4.6, str(k), center=True, size=5.2, col=col)
        c.setStrokeColor(fade(col, 0.35))
        c.setLineWidth(0.3)
        c.line(px * mm, (oy - ph - 2.4) * mm, px * mm, (oy - 0.9) * mm)
    small(c, ox + 2.5, oy + ph - 2.0, "wall", size=5.2, col=INK)
    small(c, ox + pw - 8.5, oy - ph + 0.6, "wall", size=5.2, col=INK)
    small(c, gx + gw / 2, y + 1.6, "detents pull, walls push back", center=True)


def story_free(c, x, y, w, h, col):
    fw = w / 3 * 0.72
    labels = ("push it", "keeps spinning", "stop it: stays")
    for k in range(3):
        fx = x + k * fw
        frame_box(c, fx + 0.5, y + h * 0.42, fw - 1, h * 0.58, k + 1)
        cx, cy = fx + fw / 2, y + h * 0.42 + h * 0.58 / 2 + 0.6
        if k == 0:
            rotor(c, cx, cy, 5.2, 60, col, ghosts=(20, 40))
            hand(c, *[v / mm for v in pol(cx, cy, 5.5, 105)], 195, k=0.6)
        elif k == 1:
            rotor(c, cx, cy, 5.2, 200, col, ghosts=(120, 150, 175))
            arc_arrow(c, cx, cy, 7.0, 120, 230, col, w=1.0, head=1.5)
        else:
            rotor(c, cx, cy, 5.2, 150, col)
            hand(c, *[v / mm for v in pol(cx, cy, 5.5, 150)], 330, k=0.6)
        small(c, fx + fw / 2, y + h * 0.42 + 1.2, labels[k], center=True, size=5.6)
    # Speed over time: this demo (flat) against a normal motor (coasting down).
    gx, gy, gw, gh = x + 3 * fw + 2, y + h * 0.42, w - 3 * fw - 2.5, h * 0.58
    frame_box(c, gx, gy, gw, gh)
    small(c, gx + 1.5, gy + gh - 3.4, "speed", size=5.2)
    ox, oy, pw, ph = gx + 2, gy + 3, gw - 4, gh - 9
    c.setStrokeColor(GREY)
    c.setLineWidth(0.4)
    c.line(ox * mm, oy * mm, (ox + pw) * mm, oy * mm)
    c.setDash(1.2, 1.0)
    p = c.beginPath()
    for k in range(41):
        t = k / 40
        v = 0 if t < 0.15 else (1 - math.exp(-(t - 0.15) * 40)) * math.exp(-(t - 0.15) * 3.5)
        p.moveTo((ox + pw * t) * mm, (oy + ph * v) * mm) if k == 0 else p.lineTo(
            (ox + pw * t) * mm, (oy + ph * v) * mm)
    c.setStrokeColor(GREY)
    c.drawPath(p, stroke=1, fill=0)
    c.setDash()
    p = c.beginPath()
    for k in range(41):
        t = k / 40
        v = (0 if t < 0.15 else (1 - math.exp(-(t - 0.15) * 40))) if t < 0.8 else 0
        p.moveTo((ox + pw * t) * mm, (oy + ph * v) * mm) if k == 0 else p.lineTo(
            (ox + pw * t) * mm, (oy + ph * v) * mm)
    c.setStrokeColor(col)
    c.setLineWidth(1.1)
    c.drawPath(p, stroke=1, fill=0)
    small(c, ox + pw * 0.12, oy - 2.2, "- - normal motor", size=4.6)
    small(c, ox + pw * 0.24, oy + ph + 1.0, "this demo", size=4.6, col=col)
    # Bottom strip: what the motor adds.
    st = ParagraphStyle("t", fontName="Helvetica", fontSize=6.2, leading=7.4, textColor=INK)
    para = Paragraph(
        "The motor cancels its own friction, nothing more.", st)
    _, ph2 = para.wrap(w * mm, h * mm)
    para.drawOn(c, x * mm, (y + h * 0.42 - 1.0) * mm - ph2)


STORIES = {
    "speed": story_speed,
    "position": story_position,
    "multiturn": story_multiturn,
    "knob": story_knob,
    "freewheel": story_free,
}


# ---------------------------------------------------------------- page


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT
    out.parent.mkdir(parents=True, exist_ok=True)
    tunes = parse_tunes(SOUND_C)
    pw, ph = A4
    W, H = pw / mm, ph / mm
    c = Canvas(str(out), pagesize=A4)
    c.setTitle("Motor demos")
    c.setAuthor("spin: samples/motor_demo")
    c.setSubject("What each motor demo sounds like, does, and how it works")

    m = 11
    # Header.
    c.setFillColor(INK)
    c.setFont("Helvetica-Bold", 17)
    c.drawString(m * mm, (H - m - 6) * mm, "Motor demos")
    c.setFont("Helvetica", 9)
    c.setFillColor(GREY)
    c.drawString(m * mm, (H - m - 11) * mm,
                 "Listen, then look for the picture: the sound tells you which demo is running.")
    body = ParagraphStyle("b", fontName="Helvetica", fontSize=7.6, leading=9.4, textColor=INK)
    bul = ParagraphStyle("u", parent=body, leftIndent=3 * mm, bulletIndent=0.5 * mm)
    top = (H - m - 14) * mm
    for line in (
        "<b>Blue button</b> (B1) or a <b>double tap on the motor</b> → next demo",
        "The motor stops, <b>plays the demo's sound</b>, restarts: keep the rotor free for 0.3 s",
        "Green LED blinks the demo number",
        "At power-up it turns 90° each way once (4 s) to place its cogging map: hands off",
        "<b>No position sensor</b>: angle and sound both come from the motor itself",
    ):
        para = Paragraph(line, bul, bulletText="•")
        _, ih = para.wrap(105 * mm, 30 * mm)
        para.drawOn(c, m * mm, top - ih)
        top -= ih
    top = top / mm - 3
    double_tap(c, W - m - 80, top + 6.5, 80, 22)

    rows = len(DEMOS)
    bottom = m + 4
    rh = (top - bottom) / rows
    sx, sw = m, 38          # sound column
    tx, tw = m + 41, 72     # text column
    bx = tx + tw + 3        # storyboard
    bw = W - m - bx

    hs = ParagraphStyle("h", fontName="Helvetica-Bold", fontSize=11, leading=13, textColor=INK)
    ts = ParagraphStyle("t", parent=body, fontSize=8.4, leading=11.0, leftIndent=3 * mm,
                        bulletIndent=0.5 * mm)

    for i, d in enumerate(DEMOS):
        y0 = top - (i + 1) * rh
        col = d["color"]
        # Separator and number badge.
        c.setStrokeColor(LIGHT)
        c.setLineWidth(0.6)
        c.line(m * mm, (y0 + rh) * mm, (W - m) * mm, (y0 + rh) * mm)

        # Sound: picture, pitch curve, the sound in words.
        s = rh - 17
        SOUND_PICS[d["tune"]](c, sx + (sw - s) / 2, y0 + 11.5, s, col)
        pitch_curve(c, sx + 2, y0 + 5.2, sw - 4, 4.8, tunes[d["tune"]], col)
        c.setFillColor(col)
        c.setFont("Helvetica-BoldOblique", 7.6)
        c.drawCentredString((sx + sw / 2) * mm, (y0 + 1.4) * mm, d["say"])
        c.setStrokeColor(GREY)
        c.setFillColor(GREY)
        c.setLineWidth(0.5)
        # Arrow sound -> demo.
        ax, ay = sx + sw + 0.5, y0 + rh / 2 + 3
        c.line(ax * mm, ay * mm, (ax + 2) * mm, ay * mm)
        p = c.beginPath()
        p.moveTo((ax + 2.6) * mm, ay * mm)
        p.lineTo((ax + 1.6) * mm, (ay + 0.7) * mm)
        p.lineTo((ax + 1.6) * mm, (ay - 0.7) * mm)
        p.close()
        c.drawPath(p, stroke=0, fill=1)

        # Text.
        c.setFillColor(col)
        c.circle((tx + 3) * mm, (y0 + rh - 5.6) * mm, 3 * mm, stroke=0, fill=1)
        c.setFillColor(white)
        c.setFont("Helvetica-Bold", 10)
        c.drawCentredString((tx + 3) * mm, (y0 + rh - 7.0) * mm, str(d["n"]))
        head = Paragraph(f'{d["name"]} <font size="7" color="#7a8191">sounds like '
                         f'{d["hint"]}</font>', hs)
        head.wrap((tw - 8) * mm, 10 * mm)
        head.drawOn(c, (tx + 7.5) * mm, (y0 + rh - 8.2) * mm)
        ytxt = (y0 + rh - 12) * mm
        for act, res in d["do"]:
            para = Paragraph(f"{act} → {res}", ts, bulletText="•")
            _, bh = para.wrap(tw * mm, rh * mm)
            ytxt -= bh
            para.drawOn(c, tx * mm, ytxt)

        # Storyboard.
        STORIES[d["tune"]](c, bx, y0 + 2.5, bw, rh - 5, col)

    c.setStrokeColor(LIGHT)
    c.line(m * mm, (bottom) * mm, (W - m) * mm, (bottom) * mm)
    small(c, m, m, "Sensorless FOC on a FIT1036 gimbal motor, X-NUCLEO-IHM16M1 + NUCLEO-C542RC. "
          "Pitch curves: the real tunes (samples/common/sound).", size=5.6)
    c.showPage()
    c.save()
    print(out)


if __name__ == "__main__":
    main()
