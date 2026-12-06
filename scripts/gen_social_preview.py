#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""GitHub social preview (1280x640): title, tagline, feature chips, a motor
cross-section with the d/q axes and three-phase currents.

    python3 scripts/gen_social_preview.py [out.png]   # needs Pillow, DejaVu fonts

Default output: docs/img/social-preview.png
Upload it under Settings -> General -> Social preview.
"""

import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else \
    Path(__file__).resolve().parent.parent / "docs/img/social-preview.png"

S = 2  # supersample
W, H = 1280 * S, 640 * S
BG = (13, 17, 23)
FG = (230, 237, 243)
MUTED = (139, 148, 158)
A = (255, 159, 67)    # phase a / accent
B = (88, 166, 255)    # phase b
C = (63, 185, 80)     # phase c
F = "/usr/share/fonts/truetype/dejavu/"
font = lambda n, s: ImageFont.truetype(F + n, s * S)

img = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(img)

# faint three-phase currents across the bottom
for col, ph in ((A, 0), (B, -2 * math.pi / 3), (C, 2 * math.pi / 3)):
    faded = tuple(int(BG[i] + (col[i] - BG[i]) * 0.35) for i in range(3))
    pts = [(x, H - 95 * S + 38 * S * math.sin(2 * math.pi * x / (420 * S) + ph))
           for x in range(0, W + 1, 4)]
    d.line(pts, fill=faded, width=3 * S)

# motor cross-section on the right
cx, cy, R = 960 * S, 285 * S, 190 * S
d.ellipse([cx - R, cy - R, cx + R, cy + R], outline=(48, 54, 61), width=14 * S)
for k in range(12):  # stator teeth
    t = 2 * math.pi * k / 12
    col = (A, B, C)[k % 3]
    r0, r1 = R - 14 * S, R - 52 * S
    w = 0.13
    poly = [(cx + r * math.cos(t + s * w), cy + r * math.sin(t + s * w))
            for r, s in ((r0, -1), (r0, 1), (r1, 0.8), (r1, -0.8))]
    d.polygon(poly, fill=tuple(int(c * 0.55) for c in col))
rr = R - 72 * S  # rotor
d.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], fill=(33, 38, 45), outline=(72, 79, 88), width=3 * S)
th = math.radians(-28)
for k in range(4):  # magnets N/S
    t = th + k * math.pi / 2
    col = (218, 54, 51) if k % 2 == 0 else (56, 139, 253)
    d.pieslice([cx - rr + 6 * S, cy - rr + 6 * S, cx + rr - 6 * S, cy + rr - 6 * S],
               math.degrees(t) - 32, math.degrees(t) + 32, fill=tuple(int(c * 0.7) for c in col))
ri = rr - 34 * S
d.ellipse([cx - ri, cy - ri, cx + ri, cy + ri], fill=(33, 38, 45))

def arrow(t, length, col, label):
    x1, y1 = cx + length * math.cos(t), cy + length * math.sin(t)
    d.line([(cx, cy), (x1, y1)], fill=col, width=5 * S)
    h = 18 * S
    d.polygon([(x1 + 4 * S * math.cos(t), y1 + 4 * S * math.sin(t)),
               (x1 - h * math.cos(t - 0.4), y1 - h * math.sin(t - 0.4)),
               (x1 - h * math.cos(t + 0.4), y1 - h * math.sin(t + 0.4))], fill=col)
    lx, ly = cx + (length + 26 * S) * math.cos(t), cy + (length + 26 * S) * math.sin(t)
    d.text((lx, ly), label, font=font("DejaVuSans-Bold.ttf", 26), fill=col, anchor="mm")

arrow(th, rr + 40 * S, FG, "d")
arrow(th - math.pi / 2, rr + 40 * S, A, "q")
d.ellipse([cx - 9 * S, cy - 9 * S, cx + 9 * S, cy + 9 * S], fill=FG)

# text block on the left
x = 90 * S
d.text((x, 118 * S), "spin", font=font("DejaVuSans-Bold.ttf", 120), fill=FG)
d.text((x, 268 * S), "Sensorless FOC for PMSM / BLDC motors", font=font("DejaVuSans.ttf", 34), fill=FG)
d.text((x, 314 * S), "an out-of-tree Zephyr RTOS module", font=font("DejaVuSans.ttf", 30), fill=MUTED)

y = 384 * S
for txt, col in (("zero-speed start", A), ("position control", B), ("HF injection", C)):
    f = font("DejaVuSansMono.ttf", 22)
    tw = d.textlength(txt, font=f)
    d.rounded_rectangle([x, y, x + tw + 32 * S, y + 42 * S], radius=21 * S, outline=col, width=2 * S)
    d.text((x + 16 * S, y + 21 * S), txt, font=f, fill=col, anchor="lm")
    x += tw + 46 * S

img.resize((1280, 640), Image.LANCZOS).save(OUT, optimize=True)
