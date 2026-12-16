#!/usr/bin/env python3
"""Labelled teaching figure of the brazo-robotico gripper (claw).

Read-only. Part geometry comes from the STL files. Pin and horn positions come
from robot/reports/PROPOSED_ASSEMBLY_MATES.md (G3-G9) and the wrist_pitch block of
robot/reports/data/stl_joint_candidates.json. Only label positions are hand-placed.

Usage: python3 scripts/render_gripper_diagram.py <stl_dir> <out.png>
Requires numpy and Pillow.
"""

import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from render_joint_diagram import CAND, FONT, FONT_BOLD, Camera, label, render

Y_TOP = 200.0
GROUPS = [
    ("1  Claw base (Base de la garra)", (150, 150, 155), ["Base de la garra"]),
    ("2  Driven gear (Engranaje2)", (220, 70, 70), ["Engranaje2"]),
    ("3  Idler gear (Engranaje1)", (240, 150, 150), ["Engranaje1"]),
    ("4  Bars (Barra1, Barra2)", (90, 140, 200), ["Barra1", "Barra2"]),
    ("5  Fingers (Pinza1, Pinza2)", (240, 180, 60), ["Pinza1", "Pinza2"]),
]
PINS = {
    "driven": (-80.3000, 27.4144),
    "idler": (-80.4135, 7.3220),
    "bar1": (-101.2292, 10.8309),
    "bar2": (-101.1540, 24.1408),
    "f1_gear": (-113.7344, -2.0861),
    "f1_bar": (-130.8559, 7.4887),
    "f2_gear": (-113.5125, 37.1983),
    "f2_bar": (-130.7410, 27.8174),
}


def main():
    stl_dir, out = Path(sys.argv[1]), Path(sys.argv[2])
    cam = Camera(toward_camera=[0, 1.0, 0], up_hint=np.array([0, 0, -1.0]))
    w, h = 1300, 900
    img, px = render(GROUPS, stl_dir, lambda t: t, cam, (w, h), margin=90)

    W, H = w + 760, h + 130
    canvas = Image.new("RGB", (W, H), (255, 255, 255))
    canvas.paste(img, (0, 130))
    d = ImageDraw.Draw(canvas)
    f_title = ImageFont.truetype(FONT_BOLD, 34)
    f_b = ImageFont.truetype(FONT_BOLD, 23)
    f = ImageFont.truetype(FONT, 22)
    f_s = ImageFont.truetype(FONT, 19)
    red, blue, gold, pink, grey = (200, 30, 30), (40, 90, 190), (190, 130, 0), (220, 60, 150), (90, 90, 90)

    def P(xz):
        q = px(np.array([[xz[0], Y_TOP, xz[1]]]))[0]
        return (q[0], q[1] + 130)

    def dot(xz, color, r=9):
        x, y = P(xz)
        d.ellipse((x - r, y - r, x + r, y + r), fill=color, outline=(255, 255, 255), width=2)

    d.text((30, 22), "The gripper (claw): one servo opens and closes both fingers", font=f_title, fill=(20, 20, 20))
    d.text((30, 72), "Top view of the claw STL parts, as exported (lid Tapa garra hidden). Dots are pin centres from the STL.",
           font=f_s, fill=grey)

    for k, xz in PINS.items():
        dot(xz, red if k == "driven" else (40, 40, 40), 11 if k == "driven" else 7)

    label(d, P(PINS["driven"]), "2  Driven gear\nsits on the gripper servo shaft\n(6th servo). Servo turns it.",
          red, f_b, 40, 60)
    label(d, P(PINS["idler"]), "3  Idler gear\nmeshes with gear 2,\nso it turns the opposite way", red, f_b, 40, -140)
    label(d, P(PINS["bar1"]), "4  Bars\nguide each finger\nso it stays roughly parallel", blue, f_b, -250, -200)
    label(d, P(PINS["f2_bar"]), "5  Fingers\nboth close together,\npinching the object", gold, f_b, -150, 120)

    horn = np.array(CAND["wrist_pitch"]["claw_horn_center_file"])
    hx = (horn[0], horn[2])
    dot(hx, pink, 12)
    label(d, P(hx), "1  Claw base\nPink dot = horn seat. The wrist-pitch\nservo (J5) on Muneca screws in here.\nThis is how the claw rides on the arm.",
          pink, f_b, -120, 70)

    gx = w + 20
    d.text((gx, 150), "Parts", font=f_b, fill=(20, 20, 20))
    for i, (name, col, _) in enumerate(GROUPS):
        yy = 192 + i * 36
        d.rectangle((gx, yy, gx + 26, yy + 24), fill=col)
        d.text((gx + 38, yy), name, font=f, fill=(20, 20, 20))

    steps = (
        "How it works",
        "a. The gripper servo turns gear 2.",
        "b. Gear 2 turns gear 3 the opposite way.",
        "c. Each gear is fused to an arm that pushes",
        "   one finger; the bar on that side guides it.",
        "d. Result: both fingers swing in together",
        "   (close) or out together (open).",
        "",
        "1 servo  ->  1 motion (open / close)",
        "8 pin joints, but they all move together.",
        "",
        "How it connects to the arm",
        "Wrist (Muneca) holds the J5 servo.",
        "Its horn screws into the claw base (pink).",
        "So J5 tilts the whole claw, and the",
        "6th servo only opens / closes the fingers.",
        "",
        "Not known yet: opening range, gear tooth",
        "ratio, claw angle at J5 neutral.",
    )
    y = 192 + len(GROUPS) * 36 + 30
    for line in steps:
        bold = line in ("How it works", "How it connects to the arm")
        d.text((gx, y), line, font=f_b if bold else f, fill=(20, 20, 20))
        y += 36 if bold else 31

    out.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out)
    print(out)


if __name__ == "__main__":
    main()
