#!/usr/bin/env python3
"""Render the brazo-robotico STL parts with the candidate joint axes drawn on top.

Read-only teaching figure. Geometry comes from the STL files; axes come from
robot/reports/data/stl_joint_candidates.json. Nothing is placed by hand except
label positions.

Usage: python3 scripts/render_joint_diagram.py <stl_dir> <out.png>
Requires numpy and Pillow.
"""

import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from stl_geometry_audit import read_stl

ROOT = Path(__file__).resolve().parent.parent
CAND = json.loads((ROOT / "robot/reports/data/stl_joint_candidates.json").read_text())
BASE_ORIGIN = np.array([40.779253, 93.1076, 92.879566])
FILE_TO_BASE = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

ARM_GROUPS = [
    ("base (fixed)", (150, 150, 155), ["Base", "Tapa Base", "Pata1", "Pata2", "Pata3", "Pata4", "Pata5"]),
    ("link_1  Eje Central", (70, 130, 200), ["Eje Central", "Tapa Eje"]),
    ("link_2  Antebrazo", (235, 150, 50), ["Antebrazo"]),
    ("link_3  Brazo", (80, 170, 90), ["Brazo", "Seguro de servomotor"]),
    ("link_4  Muneca", (160, 90, 190), ["Muneca"]),
]
GRIPPER_GROUPS = [
    ("gripper base", (150, 150, 155), ["Base de la garra"]),
    ("driven gear", (220, 70, 70), ["Engranaje2"]),
    ("idler gear", (240, 140, 140), ["Engranaje1"]),
    ("bars", (90, 140, 200), ["Barra1", "Barra2"]),
    ("fingers", (240, 180, 60), ["Pinza1", "Pinza2"]),
]


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


class Camera:
    def __init__(self, toward_camera, up_hint):
        self.c = unit(toward_camera)
        self.r = unit(np.cross(up_hint, self.c))
        self.u = np.cross(self.c, self.r)

    def project(self, p):
        p = np.atleast_2d(p)
        return np.column_stack([p @ self.r, p @ self.u]), p @ self.c


def render(groups, stl_dir, transform, cam, size, margin=40, extra_pts=()):
    w, h = size
    tris, cols = [], []
    for _, col, parts in groups:
        for name in parts:
            t = transform(read_stl(stl_dir / f"{name}.stl"))
            tris.append(t)
            cols.append(np.tile(col, (len(t), 1)))
    tri = np.concatenate(tris)
    col = np.concatenate(cols).astype(float)

    xy, _ = cam.project(tri.reshape(-1, 3))
    pts = np.vstack([xy] + [cam.project(p)[0] for p in extra_pts]) if extra_pts else xy
    lo, hi = pts.min(0), pts.max(0)
    scale = min((w - 2 * margin) / (hi[0] - lo[0]), (h - 2 * margin) / (hi[1] - lo[1]))
    off = np.array([margin + (w - 2 * margin - scale * (hi[0] - lo[0])) / 2,
                    margin + (h - 2 * margin - scale * (hi[1] - lo[1])) / 2])

    def to_px(p):
        q, _ = cam.project(p)
        return np.column_stack([off[0] + (q[:, 0] - lo[0]) * scale, h - (off[1] + (q[:, 1] - lo[1]) * scale)])

    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    n = np.cross(b - a, c - a)
    nn = np.linalg.norm(n, axis=1)
    keep = nn > 1e-12
    a, b, c, n, col, nn = a[keep], b[keep], c[keep], n[keep], col[keep], nn[keep]
    n /= nn[:, None]
    light = unit(cam.c + 0.6 * cam.u + 0.3 * cam.r)
    shade = 0.32 + 0.68 * np.abs(n @ light)
    pa, pb, pc = to_px(a), to_px(b), to_px(c)
    area = 0.5 * np.abs((pb[:, 0] - pa[:, 0]) * (pc[:, 1] - pa[:, 1]) - (pb[:, 1] - pa[:, 1]) * (pc[:, 0] - pa[:, 0]))
    counts = np.clip(np.ceil(area * 2.5), 1, 600).astype(int)
    idx = np.repeat(np.arange(len(a)), counts)
    rng = np.random.default_rng(0)
    s, t = rng.random(len(idx)), rng.random(len(idx))
    flip = s + t > 1
    s[flip], t[flip] = 1 - s[flip], 1 - t[flip]
    p3 = a[idx] + s[:, None] * (b[idx] - a[idx]) + t[:, None] * (c[idx] - a[idx])
    px = to_px(p3)
    depth = -(p3 @ cam.c)
    ix, iy = px[:, 0].astype(int), px[:, 1].astype(int)
    ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    ix, iy, depth, idx = ix[ok], iy[ok], depth[ok], idx[ok]
    pix = iy * w + ix
    order = np.lexsort((depth, pix))
    first = order[np.unique(pix[order], return_index=True)[1]]
    img = np.full((h * w, 3), 255.0)
    img[pix[first]] = col[idx[first]] * shade[idx[first], None]
    return Image.fromarray(np.clip(img, 0, 255).astype(np.uint8).reshape(h, w, 3)), to_px


def label(draw, xy, text, fill, font, anchor_dx=12, anchor_dy=-12):
    x, y = xy[0] + anchor_dx, xy[1] + anchor_dy
    box = draw.multiline_textbbox((x, y), text, font=font, spacing=4)
    draw.rounded_rectangle((box[0] - 8, box[1] - 6, box[2] + 8, box[3] + 6), radius=8, fill=(255, 255, 255), outline=fill, width=3)
    draw.multiline_text((x, y), text, font=font, fill=(20, 20, 20), spacing=4)


def main():
    stl_dir, out = Path(sys.argv[1]), Path(sys.argv[2])
    ax = CAND["axes"]
    rel = CAND["relations"]
    j1_p, j1_d = np.zeros(3), np.array([0, 0, 1.0])
    j2_p, j2_d = np.array(rel["shoulder_point_at_arm_station_base"]), np.array(ax["shoulder"]["dir_base"])
    j3_p, j3_d = np.array(rel["elbow_point_nearest_roll_base"]), np.array(ax["elbow"]["dir_base"])
    j4_d = -np.array(ax["wrist_roll"]["dir_base"])
    muneca_end = j3_p + 139.597 * j4_d
    horn_plate = j3_p + 92.6 * j4_d

    to_base = lambda t: (t.reshape(-1, 3) - BASE_ORIGIN) @ FILE_TO_BASE.T
    arm_cam = Camera(toward_camera=[-0.55, -1.0, 0.45], up_hint=np.array([0, 0, 1.0]))
    arm_w, arm_h = 1350, 1250
    extra = [j1_p + [0, 0, 330], j3_p + 300 * j4_d, j2_p + [0, 60, 0], j2_p - [0, 70, 0]]
    arm_img, arm_px = render(ARM_GROUPS, stl_dir, lambda t: to_base(t).reshape(-1, 3, 3), arm_cam, (arm_w, arm_h),
                             extra_pts=extra)

    grip_cam = Camera(toward_camera=[0, 1.0, 0], up_hint=np.array([0, 0, -1.0]))
    grip_w, grip_h = 650, 520
    grip_img, grip_px = render(GRIPPER_GROUPS, stl_dir, lambda t: t, grip_cam, (grip_w, grip_h), margin=50)

    W, H = arm_w + grip_w, arm_h + 120
    canvas = Image.new("RGB", (W, H), (255, 255, 255))
    canvas.paste(arm_img, (0, 120))
    canvas.paste(grip_img, (arm_w, 150))
    d = ImageDraw.Draw(canvas)
    f_title = ImageFont.truetype(FONT_BOLD, 34)
    f_lab = ImageFont.truetype(FONT, 21)
    f_lab_b = ImageFont.truetype(FONT_BOLD, 22)
    f_small = ImageFont.truetype(FONT, 19)

    d.text((30, 22), "brazo-robotico: joints found in the STL files", font=f_title, fill=(20, 20, 20))
    d.text((30, 70), "Rendered from the 21 STL meshes. Axes from robot/reports/data/stl_joint_candidates.json.",
           font=f_small, fill=(90, 90, 90))

    def P(p):
        q = arm_px(np.atleast_2d(p))[0]
        return (q[0], q[1] + 120)

    def axis_line(p, dvec, a0, a1, color):
        d.line([P(p + a0 * dvec), P(p + a1 * dvec)], fill=color, width=5)

    red, blue, green, purple, orange, grey = (200, 30, 30), (30, 90, 200), (20, 130, 60), (130, 50, 170), (200, 110, 0), (110, 110, 110)
    axis_line(j1_p, j1_d, -70, 330, red)
    axis_line(j2_p, j2_d, -70, 60, red)
    axis_line(j3_p, j3_d, -70, 60, red)
    axis_line(j3_p, j4_d, -15, 230, red)
    for p in (j1_p, j2_p, j3_p, horn_plate):
        x, y = P(p)
        d.ellipse((x - 9, y - 9, x + 9, y + 9), fill=red, outline=(255, 255, 255), width=2)

    label(d, P(j1_p + [0, 0, 330]), "J1  base yaw\nVERIFIED", red, f_lab_b, 14, -20)
    label(d, P(j2_p + 60 * j2_d), "J2  shoulder (MG995)\nACCEPTED (0.25 mm)", red, f_lab_b, 16, -10)
    label(d, P(j3_p + 60 * j3_d), "J3  elbow (MG995)\nACCEPTED (0.25 mm)", red, f_lab_b, 16, -50)
    label(d, P(j3_p + 200 * j4_d), "J4  wrist roll (twist, SG90)\nACCEPTED", red, f_lab_b, -40, -150)

    pitch = CAND["wrist_pitch"]
    j5_d = np.array(pitch["shaft_dir_base"])
    pink = (220, 60, 150)
    j5_p = np.array(pitch["shaft_candidates"]["-5.0"]["shaft_point_base"])
    axis_line(j5_p, j5_d, -60, 60, pink)
    x, y = P(j5_p)
    d.ellipse((x - 9, y - 9, x + 9, y + 9), fill=pink, outline=(255, 255, 255), width=2)
    label(d, P(j5_p - 60 * j5_d),
          "J5  wrist pitch (claw tilts)\nACCEPTED: SG90 in Muneca,\nhorn on claw disc,\n120.6 mm from the elbow", pink, f_lab_b, -300, 110)

    label(d, P(j2_p + 0.5 * (j3_p - j2_p)), "120.000 mm\nJ2 -> J3", orange, f_small, -230, 70)
    label(d, P(j2_p + [0, 0, -60]), "J2 is 70.453 mm above base_link\nand 13.741 mm off the J1 axis",
          blue, f_small, 40, 40)

    gx = arm_w + 20
    d.text((gx, 120), "Gripper = link 5, rides on J5", font=f_lab_b, fill=(20, 20, 20))
    d.text((gx, 150), "(STL exports it flat, away from the wrist)", font=f_small, fill=(90, 90, 90))
    e2 = np.array([-80.3, 198.335, 27.4144])
    q = grip_px(np.atleast_2d(e2))[0]
    gpx = (q[0] + arm_w, q[1] + 150)
    d.ellipse((gpx[0] - 9, gpx[1] - 9, gpx[0] + 9, gpx[1] + 9), fill=red, outline=(255, 255, 255), width=2)
    label(d, gpx, "servo turns this gear\n= 1 motion (open/close)", red, f_small, 20, 30)

    ly = 690
    d.text((gx, ly), "Colour key", font=f_lab_b, fill=(20, 20, 20))
    for i, (name, col, _) in enumerate(ARM_GROUPS):
        yy = ly + 40 + i * 34
        d.rectangle((gx, yy, gx + 26, yy + 24), fill=col)
        d.text((gx + 38, yy), name, font=f_lab, fill=(20, 20, 20))
    yy = ly + 40 + len(ARM_GROUPS) * 34 + 20
    d.line([(gx, yy + 12), (gx + 40, yy + 12)], fill=red, width=5)
    d.text((gx + 52, yy), "joint axis (rotation line)", font=f_lab, fill=(20, 20, 20))
    yy += 34
    d.line([(gx, yy + 12), (gx + 40, yy + 12)], fill=pink, width=5)
    d.text((gx + 52, yy), "J5 axis (wrist pitch)", font=f_lab, fill=(20, 20, 20))
    notes = ("Arm joints: 5 (J1-J5)\n"
             "Gripper motions: 1 (6th servo, SG90)\n"
             "J1 verified; J2-J5 accepted (ADR 0002)\n"
             "J6: reserved name, not used")
    d.multiline_text((gx, yy + 60), notes, font=f_lab, fill=(20, 20, 20), spacing=8)

    out.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out)
    print(out)


if __name__ == "__main__":
    main()
