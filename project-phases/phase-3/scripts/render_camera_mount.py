#!/usr/bin/env python3
"""Dimensioned side view (tool0 x-z plane) of the gripper with the camera mount and the held plug.

  python3 scripts/render_camera_mount.py /tmp/rj45_arm.urdf
Writes robot/reports/figures/camera_mount_side_view.png. Values come from
simulation/isaac/build_scene.py and robot/reports/data/rj45_fixture_design.json.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "simulation/isaac"))
from check_fk import Urdf  # noqa: E402
from stl_geometry_audit import read_stl  # noqa: E402
import build_scene as bs  # noqa: E402

OUT = ROOT / "robot/reports/figures/camera_mount_side_view.png"
MESH_DIR = ROOT / "ros2_ws/src/rj45_arm_description/meshes"
SCALE = 4.0  # px per mm
ORIGIN = (720, 330)  # pixel of tool0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    args = ap.parse_args()
    u = Urdf(args.urdf)
    design = json.loads((ROOT / "robot/reports/data/rj45_fixture_design.json").read_text())
    q = {"gripper_joint": np.radians(design["grasp"]["gripper_joint_deg"])}
    inv = np.linalg.inv(u.fk(q, "tool0"))

    img = Image.new("RGB", (1000, 520), "white")
    d = ImageDraw.Draw(img)
    px = lambda z, x: (ORIGIN[0] + z * SCALE, ORIGIN[1] - x * SCALE)

    colors = {"link_5": (190, 170, 220), "gripper_gear_1": (240, 200, 120), "gripper_gear_2": (240, 200, 120),
              "gripper_bar_1": (120, 210, 220), "gripper_bar_2": (120, 210, 220),
              "gripper_finger_1": (240, 170, 210), "gripper_finger_2": (240, 170, 210)}
    for n, c in colors.items():
        v = read_stl(MESH_DIR / f"{n}.stl").reshape(-1, 3)
        t = inv @ u.fk(q, n)
        p = (v @ t[:3, :3].T + t[:3, 3]) * 1000
        tri = p.reshape(-1, 3, 3)
        for t3 in tri:
            if t3[:, 2].min() > -155:
                d.polygon([px(z, x) for x, _, z in t3], fill=c)

    tip = design["plug_tip_from_tool0_mm"][2]
    g = design["grasp"]["grasp_length_mm"]
    h = design["dimensions_mm"]["plug_body_height"]["value"]
    d.rectangle([px(-g, h / 2), px(tip, -h / 2)], outline=(60, 60, 60), width=2)
    d.text(px(tip + 2, h / 2 + 6), "plug", fill=(0, 0, 0))

    cam = bs.camera_in_tool0()
    cam[:3, 3] *= 1000.0
    lo = [a for a, _ in bs.CAMERA_BOX_MM]
    hi = [b for _, b in bs.CAMERA_BOX_MM]
    corners = [(x, 0, z) for x, z in ((lo[1], lo[2]), (hi[1], lo[2]), (hi[1], hi[2]), (lo[1], hi[2]))]
    poly = []
    for cy, _, cz in corners:
        p = cam[:3, :3] @ np.array([0, cy, cz]) + cam[:3, 3]
        poly.append(px(p[2], p[0]))
    d.polygon(poly, outline=(0, 0, 0), fill=(70, 70, 70))
    eye = np.array(bs.CAMERA_EYE_TOOL0_MM)
    foot = np.array(bs.BRACKET_FOOT_TOOL0_MM)
    back = cam[:3, 3] + cam[:3, 2] * bs.CAMERA_BOX_MM[2][1]
    d.line([px(foot[2], foot[0]), px(back[2], back[0])], fill=(230, 130, 30), width=10)
    view = -cam[:3, 2]
    half_v = np.radians(bs.LENS_DIAGONAL_FOV_DEG) / 2 * (2.76 / 4.6)
    for sgn in (-1, 1):
        c, s = np.cos(sgn * half_v), np.sin(sgn * half_v)
        r = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])  # rotate about the camera's horizontal axis in x-z
        dvec = r @ np.array([view[0], 0, view[2]])
        end = eye + dvec * 160
        d.line([px(eye[2], eye[0]), px(end[2], end[0])], fill=(80, 160, 80), width=1)
    tgt = np.array(bs.CAMERA_TARGET_TOOL0_MM)
    d.line([px(eye[2], eye[0]), px(tgt[2], tgt[0])], fill=(0, 120, 0), width=2)

    d.ellipse([px(0, 0)[0] - 4, px(0, 0)[1] - 4, px(0, 0)[0] + 4, px(0, 0)[1] + 4], outline=(200, 0, 0), width=2)
    d.text((px(0, 0)[0] - 30, px(0, 0)[1] + 8), "tool0 (fingertips)", fill=(200, 0, 0))
    d.line([px(0, -20), px(60, -20)], fill=(150, 0, 0), width=1)
    d.polygon([px(60, -20), px(55, -18.5), px(55, -21.5)], fill=(150, 0, 0))
    d.text(px(5, -23), "approach direction (tool0 z) ->", fill=(150, 0, 0))

    def dim(a, b, text, off):
        pa, pb = px(*a), px(*b)
        d.line([pa, pb], fill=(0, 0, 200), width=1)
        d.text(((pa[0] + pb[0]) / 2 + off[0], (pa[1] + pb[1]) / 2 + off[1]), text, fill=(0, 0, 200))

    dim((eye[2], 0), (eye[2], eye[0]), f"{eye[0]:.0f} mm above\ngripper centreline", (6, -10))
    dim((eye[2], eye[0] + 8), (0, eye[0] + 8), f"{-eye[2]:.0f} mm behind the fingertips", (-70, -16))
    dim((foot[2], 0), (foot[2], foot[0]), f"bracket foot\n{-foot[2]:.0f} mm back,\n{foot[0]:.0f} mm up\n(claw-base rear block)",
        (-110, -30))
    tilt = np.degrees(np.arctan2(eye[0] - tgt[0], tgt[2] - eye[2]))
    d.text(px(eye[2] - 5, eye[0] + 22), f"IMX219 board, lens tilted {tilt:.0f} deg down\naimed {tgt[2]:.0f} mm ahead of the fingertips",
           fill=(0, 0, 0))
    d.text((10, 10), "Gripper camera mount, side view in the tool0 frame (x up, z = approach). "
                     "Scale 4 px/mm. Gripper opened on the plug.", fill=(0, 0, 0))
    d.text((10, 26), "Moving parts (gears cyan/yellow, fingers pink) stay below x = 14.4 mm; "
                     "the camera clears them by >= 12.7 mm.", fill=(0, 0, 0))
    d.text((10, 42), "DEFINITION (sim). Camera FOV 77 deg diag is an ASSUMPTION; bracket shape is a later hardware design.",
           fill=(120, 0, 0))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    img.save(OUT)
    print(OUT)


if __name__ == "__main__":
    main()
