#!/usr/bin/env python3
"""Proposed servo-90° home pose for joint_1 ... joint_5 and the resulting limits.

Read-only. Starts from the STL pose with the claw placed as in
stl_tool0_and_limits.py, turns each joint to its proposed home, then sweeps each
joint alone from that home. Self-collision and table contact are reported
separately: only self-collision bounds a URDF joint limit; the table is a
planning constraint.

Home definitions (all geometric, so the physical arm can be assembled to match):
  joint_1  arm facing base_link -X (the STL pose)
  joint_2  shoulder -> elbow line vertical
  joint_3  forearm (wrist-roll axis) at 90° to the shoulder -> elbow line, pointing forward
  joint_4  joint_5 axis parallel to the joint_2 axis (claw level)
  joint_5  claw straight along the forearm (claw placement convention)

Usage: python3 scripts/home_pose_proposal.py <stl_dir> [--json out.json] [--figdir dir]
Requires numpy; figures also need Pillow.
"""

import argparse
import json
from pathlib import Path

import numpy as np

import render_joint_diagram as rjd
import stl_tool0_and_limits as tl

JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
SERVO_HALF_DEG = 90.0
TITLES = {
    "joint_1": "joint_1 base (MG995): servo 90° = arm facing forward",
    "joint_2": "joint_2 shoulder (MG995): servo 90° = upper arm vertical",
    "joint_3": "joint_3 elbow (MG995): servo 90° = forearm at right angle to upper arm",
    "joint_4": "joint_4 wrist roll (SG90): servo 90° = claw level",
    "joint_5": "joint_5 wrist pitch (SG90): servo 90° = claw straight",
}


def signed_angle(u, v, n):
    n = tl.unit(n)
    u = tl.unit(u - (u @ n) * n)
    v = tl.unit(v - (v @ n) * n)
    return float(np.degrees(np.arctan2(n @ np.cross(u, v), u @ v)))


class Pose:
    """Link geometry and joint frames after turning joints, in base_link."""

    def __init__(self, parts, axes):
        self.parts = {lk: dict(ps) for lk, ps in parts.items()}
        self.axes = {j: (p.copy(), tl.unit(n)) for j, (p, n) in axes.items()}

    def turn(self, joint, deg):
        i = JOINTS.index(joint)
        p, n = self.axes[joint]
        r = tl.rot(n, np.radians(deg))
        for lk in tl.CHAIN[i + 1:]:
            self.parts[lk] = {nm: (t - p) @ r.T + p for nm, t in self.parts[lk].items()}
        for j in JOINTS[i + 1:]:
            q, m = self.axes[j]
            self.axes[j] = ((q - p) @ r.T + p, m @ r.T)
        return self

    def copy(self):
        c = Pose.__new__(Pose)
        c.parts = {lk: dict(ps) for lk, ps in self.parts.items()}
        c.axes = {j: (p.copy(), n.copy()) for j, (p, n) in self.axes.items()}
        return c


def home_offsets(pose, elbow_stl, shoulder_stl):
    """Degrees to turn each joint from the STL pose to the proposed home."""
    off = {"joint_1": 0.0}
    p2, n2 = pose.axes["joint_2"]
    upper = elbow_stl - shoulder_stl
    off["joint_2"] = signed_angle(upper, np.array([0, 0, 1.0]), n2)
    pose.turn("joint_2", off["joint_2"])

    p3, n3 = pose.axes["joint_3"]
    r2 = tl.rot(n2, np.radians(off["joint_2"]))
    upper_home = upper @ r2.T
    _, n4 = pose.axes["joint_4"]
    forearm = -n4
    fwd = tl.unit(np.cross(n3, upper_home))
    if fwd[0] > 0:
        fwd = -fwd
    off["joint_3"] = signed_angle(forearm, fwd, n3)
    pose.turn("joint_3", off["joint_3"])

    _, n4 = pose.axes["joint_4"]
    _, n5 = pose.axes["joint_5"]
    _, n2 = pose.axes["joint_2"]
    off["joint_4"] = signed_angle(n5, n2, n4)
    pose.turn("joint_4", off["joint_4"])
    off["joint_5"] = 0.0
    return off


def sweep_from(pose, joint, solids_cache):
    i = JOINTS.index(joint)
    rng = np.random.default_rng(0)
    mov = [(lk, nm, t) for lk in tl.CHAIN[i + 1:] for nm, t in pose.parts[lk].items()]
    samples = [(nm, tl.inset_samples(t, 2.0, rng)) for _, nm, t in mov]
    moving = np.vstack([s for _, s in samples])
    owner = np.concatenate([np.full(len(s), nm, dtype=object) for nm, s in samples])
    static = {}
    for lk in tl.CHAIN[:i + 1]:
        for nm, t in pose.parts[lk].items():
            key = (lk, nm, i)
            if key not in solids_cache:
                solids_cache[key] = tl.Solid(t)
            static[nm] = solids_cache[key]
    p, n = pose.axes[joint]
    return tl.sweep(moving, owner, static, -np.inf, p, n, tl.BEARING_RADIUS_MM[joint])


def table_contact(pose, joint, floor_z):
    i = JOINTS.index(joint)
    v = np.vstack([t.reshape(-1, 3) for lk in tl.CHAIN[i + 1:] for t in pose.parts[lk].values()])
    p, n = pose.axes[joint]
    out = {}
    for sign in (1, -1):
        hit = None
        for k in range(1, int(180 / tl.FINE_DEG) + 1):
            deg = sign * k * tl.FINE_DEG
            if (((v - p) @ tl.rot(n, np.radians(deg)).T + p)[:, 2] < floor_z).any():
                hit = round(deg - sign * tl.FINE_DEG, 1)
                break
        out["positive" if sign > 0 else "negative"] = hit
    return out


def limits(selfcol):
    lo = -SERVO_HALF_DEG
    hi = SERVO_HALF_DEG
    if selfcol.get("negative"):
        lo = max(lo, selfcol["negative"]["deg"])
    if selfcol.get("positive"):
        hi = min(hi, selfcol["positive"]["deg"])
    return lo, hi


def figure(pose, joint, lim, table, floor_z, out_png):
    from PIL import Image, ImageDraw, ImageFont

    p, n = pose.axes[joint]
    if joint == "joint_1":
        cam = rjd.Camera(np.array([0, 0, 1.0]), np.array([-1.0, 0, 0]))
    elif joint == "joint_4":
        cam = rjd.Camera(-n + np.array([0, 0, 0.35]), np.array([0, 0, 1.0]))
    else:
        cam = rjd.Camera(np.array([0, -1.0, 0]), np.array([0, 0, 1.0]))
    poses = [(-SERVO_HALF_DEG, "home - 90°"), (0.0, "home (servo 90°)"), (SERVO_HALF_DEG, "home + 90°")]
    posed = [pose.copy().turn(joint, d) for d, _ in poses]
    allv = np.vstack([t.reshape(-1, 3)[::7] for ps in posed for lk in tl.CHAIN for t in ps.parts[lk].values()])
    groups = [(lk, col, list(tl.LINKS[lk])) for lk, col in zip(tl.CHAIN, [
        (150, 150, 155), (90, 140, 200), (240, 180, 60), (220, 90, 90), (120, 190, 120), (170, 120, 210)])]
    font = ImageFont.truetype(rjd.FONT, 20)
    bold = ImageFont.truetype(rjd.FONT_BOLD, 24)
    w, h = 560, 560
    canvas = Image.new("RGB", (3 * w, h + 150), (255, 255, 255))
    draw = ImageDraw.Draw(canvas)
    draw.text((20, 15), TITLES[joint], font=bold, fill=(20, 20, 20))
    original = rjd.read_stl
    for k, ((deg, name), ps) in enumerate(zip(poses, posed)):
        flat = {nm: t for lk in tl.CHAIN for nm, t in ps.parts[lk].items()}
        rjd.read_stl = lambda path, flat=flat: flat[Path(path).stem]
        try:
            img, to_px = rjd.render(groups, Path("."), lambda t: t, cam, (w, h), margin=30, extra_pts=[allv])
        finally:
            rjd.read_stl = original
        if joint not in ("joint_1", "joint_4"):
            d = ImageDraw.Draw(img)
            a, b = to_px(np.array([[-400, 0, floor_z], [400, 0, floor_z]]))
            d.line([tuple(a), tuple(b)], fill=(120, 80, 40), width=3)
        canvas.paste(img, (k * w, 60))
        inside = lim[0] - 1e-6 <= deg <= lim[1] + 1e-6
        status = "OK" if inside else f"blocked: limit {lim[0] if deg < 0 else lim[1]:+.1f}°"
        tab = table["negative" if deg < 0 else "positive"] if deg else None
        if inside and tab is not None and abs(deg) > abs(tab):
            status += f" (table at {tab:+.1f}°)"
        draw.text((k * w + 20, 70), f"{name}: {status}", font=font,
                  fill=(20, 120, 40) if status.startswith("OK") else (190, 40, 40))
    draw.text((20, h + 75), f"Proposed URDF limits about home: {lim[0]:+.1f}° … {lim[1]:+.1f}° "
              "(servo ±90° ∩ self-collision). Brown line = table. Positive = right-hand about the axis.",
              font=font, fill=(60, 60, 60))
    draw.text((20, h + 105), "Which servo end (0 or 180) is the + side depends on the mount; check at first power-up.",
              font=font, fill=(60, 60, 60))
    canvas.save(out_png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl_dir", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--figdir", type=Path)
    ap.add_argument("--gap", type=float, default=1.0)
    args = ap.parse_args()

    claw_map, _ = tl.build_claw_map(args.stl_dir, args.gap)
    parts = tl.load_links(args.stl_dir, claw_map)
    axes = tl.joint_axes()
    floor_z = float(np.concatenate([t.reshape(-1, 3) for t in parts["base_link"].values()])[:, 2].min())
    rel = tl.CAND["relations"]
    shoulder = np.array(rel["shoulder_point_at_arm_station_base"])
    elbow = np.array(rel["elbow_point_nearest_roll_base"])

    home = Pose(parts, axes)
    off = home_offsets(home, elbow, shoulder)

    out = {"home_offset_from_stl_pose_deg": {j: round(v, 3) for j, v in off.items()},
           "home_axes_base": {j: {"point_mm": p.round(3).tolist(), "dir": n.round(6).tolist()}
                              for j, (p, n) in home.axes.items()},
           "servo_half_range_deg": SERVO_HALF_DEG, "joints": {}}
    cache = {}
    for j in JOINTS:
        sc = sweep_from(home, j, cache)
        tb = table_contact(home, j, floor_z) if j != "joint_1" else {"positive": None, "negative": None}
        lo, hi = limits(sc)
        out["joints"][j] = {"self_collision_from_home": sc, "table_contact_from_home_deg": tb,
                            "proposed_limits_about_home_deg": [round(lo, 1), round(hi, 1)]}
        print(j, f"home {off[j]:+.2f}° from STL", f"limits {lo:+.1f} .. {hi:+.1f}", "table", tb, flush=True)
        if args.figdir:
            args.figdir.mkdir(parents=True, exist_ok=True)
            figure(home, j, (lo, hi), tb, floor_z, args.figdir / f"home_{j}.png")

    if args.json:
        args.json.write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
