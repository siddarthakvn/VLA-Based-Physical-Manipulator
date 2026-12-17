#!/usr/bin/env python3
"""Generate the rj45_arm_description parameters and link meshes from the Phase 1 spec data.

Read-only on the inputs. Uses the STL pose, the claw placement of
stl_tool0_and_limits.py, and the confirmed servo-90° home of home_pose_proposal.py.
URDF zero = that home. Every link frame sits on its joint axis with the
base_link orientation at home, so each joint origin is a pure translation and
each axis is the home axis direction in base_link.

The gripper linkage (gears, bars, fingers) becomes separate links placed at the
closed position, driven by gripper_joint with linear mimic followers fitted from
robot/reports/data/gripper_linkage.json (scripts/gripper_linkage.py).

Writes:
  <pkg>/urdf/rj45_arm_params.xacro   joint origins, axes, limits, inertials, tool0, gripper
  <pkg>/meshes/<link>.stl            link meshes in the link frame, metres (gitignored;
                                     derived from the kit STL files, not published)

Usage: python3 scripts/build_description.py <stl_dir> <package_dir>
Requires only numpy.
"""

import argparse
import json
import struct
from pathlib import Path

import numpy as np

import gripper_linkage as gl
import home_pose_proposal as hp
import stl_tool0_and_limits as tl

ROOT = Path(__file__).resolve().parent.parent

# ROBOT_SPEC.md -> Mass (ESTIMATE, grams): printed solid-PLA mass + servo bodies carried.
MASS_G = {"base_link": 279, "link_1": 186, "link_2": 104, "link_3": 130, "link_4": 36, "link_5": 71}

# ROBOT_SPEC.md -> Joint limits (COMPUTED, degrees about home).
LIMIT_DEG = {"joint_1": (-90.0, 90.0), "joint_2": (-90.0, 71.2), "joint_3": (-90.0, 45.2),
             "joint_4": (-90.0, 90.0), "joint_5": (-90.0, 90.0)}

# Nominal datasheet values at 4.8 V, not measured: MG995 0.20 s/60°, 8.5 kgf·cm stall;
# SG90 0.10 s/60°, 1.8 kgf·cm stall.
MG995 = {"velocity": np.radians(60) / 0.20, "effort": 8.5 * 0.0980665}
SG90 = {"velocity": np.radians(60) / 0.10, "effort": 1.8 * 0.0980665}
SERVO = {"joint_1": MG995, "joint_2": MG995, "joint_3": MG995, "joint_4": SG90, "joint_5": SG90}

PLA_G_PER_MM3 = 1.24e-3
GRIPPER_LINKS = {  # link: (kit part, parent link)
    "gripper_gear_1": ("Engranaje1", "link_5"), "gripper_gear_2": ("Engranaje2", "link_5"),
    "gripper_bar_1": ("Barra1", "link_5"), "gripper_bar_2": ("Barra2", "link_5"),
    "gripper_finger_1": ("Pinza1", "gripper_bar_1"), "gripper_finger_2": ("Pinza2", "gripper_bar_2"),
}
GRIPPER_PARTS = {part for part, _ in GRIPPER_LINKS.values()}

PARENT = {"joint_1": "base_link", "joint_2": "link_1", "joint_3": "link_2",
          "joint_4": "link_3", "joint_5": "link_4"}
CHILD = {j: tl.CHAIN[i + 1] for i, j in enumerate(hp.JOINTS)}


def write_stl(path, tri):
    tri = np.asarray(tri, np.float32)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.where(ln > 0, n / np.maximum(ln, 1e-30), 0).astype(np.float32)
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"rj45_arm_description link mesh (generated)".ljust(80, b" "))
        f.write(struct.pack("<I", len(tri)))
        f.write(rec.tobytes())


def mass_properties(tri_m, mass):
    """Uniform-density COM and inertia about the COM of a closed triangle mesh (metres)."""
    a, b, c = tri_m[:, 0], tri_m[:, 1], tri_m[:, 2]
    v = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    vol = v.sum()
    com = (v[:, None] * (a + b + c) / 4.0).sum(0) / vol
    s = a + b + c
    cov = sum(np.einsum("i,ij,ik->jk", v, x, x) for x in (a, b, c)) + np.einsum("i,ij,ik->jk", v, s, s)
    cov /= 20.0
    cov_com = cov - vol * np.outer(com, com)
    rho = mass / vol
    inertia = rho * (np.trace(cov_com) * np.eye(3) - cov_com)
    return vol, com, inertia


def fmt(v, nd=6):
    return " ".join(f"{x:.{nd}f}" for x in np.atleast_1d(v))


def inertial_lines(name, tri_m, mass_g):
    vol, com, inertia = mass_properties(tri_m, mass_g / 1000.0)
    return [
        f"  <!-- {name}: mesh volume {vol * 1e6:.2f} cm3, mass {mass_g:.2f} g (ESTIMATE) -->",
        f'  <xacro:property name="{name}_mass" value="{mass_g / 1000.0:.5f}"/>',
        f'  <xacro:property name="{name}_com" value="{fmt(com)}"/>',
    ] + [f'  <xacro:property name="{name}_{k}" value="{inertia[i, j]:.4e}"/>'
         for k, (i, j) in {"ixx": (0, 0), "ixy": (0, 1), "ixz": (0, 2),
                           "iyy": (1, 1), "iyz": (1, 2), "izz": (2, 2)}.items()]


def build_gripper(stl_dir, pose, link5_origin, mesh_dir):
    """Gripper links at the closed position (jaws touching) in the link_5 frame, plus mimic fits."""
    lin = json.loads((ROOT / "robot/reports/data/gripper_linkage.json").read_text())
    th_closed = lin["limits"]["negative"]["deg"]
    rows = [r for r in lin["sweep"] if r["theta"] >= th_closed]
    widest = max(rows, key=lambda r: r["gap_mm"])
    rows = [r for r in rows if r["theta"] <= widest["theta"]]
    closed = min(rows, key=lambda r: r["theta"])
    q = np.radians(np.array([r["theta"] for r in rows]) - th_closed)

    f = pose.parts["link_5"]["__claw_frame"][0] - link5_origin
    rmat = np.column_stack([f[1] - f[0], f[2] - f[0], f[3] - f[0]])

    def to_l5(p):
        return np.asarray(p) @ rmat.T + f[0]

    raw = {}
    for nm in GRIPPER_PARTS:
        t = gl.read_stl(stl_dir / f"{nm}.stl")
        if np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() < 0:
            t = t[:, ::-1]
        raw[nm] = t
    st = {s: gl.solve_side(th_closed, s) for s in gl.SIDES}
    placed = gl.moved_parts(raw, st)
    pivot = {"gripper_gear_1": gl.pin("gear1"), "gripper_gear_2": gl.pin("gear2"),
             "gripper_bar_1": gl.pin("bar1"), "gripper_bar_2": gl.pin("bar2"),
             "gripper_finger_1": st[1]["Q"], "gripper_finger_2": st[2]["Q"]}
    axis = tl.unit(rmat @ gl.Y)

    lines = ["  <!-- Gripper: links placed at the closed position (jaws touching); gripper_joint = driven gear "
             "(Engranaje2) angle from closed. Four-bar followers are linear mimic fits (scripts/gripper_linkage.py). -->",
             f'  <xacro:property name="gripper_axis" value="{fmt(axis, 7)}"/>',
             f'  <xacro:property name="gripper_upper" value="{q.max():.6f}"/>',
             f'  <xacro:property name="gripper_velocity" value="{SG90["velocity"]:.4f}"/>',
             f'  <xacro:property name="gripper_effort" value="{SG90["effort"]:.4f}"/>']
    moving_mass = 0.0
    for link, (part, parent) in GRIPPER_LINKS.items():
        p_l5 = to_l5(pivot[link])
        parent_l5 = np.zeros(3) if parent == "link_5" else to_l5(pivot[parent])
        tri_m = (to_l5(placed[part].reshape(-1, 3)).reshape(-1, 3, 3) - p_l5) / 1000.0
        write_stl(mesh_dir / f"{link}.stl", tri_m)
        vol_mm3 = abs(np.einsum("ij,ij->i", raw[part][:, 0], np.cross(raw[part][:, 1], raw[part][:, 2])).sum()) / 6
        mass_g = vol_mm3 * PLA_G_PER_MM3
        moving_mass += mass_g
        lines += [f'  <xacro:property name="{link}_xyz" value="{fmt((p_l5 - parent_l5) / 1000.0, 9)}"/>']
        lines += inertial_lines(link, tri_m, mass_g)

    fits = {}
    for s in (1, 2):
        sign = gl.SIDES[s][7]
        rel_finger = np.radians([r[f"side{s}_finger"] - r[f"side{s}_bar"] for r in rows])
        rel_finger_closed = np.radians(closed[f"side{s}_finger"] - closed[f"side{s}_bar"])
        bar = np.radians([r[f"side{s}_bar"] for r in rows])
        for key, y in ((f"gripper_finger_{s}", rel_finger - rel_finger_closed),
                       (f"gripper_bar_{s}", bar - np.radians(closed[f"side{s}_bar"]))):
            m = y[-1] / q[-1]
            fits[key] = {"multiplier": float(m), "offset": 0.0,
                         "max_error_deg": float(np.degrees(np.abs(m * q - y).max()))}
        fits[f"gripper_gear_{s}"] = {"multiplier": sign, "offset": 0.0, "max_error_deg": 0.0}
    for key, v in fits.items():
        lines += [f"  <!-- {key}: linear mimic exact at closed and widest, max error {v['max_error_deg']:.2f} deg between -->",
                  f'  <xacro:property name="{key}_mimic_m" value="{v["multiplier"]:.6f}"/>',
                  f'  <xacro:property name="{key}_mimic_off" value="{v["offset"]:.6f}"/>']
    print("gripper: closed at theta", th_closed, "deg; widest", widest["theta"], "deg, gap",
          round(widest["gap_mm"], 2), "mm; range", round(np.degrees(q.max()), 2), "deg")
    print("gripper mimic fits:", json.dumps(fits, indent=1))
    print("gripper moving parts mass g:", round(moving_mass, 2))
    return {"lines": lines, "moving_mass_g": moving_mass}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl_dir", type=Path)
    ap.add_argument("package_dir", type=Path)
    ap.add_argument("--gap", type=float, default=1.0)
    args = ap.parse_args()

    claw_map, _ = tl.build_claw_map(args.stl_dir, args.gap)
    parts = tl.load_links(args.stl_dir, claw_map)
    tool0_stl = np.array(json.loads((ROOT / "robot/reports/data/stl_tool0_limits.json").read_text())
                         ["tool0"]["point_base_mm"])
    parts["link_5"]["__tool0"] = np.tile(tool0_stl, (1, 3, 1))
    claw_frame = np.array([[0, 0, 0], [1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]])
    parts["link_5"]["__claw_frame"] = tl.to_base(claw_map(claw_frame))[None]
    rel = tl.CAND["relations"]
    pose = hp.Pose(parts, tl.joint_axes())
    off = hp.home_offsets(pose, np.array(rel["elbow_point_nearest_roll_base"]),
                          np.array(rel["shoulder_point_at_arm_station_base"]))

    origin = {"base_link": np.zeros(3), "link_1": pose.axes["joint_1"][0]}
    for j in hp.JOINTS[1:]:
        origin[CHILD[j]] = pose.axes[j][0]

    mesh_dir = args.package_dir / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    inertial = {}
    gripper = build_gripper(args.stl_dir, pose, origin["link_5"], mesh_dir)
    for lk in tl.CHAIN:
        tri = np.concatenate([t for nm, t in pose.parts[lk].items()
                              if not nm.startswith("__") and nm not in GRIPPER_PARTS])
        tri_m = (tri - origin[lk]) / 1000.0
        write_stl(mesh_dir / f"{lk}.stl", tri_m)
        mass_g = MASS_G[lk] - (gripper["moving_mass_g"] if lk == "link_5" else 0.0)
        vol, com, inertia = mass_properties(tri_m, mass_g / 1000.0)
        inertial[lk] = (com, inertia, vol, mass_g)

    p5 = pose.axes["joint_5"][0]
    tool0 = pose.parts["link_5"]["__tool0"][0, 0]
    _, n4 = pose.axes["joint_4"]
    z = tl.unit(-n4)
    x = tl.unit(np.array([0, 0, 1.0]) - z[2] * z)
    y = np.cross(z, x)
    r = np.column_stack([x, y, z])
    roll = np.arctan2(r[2, 1], r[2, 2])
    pitch = np.arcsin(-r[2, 0])
    yaw = np.arctan2(r[1, 0], r[0, 0])

    lines = [
        '<?xml version="1.0"?>',
        "<!-- GENERATED by scripts/build_description.py from robot/ROBOT_SPEC.md data. Do not edit by hand. -->",
        "<!-- Units: metres, radians, kg. URDF zero = confirmed servo-90 home (ROBOT_SPEC.md -> Home pose). -->",
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
        f"  <!-- Home offsets from the STL pose (deg): "
        + ", ".join(f"{j} {v:+.3f}" for j, v in off.items()) + " -->",
    ]
    for j in hp.JOINTS:
        p, n = pose.axes[j]
        xyz = (p - origin[PARENT[j]]) / 1000.0
        lo, hi = LIMIT_DEG[j]
        lines += [
            f'  <xacro:property name="{j}_xyz" value="{fmt(xyz, 9)}"/>',
            f'  <xacro:property name="{j}_axis" value="{fmt(tl.unit(n), 7)}"/>',
            f'  <xacro:property name="{j}_lower" value="{np.radians(lo):.6f}"/>',
            f'  <xacro:property name="{j}_upper" value="{np.radians(hi):.6f}"/>',
            f'  <xacro:property name="{j}_velocity" value="{SERVO[j]["velocity"]:.4f}"/>',
            f'  <xacro:property name="{j}_effort" value="{SERVO[j]["effort"]:.4f}"/>',
        ]
    for lk in tl.CHAIN:
        com, inertia, vol, mass_g = inertial[lk]
        lines += [
            f"  <!-- {lk}: mesh volume {vol * 1e6:.1f} cm3, mass {mass_g:.1f} g (ESTIMATE), uniform density -->",
            f'  <xacro:property name="{lk}_mass" value="{mass_g / 1000.0:.5f}"/>',
            f'  <xacro:property name="{lk}_com" value="{fmt(com)}"/>',
            f'  <xacro:property name="{lk}_ixx" value="{inertia[0, 0]:.4e}"/>',
            f'  <xacro:property name="{lk}_ixy" value="{inertia[0, 1]:.4e}"/>',
            f'  <xacro:property name="{lk}_ixz" value="{inertia[0, 2]:.4e}"/>',
            f'  <xacro:property name="{lk}_iyy" value="{inertia[1, 1]:.4e}"/>',
            f'  <xacro:property name="{lk}_iyz" value="{inertia[1, 2]:.4e}"/>',
            f'  <xacro:property name="{lk}_izz" value="{inertia[2, 2]:.4e}"/>',
        ]
    lines += [
        "  <!-- tool0: fingertip midpoint at the STL opening; z = approach (out of the fingers), x = up at home -->",
        f'  <xacro:property name="tool0_xyz" value="{fmt((tool0 - p5) / 1000.0, 9)}"/>',
        f'  <xacro:property name="tool0_rpy" value="{fmt([roll, pitch, yaw], 9)}"/>',
    ]
    lines += gripper["lines"]
    lines += ["</robot>", ""]
    out = args.package_dir / "urdf" / "rj45_arm_params.xacro"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines))
    print(out)
    print("tool0 at home, base_link (mm):", tool0.round(3))
    for lk in tl.CHAIN:
        print(lk, "volume cm3", round(inertial[lk][2] * 1e6, 1), "com m", inertial[lk][0].round(4))


if __name__ == "__main__":
    main()
