#!/usr/bin/env python3
"""Forward-kinematics check: expanded rj45_arm URDF vs the Phase 1 spec data.

Checks
  1. Names: links base_link, link_1..link_5, tool0, gripper links; actuated joint_1..joint_5
     and gripper_joint, five gripper mimic followers; no joint_6.
  2. Home (all joints 0): joint points and axes equal the home geometry in
     robot/reports/data/home_pose_proposal.json; spec link lengths; tool0 position and
     orientation (z = approach, x = up).
  3. Limits equal ROBOT_SPEC.md; inertias are positive definite and satisfy the
     triangle inequality.
  4. Random joint configurations within limits: URDF FK of tool0 equals the
     independent Phase 1 model (STL geometry turned joint by joint).
  5. Gripper: gripper_joint range, and fingertip gap at both ends vs scripts/gripper_linkage.py.

Usage: python3 scripts/check_fk.py <expanded.urdf> [--stl-dir brazo-robotico-stls] [--samples 200]
Exit code 0 only if every check passes. Requires only numpy.
"""

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
HOME = json.loads((ROOT / "robot/reports/data/home_pose_proposal.json").read_text())
JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
LIMIT_DEG = {"joint_1": (-90.0, 90.0), "joint_2": (-90.0, 71.2), "joint_3": (-90.0, 45.2),
             "joint_4": (-90.0, 90.0), "joint_5": (-90.0, 90.0)}
GRIPPER_LINKS = ["gripper_gear_1", "gripper_gear_2", "gripper_bar_1", "gripper_bar_2",
                 "gripper_finger_1", "gripper_finger_2"]
LINKAGE = json.loads((ROOT / "robot/reports/data/gripper_linkage.json").read_text())
TOL_MM = 1e-3
TOL_DIR = 1e-6

failures = []


def check(name, ok, detail=""):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))
    if not ok:
        failures.append(name)


def vec(s):
    return np.array([float(x) for x in s.split()])


def rot(axis, ang):
    k = axis / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * kx + (1 - np.cos(ang)) * kx @ kx


def rpy_matrix(r, p, y):
    return rot(np.array([0, 0, 1.0]), y) @ rot(np.array([0, 1.0, 0]), p) @ rot(np.array([1.0, 0, 0]), r)


class Urdf:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.links = {l.get("name"): l for l in root.findall("link")}
        self.joints = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            a = j.find("axis")
            lim = j.find("limit")
            mim = j.find("mimic")
            self.joints[j.get("name")] = {
                "mimic": (mim.get("joint"), float(mim.get("multiplier", 1)), float(mim.get("offset", 0)))
                if mim is not None else None,
                "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                "xyz": vec(o.get("xyz", "0 0 0")) if o is not None else np.zeros(3),
                "rpy": vec(o.get("rpy", "0 0 0")) if o is not None else np.zeros(3),
                "axis": vec(a.get("xyz")) if a is not None else None,
                "limit": (float(lim.get("lower")), float(lim.get("upper"))) if lim is not None else None,
            }
        self.child_joint = {j["child"]: n for n, j in self.joints.items()}

    def fk(self, q, link):
        """4x4 pose of `link` in base_link (metres)."""
        chain = []
        while link in self.child_joint:
            n = self.child_joint[link]
            chain.append(n)
            link = self.joints[n]["parent"]
        t = np.eye(4)
        for n in reversed(chain):
            j = self.joints[n]
            step = np.eye(4)
            step[:3, :3] = rpy_matrix(*j["rpy"])
            step[:3, 3] = j["xyz"]
            if j["type"] == "revolute":
                ang = q.get(n, 0.0)
                if j["mimic"] and n not in q:
                    src, mult, off = j["mimic"]
                    ang = mult * q.get(src, 0.0) + off
                m = np.eye(4)
                m[:3, :3] = rot(j["axis"], ang)
                step = step @ m
            t = t @ step
        return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    ap.add_argument("--stl-dir", type=Path, default=ROOT / "brazo-robotico-stls")
    ap.add_argument("--samples", type=int, default=200)
    ap.add_argument("--mesh-dir", type=Path, default=ROOT / "ros2_ws/src/rj45_arm_description/meshes")
    args = ap.parse_args()
    u = Urdf(args.urdf)

    expected_links = {"base_link", "link_1", "link_2", "link_3", "link_4", "link_5", "tool0"} | set(GRIPPER_LINKS)
    check("link names", set(u.links) == expected_links, ", ".join(sorted(u.links)))
    rev = sorted(n for n, j in u.joints.items() if j["type"] == "revolute" and not j["mimic"])
    check("actuated joints are joint_1..joint_5 + gripper_joint", set(rev) == set(JOINTS + ["gripper_joint"]),
          ", ".join(rev))
    mimics = sorted(n for n, j in u.joints.items() if j["mimic"])
    check("gripper followers all mimic gripper_joint",
          len(mimics) == 5 and all(u.joints[n]["mimic"][0] == "gripper_joint" for n in mimics), ", ".join(mimics))
    check("joint_6 not encoded", "joint_6" not in u.joints and "link_6" not in u.links)

    zero = {}
    for j in JOINTS:
        t = u.fk(zero, u.joints[j]["child"])
        p_mm = t[:3, 3] * 1000
        n = t[:3, :3] @ u.joints[j]["axis"]
        ref = HOME["home_axes_base"][j]
        dp = np.linalg.norm(p_mm - np.array(ref["point_mm"]))
        dn = np.linalg.norm(n / np.linalg.norm(n) - np.array(ref["dir"]))
        check(f"{j} home point", dp < TOL_MM, f"{dp:.2e} mm")
        check(f"{j} home axis", dn < TOL_DIR * 10, f"{dn:.2e}")
        lo, hi = u.joints[j]["limit"]
        check(f"{j} limits", abs(np.degrees(lo) - LIMIT_DEG[j][0]) < 1e-3 and abs(np.degrees(hi) - LIMIT_DEG[j][1]) < 1e-3,
              f"{np.degrees(lo):+.2f} / {np.degrees(hi):+.2f} deg")

    p = {j: u.fk(zero, u.joints[j]["child"])[:3, 3] * 1000 for j in JOINTS}
    n = {j: u.fk(zero, u.joints[j]["child"])[:3, :3] @ u.joints[j]["axis"] for j in JOINTS}
    check("shoulder height 70.453 mm", abs(p["joint_2"][2] - 70.453) < TOL_MM, f"{p['joint_2'][2]:.4f}")
    check("shoulder -> elbow 120.000 mm", abs(np.linalg.norm(p["joint_3"] - p["joint_2"]) - 120.0) < TOL_MM,
          f"{np.linalg.norm(p['joint_3'] - p['joint_2']):.4f}")
    along = (p["joint_5"] - p["joint_3"]) @ (-n["joint_4"])
    check("elbow -> joint_5 along roll 120.600 mm", abs(along - 120.6) < TOL_MM, f"{along:.4f}")
    check("upper arm vertical at home", np.degrees(np.arccos(np.clip(
        (p["joint_3"] - p["joint_2"])[2] / np.linalg.norm(p["joint_3"] - p["joint_2"]), -1, 1))) < 1e-3)
    check("forearm horizontal at home", abs(n["joint_4"][2]) < 1e-6, f"z = {n['joint_4'][2]:.2e}")

    t0 = u.fk(zero, "tool0")
    fwd = -n["joint_4"] / np.linalg.norm(n["joint_4"])
    n5 = n["joint_5"] / np.linalg.norm(n["joint_5"])
    up = np.cross(fwd, n5)
    d = t0[:3, 3] * 1000 - p["joint_5"]
    check("tool0 forward 130.606 mm", abs(d @ fwd - 130.606) < 2e-3, f"{d @ fwd:.4f}")
    check("tool0 along joint_5 -7.336 mm", abs(d @ n5 + 7.336) < 2e-3, f"{d @ n5:.4f}")
    check("tool0 up -4.873 mm", abs(d @ up + 4.873) < 2e-3, f"{d @ up:.4f}")
    check("tool0 z = approach", np.linalg.norm(t0[:3, 2] - fwd) < 1e-6)
    check("tool0 x = up at home", abs(t0[:3, 0] @ np.array([0, 0, 1.0]) - 1) < 1e-6 or
          np.linalg.norm(t0[:3, 0] - (lambda v: v / np.linalg.norm(v))(np.array([0, 0, 1.0]) - fwd[2] * fwd)) < 1e-6)

    lo, hi = u.joints["gripper_joint"]["limit"]
    th_c = LINKAGE["limits"]["negative"]["deg"]
    rows = [r for r in LINKAGE["sweep"] if r["theta"] >= th_c]
    widest = max(rows, key=lambda r: r["gap_mm"])
    check("gripper_joint 0 = jaws touching, upper = widest gap", lo == 0.0 and
          abs(np.degrees(hi) - (widest["theta"] - th_c)) < 1e-3, f"0 / {np.degrees(hi):.2f} deg")
    if (args.mesh_dir / "gripper_finger_1.stl").exists():
        sys.path.insert(0, str(ROOT / "scripts"))
        from stl_geometry_audit import read_stl
        tips = {}
        for s in (1, 2):
            v = read_stl(args.mesh_dir / f"gripper_finger_{s}.stl").reshape(-1, 3)
            t_f = u.fk(zero, f"gripper_finger_{s}")
            proj = (v @ t_f[:3, :3].T + t_f[:3, 3]) @ t0[:3, 2]
            tips[s] = v[proj > proj.max() - 1e-3].mean(0)

        def gap(q):
            pts = [u.fk(q, f"gripper_finger_{s}") @ np.append(tips[s], 1) for s in (1, 2)]
            return np.linalg.norm(pts[0][:3] - pts[1][:3]) * 1000

        closed = min(rows, key=lambda r: r["theta"])

        def exact(r):
            q = {"gripper_joint": np.radians(r["theta"] - th_c)}
            for s in (1, 2):
                rel = lambda x: x[f"side{s}_finger"] - x[f"side{s}_bar"]
                q[f"gripper_gear_{s}_joint"] = np.radians(r[f"side{s}_gear"] - closed[f"side{s}_gear"])
                q[f"gripper_bar_{s}_joint"] = np.radians(r[f"side{s}_bar"] - closed[f"side{s}_bar"])
                q[f"gripper_finger_{s}_joint"] = np.radians(rel(r) - rel(closed))
            return q

        g0, g1 = gap({"gripper_joint": 0.0}), gap({"gripper_joint": hi})
        check("fingertip gap at gripper_joint = 0 matches linkage", abs(g0 - closed["gap_mm"]) < 0.5,
              f"{g0:.2f} vs {closed['gap_mm']:.2f} mm")
        check("fingertip gap at gripper_joint upper matches linkage", abs(g1 - widest["gap_mm"]) < 0.5,
              f"{g1:.2f} vs {widest['gap_mm']:.2f} mm")
        dev = [(abs(gap({"gripper_joint": exact(r)["gripper_joint"]}) - gap(exact(r))), gap(exact(r)))
               for r in rows if r["theta"] <= widest["theta"]]
        print(f"[INFO] fingertip gap, linear mimic vs exact linkage angles: max {max(d for d, _ in dev):.2f} mm "
              f"over the range, max {max(d for d, g in dev if g <= 20.0):.2f} mm while the gap is <= 20 mm")
    else:
        print(f"[SKIP] fingertip gap: meshes not found in {args.mesh_dir}")

    root = ET.parse(args.urdf).getroot()
    total = 0.0
    for l in root.findall("link"):
        i = l.find("inertial")
        if i is None:
            continue
        m = float(i.find("mass").get("value"))
        total += m
        a = i.find("inertia").attrib
        tensor = np.array([[float(a["ixx"]), float(a["ixy"]), float(a["ixz"])],
                           [float(a["ixy"]), float(a["iyy"]), float(a["iyz"])],
                           [float(a["ixz"]), float(a["iyz"]), float(a["izz"])]])
        ev = np.linalg.eigvalsh(tensor)
        ok = ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-9)
        check(f"{l.get('name')} inertia valid", ok, f"eig {ev.min():.2e}..{ev.max():.2e}")
    check("total modelled mass 0.806 kg", abs(total - 0.806) < 1e-4, f"{total:.5f} kg")

    if args.stl_dir.exists():
        sys.path.insert(0, str(ROOT / "scripts"))
        import home_pose_proposal as hp
        import stl_tool0_and_limits as tl
        claw_map, _ = tl.build_claw_map(args.stl_dir, 1.0)
        parts = tl.load_links(args.stl_dir, claw_map)
        tool0_stl = np.array(json.loads((ROOT / "robot/reports/data/stl_tool0_limits.json").read_text())
                             ["tool0"]["point_base_mm"])
        light = {lk: {} for lk in parts}
        light["link_5"]["__tool0"] = np.tile(tool0_stl, (1, 3, 1))
        rel = tl.CAND["relations"]
        home = hp.Pose(light, tl.joint_axes())
        hp.home_offsets(home, np.array(rel["elbow_point_nearest_roll_base"]),
                        np.array(rel["shoulder_point_at_arm_station_base"]))
        rng = np.random.default_rng(1)
        worst = 0.0
        for _ in range(args.samples):
            q = {j: rng.uniform(*np.radians(LIMIT_DEG[j])) for j in JOINTS}
            pose = home.copy()
            for j in JOINTS:
                pose.turn(j, np.degrees(q[j]))
            ref = pose.parts["link_5"]["__tool0"][0, 0]
            worst = max(worst, np.linalg.norm(u.fk(q, "tool0")[:3, 3] * 1000 - ref))
        check(f"tool0 FK vs Phase 1 model, {args.samples} random poses", worst < TOL_MM, f"max {worst:.2e} mm")
    else:
        print(f"[SKIP] random-pose comparison: {args.stl_dir} not found")

    print(f"\n{'ALL PASS' if not failures else f'{len(failures)} FAILED'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
