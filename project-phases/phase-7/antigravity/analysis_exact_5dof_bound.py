#!/usr/bin/env python3
"""Exact 5-DOF geometric & kinematic upper-bound analysis for Phase 7 set-1.

Checks all 4 blocks (translation_only, rotation_only, grasp_only, full_set1)
against BOTH:
  (1) Baseline pos+approach IK (teacher v8 aim)
  (2) Unconstrained 5-DOF joint-space minimization of exact USD-cube penetration
      at seated depth s >= 14.0 mm (with |up| <= 0.5, |lat| <= 0.5, joint margin 1 deg)
  (3) Pure 3D geometric clearance bounds for single-axis roll, yaw, pitch at s = 14.0 mm

No Isaac Sim. Pure numpy. Writes results_from_antigravity/exact_5dof_bound.json.
"""

import json
import sys
from pathlib import Path
import numpy as np

ROOT = Path("/home/kvn/phase 7 evaluation")
sys.path.insert(0, str(ROOT / "workspace/scripts"))
sys.path.insert(0, str(ROOT / "workspace/simulation/isaac"))

from check_fk import Urdf, rot as urdf_rot
from ik_solver import ArmIk, ARM
from phase7_scene import fixture_transform, grasp_transform, penetration_mm as cube_penetration

URDF_PATH = ROOT / "workspace/simulation/isaac/output/rj45_arm.urdf"
DESIGN_PATH = ROOT / "recorded/configs/rj45_fixture_design.json"
SET1_PATH = ROOT / "recorded/configs/phase7_set1_config.json"
OUT_PATH = ROOT / "results_from_antigravity/exact_5dof_bound.json"


def build_nominal_scene_cubes(design):
    face_x = design["chosen"]["face_x_mm"] / 1000.0
    face_y = design["chosen"]["y_mm"] / 1000.0
    face_z = design["chosen"]["z_mm"] / 1000.0
    d = design["dimensions_mm"]
    w = d["jack_opening_width"]["value"] / 1000.0
    h = d["jack_opening_height"]["value"] / 1000.0
    slot_w = d["jack_latch_slot_width"]["value"] / 1000.0
    slot_h = d["jack_latch_slot_height"]["value"] / 1000.0
    depth = 0.017
    t_wall = 0.002
    ledge_h = slot_h - h
    ledge_w = (w - slot_w) / 2.0
    T_port_nom = np.array([
        [0.0, 0.0, -1.0, face_x],
        [0.0, 1.0,  0.0, face_y],
        [1.0, 0.0,  0.0, face_z],
        [0.0, 0.0,  0.0, 1.0],
    ])
    cubes = []
    def add_cube(name, up_c, lat_c, dep_c, hu, hl, hd):
        T = np.eye(4)
        T[:3, 3] = [up_c, lat_c, dep_c]
        cubes.append((name, T_port_nom @ T, np.array([hu, hl, hd])))
    ht, hd = t_wall / 2.0, depth / 2.0
    add_cube("top", h/2 + ht, 0.0, hd, ht, w/2 + t_wall, hd)
    add_cube("bottom", -h/2 - ledge_h - ht, 0.0, hd, ht, w/2 + t_wall, hd)
    add_cube("left", -ledge_h/2, w/2 + ht, hd, (h + ledge_h)/2, ht, hd)
    add_cube("right", -ledge_h/2, -w/2 - ht, hd, (h + ledge_h)/2, ht, hd)
    add_cube("ledge_left", -h/2 - ledge_h/2, slot_w/2 + ledge_w/2, hd, ledge_h/2, ledge_w/2, hd)
    add_cube("ledge_right", -h/2 - ledge_h/2, -slot_w/2 - ledge_w/2, hd, ledge_h/2, ledge_w/2, hd)
    add_cube("back", -ledge_h/2, 0.0, 0.015 + ht, (h + ledge_h)/2, w/2, ht)
    return T_port_nom, cubes


def plug_box_specs():
    unit = np.array([[x, y, z, 1.0] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]).T
    specs = [
        ("body", np.array([0.0, 0.0, -0.01124]), np.array([0.0033, 0.005842, 0.01124])),
        ("latch", np.array([-0.0040005, 0.0, -0.0093025]), np.array([0.0007005, 0.00305, 0.0073025])),
    ]
    out = []
    for name, c, h in specs:
        pts = unit.copy()
        pts[:3] = pts[:3] * h[:, None] + c[:, None]
        out.append((name, pts))
    return out


def rot_err_vec(R_des, R_cur):
    Re = R_des @ R_cur.T
    ang = np.arccos(np.clip((np.trace(Re) - 1.0) / 2.0, -1.0, 1.0))
    if ang < 1e-12:
        return np.zeros(3)
    axis = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    n = np.linalg.norm(axis)
    return np.zeros(3) if n < 1e-12 else axis / n * ang


def rpy_port_deg(R_port_plug):
    roll = np.degrees(np.arctan2(R_port_plug[1, 0], R_port_plug[0, 0]))
    pitch = np.degrees(np.arctan2(R_port_plug[0, 2], R_port_plug[2, 2]))
    yaw = np.degrees(np.arctan2(R_port_plug[1, 2], R_port_plug[2, 2]))
    return np.array([roll, pitch, yaw])


def pure_geometry_limits(T_port_nom, cubes_nom, plug_specs):
    """Exact max single-axis roll / yaw / pitch inside jack with cube_pen <= 0.1 mm at s=14 mm."""
    cubes = [(T_c, h) for (_, T_c, h) in cubes_nom]
    results = {}
    for axis_name, axis_idx in [("roll_z", 2), ("pitch_y", 1), ("yaw_x", 0)]:
        axis = np.zeros(3); axis[axis_idx] = 1.0
        max_ok = 0.0
        first_fail = None
        for deg in np.linspace(0.0, 5.0, 501):
            T_rel = np.eye(4)
            T_rel[:3, :3] = urdf_rot(axis, np.radians(deg))
            T_rel[:3, 3] = [0.0, 0.0, 0.014]
            T_plug = T_port_nom @ T_rel
            corners = [(T_plug @ pts)[:3].T for (_, pts) in plug_specs]
            pen = cube_penetration(corners, cubes)
            if pen <= 0.1:
                max_ok = float(deg)
            elif first_fail is None:
                first_fail = (float(deg), float(pen))
        results[axis_name] = {"max_deg_pen_le_0p1": round(max_ok, 3), "first_fail": first_fail}
    # Also check roll with optimal up/lat tip shift in +-0.5 mm at s=14 mm (can shifting help roll? No, pure rotation!)
    # Check yaw with optimal lat shift in +-0.5 mm at s=14 mm (pivoting about jack midpoint s=7 mm doubles max yaw!)
    max_yaw_pivoted = 0.0
    for deg in np.linspace(0.0, 5.0, 501):
        # pivot at s = 7 mm so tip moves +7mm*sin(yaw) and face moves -7mm*sin(yaw)
        ang = np.radians(deg)
        best_p = 999.0
        for lat_mm in np.linspace(-0.5, 0.5, 41):
            T_rel = np.eye(4)
            T_rel[:3, :3] = urdf_rot(np.array([1.0, 0.0, 0.0]), ang)
            T_rel[:3, 3] = [0.0, lat_mm / 1000.0, 0.014]
            T_plug = T_port_nom @ T_rel
            corners = [(T_plug @ pts)[:3].T for (_, pts) in plug_specs]
            best_p = min(best_p, cube_penetration(corners, cubes))
        if best_p <= 0.1:
            max_yaw_pivoted = float(deg)
    results["yaw_x_with_lat_pivot"] = round(max_yaw_pivoted, 3)

    max_pitch_pivoted = 0.0
    for deg in np.linspace(0.0, 5.0, 501):
        ang = np.radians(deg)
        best_p = 999.0
        for up_mm in np.linspace(-0.5, 0.5, 41):
            T_rel = np.eye(4)
            T_rel[:3, :3] = urdf_rot(np.array([0.0, 1.0, 0.0]), ang)
            T_rel[:3, 3] = [up_mm / 1000.0, 0.0, 0.014]
            T_plug = T_port_nom @ T_rel
            corners = [(T_plug @ pts)[:3].T for (_, pts) in plug_specs]
            best_p = min(best_p, cube_penetration(corners, cubes))
        if best_p <= 0.1:
            max_pitch_pivoted = float(deg)
    results["pitch_y_with_up_pivot"] = round(max_pitch_pivoted, 3)
    return results


def solve_tip_pose_5dof(ik, urdf, T_port, T_tip_in_tool, s_mm, w_pos=1.0, w_roll=0.0, w_py=0.05, q0=None, up_mm=0.0, lat_mm=0.0):
    tip_pos = T_port[:3, 3] + T_port[:3, :3] @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
    margin = np.radians(1.0)
    lo, hi = ik.lower + margin, ik.upper - margin
    q = np.radians([-0.02, 22.0, 17.0, 0.08, -39.0]) if q0 is None else np.clip(q0.copy(), lo, hi)
    W = np.array([w_pos, w_pos, w_pos, w_py, w_py, w_roll])
    Rp = T_port[:3, :3].T
    def tip_pose(qq):
        return urdf.fk(dict(zip(ARM, qq)), "tool0") @ T_tip_in_tool
    for _ in range(60):
        T0 = tip_pose(q)
        dp = Rp @ (tip_pos - T0[:3, 3])
        dr = Rp @ rot_err_vec(T_port[:3, :3], T0[:3, :3])
        e = np.concatenate([dp, dr]) * W
        J = np.zeros((6, 5))
        eps = 1e-6
        for j in range(5):
            dq = q.copy(); dq[j] += eps
            Tp = tip_pose(dq)
            J[:3, j] = Rp @ (Tp[:3, 3] - T0[:3, 3]) / eps
            J[3:, j] = Rp @ rot_err_vec(Tp[:3, :3], T0[:3, :3]) / eps
        Jw = J * W[:, None]
        dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-8 * np.eye(6), e)
        q = np.clip(q + dq, lo, hi)
        if np.linalg.norm(e) < 1e-7:
            break
    T0 = tip_pose(q)
    tip_port_mm = Rp @ (T0[:3, 3] - T_port[:3, 3]) * 1000.0
    ang_deg = rpy_port_deg(Rp @ T0[:3, :3])
    return q, T0, tip_port_mm, ang_deg


def exact_pen_at_pose(T0, T_port, cubes, plug_specs):
    """Exact cube penetration AND exact ADR 0005 pose check."""
    tip_mm = T_port[:3, :3].T @ (T0[:3, 3] - T_port[:3, 3]) * 1000.0
    corners = [(T0 @ pts)[:3].T for (_, pts) in plug_specs]
    pen = cube_penetration(corners, cubes)
    return pen, tip_mm


def optimize_seated_q(ik, urdf, T_port, T_tip_in_tool, cubes, plug_specs, q_seed, s_mm=14.0):
    """Find best joint config q inside ADR 0005 seated box minimizing exact cube penetration."""
    margin = np.radians(1.0)
    lo, hi = ik.lower + margin, ik.upper - margin
    Rp = T_port[:3, :3].T
    def eval_q(qq):
        T0 = urdf.fk(dict(zip(ARM, qq)), "tool0") @ T_tip_in_tool
        pen, tip_mm = exact_pen_at_pose(T0, T_port, cubes, plug_specs)
        viol = 0.0
        if tip_mm[2] < 14.0:
            viol += (14.0 - tip_mm[2]) * 10.0
        if tip_mm[2] > 15.0:
            viol += (tip_mm[2] - 15.0) * 10.0
        if abs(tip_mm[0]) > 0.5:
            viol += (abs(tip_mm[0]) - 0.5) * 10.0
        if abs(tip_mm[1]) > 0.5:
            viol += (abs(tip_mm[1]) - 0.5) * 10.0
        return pen + viol, pen, tip_mm, rpy_port_deg(Rp @ T0[:3, :3])

    # Search over a smart grid of (up, lat, w_roll, w_py) using IK first
    best_obj, best_pen, best_tip, best_rpy, best_q = 999.0, 999.0, None, None, q_seed.copy()
    for lat_mm in (-0.4, -0.2, 0.0, 0.2, 0.4):
        for w_roll in (0.0, 0.02, 0.05, 0.15):
            q, T0, tip_mm, adeg = solve_tip_pose_5dof(ik, urdf, T_port, T_tip_in_tool, s_mm, 1.0, w_roll, 0.05, q_seed, 0.0, lat_mm)
            obj, pen, tmm, rdeg = eval_q(q)
            if obj < best_obj:
                best_obj, best_pen, best_tip, best_rpy, best_q = obj, pen, tmm, rdeg, q.copy()

    # Refine directly in 5D joint space with random/pattern search (fast, exact!)
    q = best_q.copy()
    rng = np.random.default_rng(0)
    for step_deg in (0.5, 0.2, 0.05, 0.01):
        step = np.radians(step_deg)
        for _ in range(40):
            # coordinate + random directions
            for j in range(5):
                for sgn in (-1.0, 1.0):
                    cand = np.clip(q + sgn * step * np.eye(5)[j], lo, hi)
                    obj, pen, tmm, rdeg = eval_q(cand)
                    if obj < best_obj:
                        best_obj, best_pen, best_tip, best_rpy, q = obj, pen, tmm, rdeg, cand
            cand = np.clip(q + rng.normal(0, step, 5), lo, hi)
            obj, pen, tmm, rdeg = eval_q(cand)
            if obj < best_obj:
                best_obj, best_pen, best_tip, best_rpy, q = obj, pen, tmm, rdeg, cand
    return q, best_pen, best_tip, best_rpy


def main():
    design = json.loads(DESIGN_PATH.read_text())
    set1 = json.loads(SET1_PATH.read_text())
    urdf = Urdf(URDF_PATH)
    ik = ArmIk(URDF_PATH)
    T_port_nom, cubes_nom = build_nominal_scene_cubes(design)
    tip_off_m = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face_m = np.array([design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    plug_specs = plug_box_specs()
    T_tip_nom = np.eye(4); T_tip_nom[2, 3] = tip_off_m

    print("=== 1. PURE 3D GEOMETRIC LIMITS AT s = 14.0 mm (INDEPENDENT OF ARM!) ===")
    geo = pure_geometry_limits(T_port_nom, cubes_nom, plug_specs)
    print(json.dumps(geo, indent=2))

    # Also test exact 5-DOF optimal seated pose on ALL 4 blocks!
    blocks = ["translation_only", "rotation_only", "grasp_only", "full_set1"]
    summary = {"geometry_limits_s14": geo, "blocks": {}}
    for blk in blocks:
        rows = []
        base_ok, opt_ok, zero_roll_ok = 0, 0, 0
        print(f"\n=== BLOCK: {blk} (16 set-1 sources, s=14.0 mm) ===")
        for tr in set1["trials"]:
            jshift = tr["jack_shift_mm"] if blk in ("translation_only", "full_set1") else [0, 0, 0]
            jrot = tr["jack_rot_deg"] if blk in ("rotation_only", "full_set1") else [0, 0, 0]
            gshift = tr["grasp_shift_mm"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            grot = tr["grasp_rot_deg"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            T_fix = fixture_transform(face_m, approach, jshift, jrot)
            T_grasp = grasp_transform(gshift, grot, tip_off_m)
            T_port = T_fix @ T_port_nom
            T_tip_in_tool = T_tip_nom @ T_grasp
            # Wait: check grasp composition! In eval_phase7_oracle.py line 162:
            # plug_op = plug_authored @ T_grasp. tip_in_tool = T_tip_nom @ inv... wait:
            # In phase7_scene.py: T_grasp = trans(tip) @ offset @ trans(-tip), applied to held_plug (which is at identity relative to tool0? Wait: check!)
            # So in tool0 frame: tip_new = T_grasp @ tip_nom!
            # Wait: let's verify: plug_specs are in the plug_tip frame!
            # If held_plug is multiplied on the right by T_grasp, then every child prim of held_plug (body, latch, plug_tip)
            # is transformed in tool0 frame by T_grasp (assuming held_plug authored = identity)!
            # So T_tip_in_tool_new = T_grasp @ T_tip_nom!
            T_tip_in_tool = T_grasp @ T_tip_nom
            cubes = [(T_fix @ T_c, h) for (_, T_c, h) in cubes_nom]

            # (a) Baseline pos+approach IK (aiming true tip!)
            q_b, T0_b, tip_b, rpy_b = solve_tip_pose_5dof(ik, urdf, T_port, T_tip_in_tool, 14.0, 1.0, 0.0, 0.05)
            pen_b, _ = exact_pen_at_pose(T0_b, T_port, cubes, plug_specs)
            ok_b = bool(pen_b <= 0.1 and abs(tip_b[0]) <= 0.5 and abs(tip_b[1]) <= 0.5 and tip_b[2] >= 14.0)

            # (b) Optimal 5-DOF seated pose minimizing exact penetration
            q_o, pen_o, tip_o, rpy_o = optimize_seated_q(ik, urdf, T_port, T_tip_in_tool, cubes, plug_specs, q_b, 14.0)
            ok_o = bool(pen_o <= 0.1 and abs(tip_o[0]) <= 0.5 and abs(tip_o[1]) <= 0.5 and tip_o[2] >= 14.0)

            # (c) ALSO check start_roll at s = -6.0 mm (baseline aim)
            q_s, T0_s, tip_s, rpy_s = solve_tip_pose_5dof(ik, urdf, T_port, T_tip_in_tool, -6.0, 1.0, 0.0, 0.05)

            base_ok += int(ok_b)
            opt_ok += int(ok_o)
            row = {
                "id": tr["id"],
                "base_s14_pen_mm": round(float(pen_b), 4),
                "base_s14_rpy_deg": np.round(rpy_b, 3).tolist(),
                "base_s14_ok": ok_b,
                "opt_s14_pen_mm": round(float(pen_o), 4),
                "opt_s14_tip_mm": np.round(tip_o, 3).tolist(),
                "opt_s14_rpy_deg": np.round(rpy_o, 3).tolist(),
                "opt_s14_ok": ok_o,
                "start_s_neg6_rpy_deg": np.round(rpy_s, 3).tolist(),
            }
            rows.append(row)
            print(f"  id {tr['id']:2d}: base_pen={pen_b:.3f} (roll={rpy_b[0]:+6.2f}°, ok={int(ok_b)}) | "
                  f"opt_pen={pen_o:.3f} (tip={np.round(tip_o,2)}, rpy={np.round(rpy_o,2)}, ok={int(ok_o)})")
        print(f"  --> {blk}: baseline s=14 feasible = {base_ok}/16 | OPTIMAL 5-DOF s=14 feasible = {opt_ok}/16")
        summary["blocks"][blk] = {"base_s14_ok": base_ok, "opt_s14_ok": opt_ok, "rows": rows}

    OUT_PATH.write_text(json.dumps(summary, indent=2) + "\n")
    print("\nWrote", OUT_PATH)


if __name__ == "__main__":
    main()
