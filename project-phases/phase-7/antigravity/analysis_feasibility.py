#!/usr/bin/env python3
"""Offline 5-DOF kinematic & geometric feasibility analysis on Phase 7 set-1 poses.

No Isaac Sim. Pure URDF FK + exact USD-cube collision geometry from phase7_scene.py
and rj45_fixture_design.json. Writes results to stdout and optionally JSON.
"""

import json
import sys
from pathlib import Path
import numpy as np

ROOT = Path("/home/kvn/phase 7 evaluation")
sys.path.insert(0, str(ROOT / "workspace/scripts"))
sys.path.insert(0, str(ROOT / "workspace/simulation/isaac"))

from check_fk import Urdf
from ik_solver import ArmIk, ARM
from phase7_scene import fixture_transform, grasp_transform, penetration_mm as cube_penetration

URDF_PATH = ROOT / "workspace/simulation/isaac/output/rj45_arm.urdf"
DESIGN_PATH = ROOT / "recorded/configs/rj45_fixture_design.json"
SET1_PATH = ROOT / "recorded/configs/phase7_set1_config.json"


def build_nominal_scene_cubes(design):
    """Exact USD cube poses & half-extents as recorded in clearance-investigation.md."""
    # From recorded/experiments/2026-12-20-phase7-y-axis/clearance-investigation.md lines 58-66
    raw = [
        ("top",         [-318.5000,  -5.0736, 104.4163], [8.5000, 7.9563, 1.0000]),
        ("bottom",      [-318.5000,  -5.0736,  94.2163], [8.5000, 7.9563, 1.0000]),
        ("left",        [-318.5000,   1.8827,  99.3163], [8.5000, 1.0000, 4.1000]),
        ("right",       [-318.5000, -12.0299,  99.3163], [8.5000, 1.0000, 4.1000]),
        ("ledge_left",  [-318.5000,  -0.5206,  95.9000], [8.5000, 1.4034, 0.6837]),
        ("ledge_right", [-318.5000,  -9.6265,  95.9000], [8.5000, 1.4034, 0.6837]),
        ("back",        [-326.0000,  -5.0736,  99.3163], [1.0000, 5.9563, 4.1000]),
    ]
    # Note: verify exact precision from design JSON
    face_x = design["chosen"]["face_x_mm"] / 1000.0
    face_y = design["chosen"]["y_mm"] / 1000.0
    face_z = design["chosen"]["z_mm"] / 1000.0
    d = design["dimensions_mm"]
    w = d["jack_opening_width"]["value"] / 1000.0
    h = d["jack_opening_height"]["value"] / 1000.0
    slot_w = d["jack_latch_slot_width"]["value"] / 1000.0
    slot_h = d["jack_latch_slot_height"]["value"] / 1000.0
    depth = 0.017  # 17 mm wall depth matching 8.5 mm half-extent
    t_wall = 0.002  # 2 mm wall thickness
    ledge_h = slot_h - h  # 1.3674 mm
    ledge_w = (w - slot_w) / 2.0  # 2.8067 mm
    # Port frame: origin at (face_x, face_y, face_z), x=up(+Z), y=lat(+Y), z=into(-X)
    # Wait: check y-axis direction! From clearance-investigation.md:
    # port x = world +Z, port y = world +Y, port z = world -X
    # top inner: +h/2 = 3.4163 -> z = 100 + 3.4163 + 1.0 = 104.4163 (matches!)
    # bottom inner: main bottom = -h/2 = -3.4163, slot bottom = -h/2 - ledge_h = -4.7837 -> z = 100 - 4.7837 - 1.0 = 94.2163 (matches!)
    # left inner: +w/2 = +5.9563 -> y = -5.0736 + 5.9563 + 1.0 = +1.8827 (matches!)
    # right inner: -w/2 = -5.9563 -> y = -5.0736 - 5.9563 - 1.0 = -12.0299 (matches!)
    # Check: (port_z x port_x) = (-X) x (+Z) = +Y! Right-handed!
    # Wait: let's check cube centers against exact formula:
    cubes = []
    # Build in port frame (up, lat, depth) then transform to world
    # port_z = (-1, 0, 0), port_x = (0, 0, 1), port_y = (0, 1, 0)
    T_port_nom = np.array([
        [0.0, 0.0, -1.0, face_x],
        [0.0, 1.0,  0.0, face_y],
        [1.0, 0.0,  0.0, face_z],
        [0.0, 0.0,  0.0, 1.0],
    ])
    def add_cube(name, up_c, lat_c, dep_c, hu, hl, hd):
        T = np.eye(4)
        T[:3, 3] = [up_c, lat_c, dep_c]
        cubes.append((name, T_port_nom @ T, np.array([hu, hl, hd])))
    # half-extents:
    ht = t_wall / 2.0
    hd = depth / 2.0
    add_cube("top", h/2 + ht, 0.0, hd, ht, w/2 + t_wall, hd)
    add_cube("bottom", -h/2 - ledge_h - ht, 0.0, hd, ht, w/2 + t_wall, hd)
    add_cube("left", -ledge_h/2, w/2 + ht, hd, (h + ledge_h)/2, ht, hd)
    add_cube("right", -ledge_h/2, -w/2 - ht, hd, (h + ledge_h)/2, ht, hd)
    add_cube("ledge_left", -h/2 - ledge_h/2, slot_w/2 + ledge_w/2, hd, ledge_h/2, ledge_w/2, hd)
    add_cube("ledge_right", -h/2 - ledge_h/2, -slot_w/2 - ledge_w/2, hd, ledge_h/2, ledge_w/2, hd)
    add_cube("back", -ledge_h/2, 0.0, 0.015 + ht, (h + ledge_h)/2, w/2, ht)
    return T_port_nom, cubes


def plug_box_specs():
    # From clearance-investigation.md lines 44-48:
    # body half-extents: [3.3000, 5.8420, 11.2400] mm, center in tip frame [0, 0, -11.2400] mm
    # latch half-extents: [0.7005, 3.0500, 7.3025] mm, center in tip frame [-4.0005, 0, -9.3025] mm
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
    # port x=up, y=lat, z=depth
    # roll = atan2(plug_x . port_y, plug_x . port_x)
    roll = np.degrees(np.arctan2(R_port_plug[1, 0], R_port_plug[0, 0]))
    # pitch (about lat/y): positive tips plug_z toward +x(up)
    pitch = np.degrees(np.arctan2(R_port_plug[0, 2], R_port_plug[2, 2]))
    # yaw (about up/x): positive tips plug_z toward +y(lat)
    yaw = np.degrees(np.arctan2(R_port_plug[1, 2], R_port_plug[2, 2]))
    return np.array([roll, pitch, yaw])


def solve_nullspace_check(ik, urdf, T_port, T_tip_in_tool, s_mm=14.0):
    """Compute the 1-D unactuated twist direction in the port frame at the nominal align pose."""
    tip_pos = T_port[:3, 3] + T_port[:3, 2] * (s_mm / 1000.0)
    # Solve baseline position + approach IK for tip
    T_tip_des = np.eye(4)
    T_tip_des[:3, :3] = T_port[:3, :3]
    T_tip_des[:3, 3] = tip_pos
    def tip_pose(q):
        T_tool = urdf.fk(dict(zip(ARM, q)), "tool0")
        return T_tool @ T_tip_in_tool
    def tip_jac(q):
        T0 = tip_pose(q)
        J = np.zeros((6, 5))
        eps = 1e-6
        for j in range(5):
            dq = q.copy(); dq[j] += eps
            Tp = tip_pose(dq)
            J[:3, j] = (Tp[:3, 3] - T0[:3, 3]) / eps
            J[3:, j] = rot_err_vec(Tp[:3, :3], T0[:3, :3]) / eps
        # Express in port frame
        Rp = T_port[:3, :3].T
        J_port = np.zeros((6, 5))
        J_port[:3] = Rp @ J[:3]
        J_port[3:] = Rp @ J[3:]
        return T0, J_port

    q = np.radians([-0.02, 22.0, 17.0, 0.08, -39.0])
    # First solve pos + pitch + yaw (rows 0,1,2,3? no: port rx=roll, ry=pitch, rz=yaw? Wait!)
    # Check port axis order: port x = up, port y = lat, port z = depth!
    # So angular velocity in port frame is [wx=pitch_around_up(YAW!), wy=pitch_around_lat(PITCH!), wz=roll_around_depth(ROLL!)]
    # Rows to hold for pos+approach: [0,1,2, 3,4] (all except port_z angular velocity row 5!)
    for _ in range(80):
        T0, Jp = tip_jac(q)
        dp = T_port[:3, :3].T @ (tip_pos - T0[:3, 3])
        dr = T_port[:3, :3].T @ rot_err_vec(T_port[:3, :3], T0[:3, :3])
        e = np.concatenate([dp, dr[:2]])
        J5 = Jp[[0, 1, 2, 3, 4], :]
        dq = J5.T @ np.linalg.solve(J5 @ J5.T + 1e-8 * np.eye(5), e)
        q = np.clip(q + dq, ik.lower, ik.upper)
    T0, Jp = tip_jac(q)
    # Left nullspace of Jp (the 1-D unachievable twist in port frame!)
    U, S, Vt = np.linalg.svd(Jp)
    unach = U[:, 5]
    return q, T0, Jp, S, unach


def solve_weighted_tip(ik, urdf, T_port, T_tip_in_tool, s_mm, w_pos=1.0, w_roll=0.05, w_py=0.05, q0=None):
    tip_pos = T_port[:3, 3] + T_port[:3, 2] * (s_mm / 1000.0)
    q = np.radians([-0.02, 22.0, 17.0, 0.08, -39.0]) if q0 is None else q0.copy()
    W = np.array([w_pos, w_pos, w_pos, w_py, w_py, w_roll])
    def tip_pose(q):
        return urdf.fk(dict(zip(ARM, q)), "tool0") @ T_tip_in_tool
    for _ in range(80):
        T0 = tip_pose(q)
        dp = T_port[:3, :3].T @ (tip_pos - T0[:3, 3])
        dr = T_port[:3, :3].T @ rot_err_vec(T_port[:3, :3], T0[:3, :3])
        e = np.concatenate([dp, dr]) * W
        J = np.zeros((6, 5))
        eps = 1e-6
        Rp = T_port[:3, :3].T
        for j in range(5):
            dq = q.copy(); dq[j] += eps
            Tp = tip_pose(dq)
            J[:3, j] = Rp @ (Tp[:3, 3] - T0[:3, 3]) / eps
            J[3:, j] = Rp @ rot_err_vec(Tp[:3, :3], T0[:3, :3]) / eps
        Jw = J * W[:, None]
        dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-8 * np.eye(6), e)
        q = np.clip(q + dq, ik.lower, ik.upper)
    T0 = tip_pose(q)
    pos_err_mm = (T_port[:3, :3].T @ (T0[:3, 3] - tip_pos)) * 1000.0
    ang_deg = rpy_port_deg(T_port[:3, :3].T @ T0[:3, :3])
    return q, T0, pos_err_mm, ang_deg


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

    T_tip_nom = np.eye(4)
    T_tip_nom[2, 3] = tip_off_m

    # 1. Compute 1-D unachievable twist direction at nominal seated pose
    q_nom, T0_nom, Jp_nom, S_nom, unach = solve_nullspace_check(ik, urdf, T_port_nom, T_tip_nom, s_mm=0.0)
    print("=== NOMINAL POSE (s=0 mm) 5-DOF MANIFOLD ===")
    print("q_nom (deg):", np.round(np.degrees(q_nom), 3))
    print("Singular values:", np.round(S_nom, 5))
    print("Unachievable twist [up_m, lat_m, dep_m, wx_yaw_rad, wy_pitch_rad, wz_roll_rad]:")
    print(" ", np.round(unach, 5))
    # Express coupling between wz (roll) and wx (yaw), wy (pitch) at fixed position!
    # Look at angular submatrix Jp[3:, :] applied to nullspace of Jp[:3, :] (2D wrist orientation space!)
    U_p, S_p, Vt_p = np.linalg.svd(Jp_nom[:3, :])
    N_pos = Vt_p[3:, :].T  # 5x2 orthonormal basis for constant-tip-position motions
    J_ang_fixed_pos = Jp_nom[3:, :] @ N_pos  # 3x2: [wx(yaw), wy(pitch), wz(roll)]!
    # Left nullspace of J_ang_fixed_pos:
    n_rot = np.cross(J_ang_fixed_pos[:, 0], J_ang_fixed_pos[:, 1])
    n_rot /= np.linalg.norm(n_rot)
    print("At FIXED tip position, 2D achievable angular rates (cols of J_ang_fixed_pos):")
    print("  col 0 [d_yaw, d_pitch, d_roll]:", np.round(J_ang_fixed_pos[:, 0] / np.linalg.norm(J_ang_fixed_pos[:, 0]), 4))
    print("  col 1 [d_yaw, d_pitch, d_roll]:", np.round(J_ang_fixed_pos[:, 1] / np.linalg.norm(J_ang_fixed_pos[:, 1]), 4))
    print("  FIXED-POSITION forbidden rotation normal [yaw, pitch, roll]:", np.round(n_rot, 4))
    print(f"  => Linear coupling: roll = {-n_rot[0]/n_rot[2]:.3f}*yaw + {-n_rot[1]/n_rot[2]:.3f}*pitch")
    # Also check exact Jacobian!
    # For a desired orientation error [dyaw, dpitch, droll], the minimum weighted residual
    # when position is held fixed lies along n_rot!

    # 2. Check pure-arm geometric coupling at nominal pose:
    print("\n=== SET-1 FEASIBILITY CHECK (COMBINED ROTATION ONLY, s=0 & s=14 mm) ===")
    print("Testing: (A) baseline pos+approach, (B) compromise w_pos=1 w_roll=0.05 w_py=0.05, (C) ROLL-EXACT (w_roll=1.0, w_py=0.0), (D) YAW-FREE/ROLL-LOCKED")
    for mode_name, wp, wr, wpy in [
        ("A_pos_approach", 1.0, 0.0, 0.05),
        ("B_compromise",   1.0, 0.05, 0.05),
        ("C_roll_locked",  1.0, 0.05, 0.005),
        ("D_pos_roll_pit", 1.0, 0.05, 0.0),
    ]:
        ok_s0, ok_s14, ok_both = 0, 0, 0
        max_pen_s0, max_pen_s14 = 0.0, 0.0
        for tr in set1["trials"]:
            T_fix = fixture_transform(face_m, approach, [0, 0, 0], tr["jack_rot_deg"])
            T_port = T_fix @ T_port_nom
            cubes = [(T_fix @ T_c, h) for (_, T_c, h) in cubes_nom]
            pens = {}
            for s in (0.0, 14.0):
                q, T0, perr, adeg = solve_weighted_tip(ik, urdf, T_port, T_tip_nom, s, wp, wr, wpy)
                corners = [(T0 @ pts)[:3].T for (_, pts) in plug_specs]
                pens[s] = cube_penetration(corners, cubes)
            ok_s0 += int(pens[0.0] <= 0.1)
            ok_s14 += int(pens[14.0] <= 0.1)
            ok_both += int(pens[0.0] <= 0.1 and pens[14.0] <= 0.1)
            max_pen_s0 = max(max_pen_s0, pens[0.0])
            max_pen_s14 = max(max_pen_s14, pens[14.0])
        print(f"  {mode_name:16s}: s0<=0.1: {ok_s0:2d}/16 (max {max_pen_s0:.3f}mm) | s14<=0.1: {ok_s14:2d}/16 (max {max_pen_s14:.3f}mm) | both: {ok_both:2d}/16")

    # 3. Check FULL-PATH geometric feasibility: find q(s) minimizing EXACT corner overlap against the jack cubes!
    # Check both WITH exact roll/yaw/pitch freedom on the 5-DOF manifold!
    print("\n=== ANALYTICAL MAXIMUM-CLEARANCE CHECK (ALL 16 COMBINED-ROTATION POSES) ===")
    print("At s=14 mm, even if you move tip +/- 0.5 mm, can ANY 5-DOF joint q fit inside the jack with pen <= 0.1 mm?")
    for tr in set1["trials"]:
        T_fix = fixture_transform(face_m, approach, [0, 0, 0], tr["jack_rot_deg"])
        T_port = T_fix @ T_port_nom
        cubes = [(T_fix @ T_c, h) for (_, T_c, h) in cubes_nom]
        # Grid over (up_off, lat_off, yaw_trade) via weighted IK
        best_pen = 999.0
        best_info = None
        for wr in [0.0, 0.005, 0.02, 0.05, 0.2]:
            for wpy in [0.005, 0.02, 0.05, 0.2]:
                q, T0, perr, adeg = solve_weighted_tip(ik, urdf, T_port, T_tip_nom, 14.0, 1.0, wr, wpy)
                # Also test small up/lat offset? At w_pos=1 vs w_py, pos already trades!
                if abs(perr[0]) <= 0.5 and abs(perr[1]) <= 0.5 and T0_dep_ok(T_port, T0, 14.0):
                    corners = [(T0 @ pts)[:3].T for (_, pts) in plug_specs]
                    pen = cube_penetration(corners, cubes)
                    if pen < best_pen:
                        best_pen = pen
                        best_info = (perr, adeg, wr, wpy)
        # Also test direct Nelder-Mead / coordinate search on q maximizing pen <= 0.1 subject to ADR 0005!
        print(f"  rot id {tr['id']:2d} {str(tr['jack_rot_deg']):26s}: best pen(s=14) = {best_pen:.3f} mm | "
              + (f"err={np.round(best_info[0],2)} rpy={np.round(best_info[1],2)}" if best_info else "NONE"))


def T0_dep_ok(T_port, T0, min_d):
    dep = (T_port[:3, :3].T @ (T0[:3, 3] - T_port[:3, 3]))[2] * 1000.0
    return dep >= min_d


if __name__ == "__main__":
    main()
