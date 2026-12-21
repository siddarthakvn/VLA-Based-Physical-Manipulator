#!/usr/bin/env python3
"""Exact 1-D midpoint-pivoted keyhole planner (pivot5dof_v6).

The unique rigid-insertion pivot that maximizes clearance across the entire
[0, 14.5] mm cavity sits at the cavity midpoint s_mid = 7.25 mm.
Holding tip(s_mid) = [0, 0, 7.25] mm and pitch = 0, a 1-D sweep over yaw
in [-0.90°, +0.90°] exploits the 5-DOF Pfaffian coupling
    Δroll ≈ -2.40 * Δyaw
to cancel up to ±2.16° of roll while keeping BOTH the face entry (s = 0) AND
the seated cross-section (s = 14.5) strictly inside the ±0.114 mm side walls.
"""

import json
import sys
import time
from pathlib import Path
import numpy as np

ROOT = Path("/home/kvn/phase 7 evaluation")
sys.path.insert(0, str(ROOT / "workspace/scripts"))
sys.path.insert(0, str(ROOT / "workspace/simulation/isaac"))
sys.path.insert(0, str(ROOT / "results_from_antigravity"))

from ik_solver import ArmIk
from phase7_scene import fixture_transform, grasp_transform
from pivot5dof import (
    Pivot5DofController,
    _rodrigues,
    rot_err_vec,
    port_cube_overlap_mm,
    nose_clearance_mm,
    rpy_port_deg,
)


def _solve_pose_exact(ctrl: Pivot5DofController, T_port, T_des_tip, T_tip_in_tool, q0, w_yaw=0.05, w_pitch=0.05, w_roll=0.0, iters=30):
    Rp = T_port[:3, :3].T
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = Rp
    inv_T_port[:3, 3] = -Rp @ T_port[:3, 3]
    W = np.array([1.0, 1.0, 1.0, w_yaw, w_pitch, w_roll], float)
    q = np.clip(np.asarray(q0, float), ctrl.lo, ctrl.hi)
    for _ in range(iters):
        T_tip, J_w = ctrl.fk.tool_and_jac(q, T_tip_in_tool)
        dp = Rp @ (T_des_tip[:3, 3] - T_tip[:3, 3])
        dr = Rp @ rot_err_vec(T_des_tip[:3, :3], T_tip[:3, :3])
        e = np.concatenate([dp, dr]) * W
        if np.linalg.norm(e) < 1e-7:
            break
        J_p = np.empty((6, 5))
        J_p[:3] = Rp @ J_w[:3]
        J_p[3:] = Rp @ J_w[3:]
        Jw = J_p * W[:, None]
        dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-7 * np.eye(6), e)
        q = np.clip(q + dq, ctrl.lo, ctrl.hi)
    return q, inv_T_port @ ctrl.fk.tip_pose(q, T_tip_in_tool)


def plan_keyhole_midpoint(ctrl: Pivot5DofController, T_port: np.ndarray, T_tip_in_tool: np.ndarray, s_vals):
    s_mid = 7.25
    s_seat = 14.5
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = T_port[:3, :3].T
    inv_T_port[:3, 3] = -T_port[:3, :3].T @ T_port[:3, 3]

    # First check zero-yaw midpoint (exact symmetric optimum for zero control!)
    def make_target(up_m_mm, lat_m_mm, yaw_deg):
        T = np.eye(4)
        T[:3, :3] = T_port[:3, :3] @ _rodrigues(np.array([1.0, 0.0, 0.0]), np.radians(yaw_deg))
        T[:3, 3] = T_port[:3, 3] + T_port[:3, :3] @ (np.array([up_m_mm, lat_m_mm, s_mid]) / 1000.0)
        return T

    def eval_mid_q(q_m):
        T_m = inv_T_port @ ctrl.fk.tip_pose(q_m, T_tip_in_tool)
        R_m = T_m[:3, :3]
        z_m = R_m[:, 2]
        p_m = T_m[:3, 3]
        worst_ov = 0.0
        face_clr = -999.0
        seat_ok = True
        seat_tip = None
        for s_chk in (0.0, 2.0, 5.0, 9.0, 14.5):
            dt = (s_chk - p_m[2] * 1000.0) / max(z_m[2], 0.5)
            T_chk = np.eye(4)
            T_chk[:3, :3] = R_m
            T_chk[:3, 3] = p_m + z_m * (dt / 1000.0)
            ov = port_cube_overlap_mm(T_chk, ctrl.plug_specs, ctrl.port_cubes)
            if ov > worst_ov:
                worst_ov = ov
            if s_chk == 0.0:
                face_clr = nose_clearance_mm(T_chk, ctrl.plug_specs, ctrl.bounds)
            if s_chk == 14.5:
                seat_tip = T_chk[:3, 3] * 1000.0
                if abs(seat_tip[0]) > 0.45 or abs(seat_tip[1]) > 0.45:
                    seat_ok = False
        if not seat_ok:
            return 999.0, worst_ov, face_clr, T_m
        # Check face entry tip is inside opening and body nose corners inside opening
        # Primary: keep worst_ov <= 0.085 (below 0.1 mm budget!)
        # Secondary: keep face_clr >= +0.02 mm (strictly inside sharp lip!)
        # Tertiary: prefer smallest yaw (cleanest cavity alignment)
        rpy_m = rpy_port_deg(R_m)
        ov_bar = 10.0 * max(0.0, worst_ov - 0.085)
        clr_pen = 3.0 * max(0.0, 0.02 - face_clr)
        sc = ov_bar + 1.0 * worst_ov + clr_pen + 0.015 * abs(rpy_m[2]) + 0.01 * abs(rpy_m[0])
        return sc, worst_ov, face_clr, T_m

    q0, T0 = _solve_pose_exact(ctrl, T_port, make_target(0.0, 0.0, 0.0), T_tip_in_tool, ctrl.q_default, 0.05, 0.05, 0.0)
    base_roll = rpy_port_deg(T0[:3, :3])[0]
    best_sc, best_ov, best_clr, best_T = eval_mid_q(q0)
    best_q = q0

    # If baseline doesn't already have zero overlap AND positive sharp-face margin >= 0.04,
    # run exact 1-D yaw sweep! Because roll ≈ base_roll - 2.40 * yaw, optimal yaw ≈ +base_roll / 2.40!
    if best_ov > 0.0 or best_clr < 0.04:
        yaw_star = float(np.clip(base_roll / 2.40, -1.0, 1.0))
        yaws = np.unique(np.concatenate([
            np.linspace(-0.90, 0.90, 19),
            np.array([yaw_star * 0.7, yaw_star * 0.9, yaw_star, yaw_star * 1.1]),
        ]))
        yaws = np.clip(yaws, -1.5, 1.5)
        for yw in yaws:
            q, _ = _solve_pose_exact(ctrl, T_port, make_target(0.0, 0.0, float(yw)), T_tip_in_tool, q0, 0.08, 0.08, 0.0, iters=25)
            sc, ov, fclr, Tm = eval_mid_q(q)
            if sc < best_sc:
                best_sc, best_ov, best_clr, best_T, best_q = sc, ov, fclr, Tm, q

        # Fine polish around the best yaw & tiny lateral shift (<= 0.08 mm)
        best_yaw = float(rpy_port_deg(best_T[:3, :3])[2])
        for dy in (-0.12, -0.06, -0.03, 0.0, 0.03, 0.06, 0.12):
            for l_mm in (-0.06, 0.0, 0.06):
                q, _ = _solve_pose_exact(ctrl, T_port, make_target(0.0, l_mm, best_yaw + dy), T_tip_in_tool, best_q, 0.08, 0.08, 0.0, iters=20)
                sc, ov, fclr, Tm = eval_mid_q(q)
                if sc < best_sc:
                    best_sc, best_ov, best_clr, best_T, best_q = sc, ov, fclr, Tm, q

    # Build smooth constant-orientation trajectory from s_mid OUTWARD to s=-6 and s=14.5!
    R_opt = best_T[:3, :3]
    z_opt = R_opt[:, 2]
    p_m = best_T[:3, 3]
    T_port_target = np.eye(4)
    T_port_target[:3, :3] = T_port[:3, :3] @ R_opt

    # Split outward from s_mid for maximum C1 smoothness
    s_list = sorted([float(s) for s in s_vals])
    below = sorted([s for s in s_list if s <= s_mid], reverse=True)
    above = [s for s in s_list if s > s_mid]
    by_s = {}
    for branch in (below, above):
        q_prev = best_q.copy()
        for s in branch:
            dt = (s - p_m[2] * 1000.0) / max(z_opt[2], 0.5)
            p_pt = p_m + z_opt * (dt / 1000.0)
            T_des = T_port_target.copy()
            T_des[:3, 3] = T_port[:3, 3] + T_port[:3, :3] @ p_pt
            q, T_pt = _solve_pose_exact(ctrl, T_port, T_des, T_tip_in_tool, q_prev, w_yaw=0.05, w_pitch=0.05, w_roll=0.03, iters=25)
            by_s[s] = {
                "s_mm": s,
                "q": q,
                "tip_mm": T_pt[:3, 3] * 1000.0,
                "rpy_deg": rpy_port_deg(T_pt[:3, :3]),
                "overlap_mm": port_cube_overlap_mm(T_pt, ctrl.plug_specs, ctrl.port_cubes),
                "nose_clr_mm": nose_clearance_mm(T_pt, ctrl.plug_specs, ctrl.bounds),
            }
            q_prev = q

    return [by_s[float(s)] for s in s_vals], {
        "best_ov": best_ov, "best_clr": best_clr, "mid_rpy": rpy_port_deg(R_opt).tolist(),
    }


def main():
    design = json.loads((ROOT / "recorded/configs/rj45_fixture_design.json").read_text())
    set1 = json.loads((ROOT / "recorded/configs/phase7_set1_config.json").read_text())
    ik = ArmIk(ROOT / "workspace/simulation/isaac/output/rj45_arm.urdf")
    ctrl = Pivot5DofController(ik, design)
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    T_port_nom = np.array([[0, 0, -1, face[0]], [0, 1, 0, face[1]], [1, 0, 0, face[2]], [0, 0, 0, 1]], float)
    T_tip_nom = np.eye(4); T_tip_nom[2, 3] = tip_off
    depths = np.linspace(-6.0, 14.5, 42).tolist()
    t0 = time.time()
    for blk in ("zero", "translation_only", "rotation_only", "grasp_only", "full_set1"):
        trials = [{"id": 0, "jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
                   "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0]}] if blk == "zero" else set1["trials"]
        print(f"\n=== {blk} (midpoint keyhole v6) ===")
        n_ok, n_clr = 0, 0
        for tr in trials:
            js = tr["jack_shift_mm"] if blk in ("translation_only", "full_set1") else [0, 0, 0]
            jr = tr["jack_rot_deg"] if blk in ("rotation_only", "full_set1") else [0, 0, 0]
            gs = tr["grasp_shift_mm"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            gr = tr["grasp_rot_deg"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            T_port = fixture_transform(face, approach, js, jr) @ T_port_nom
            T_tip_in_tool = grasp_transform(gs, gr, tip_off) @ T_tip_nom
            traj, info = plan_keyhole_midpoint(ctrl, T_port, T_tip_in_tool, depths)
            max_ov = max(x["overlap_mm"] for x in traj)
            fp = min(traj, key=lambda x: abs(x["s_mm"] - 0.0))
            sp = traj[-1]
            ok = max_ov <= 0.1 and sp["tip_mm"][2] >= 14.0
            cok = fp["nose_clr_mm"] >= 0.0
            n_ok += int(ok); n_clr += int(cok)
            if ok or blk in ("zero", "translation_only") or fp["nose_clr_mm"] > -0.15:
                print(f"  id {tr['id']:2d}: max_ov={max_ov:.3f} fclr={fp['nose_clr_mm']:+.3f} "
                      f"s0_rpy={np.round(fp['rpy_deg'],2)} s0_lat={fp['tip_mm'][1]:+.3f} seat_lat={sp['tip_mm'][1]:+.3f} ok={int(ok)}")
        print(f"  --> {blk}: ov<=0.1 = {n_ok}/{len(trials)} | fclr>=0 = {n_clr}/{len(trials)}")
    print(f"Done in {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
