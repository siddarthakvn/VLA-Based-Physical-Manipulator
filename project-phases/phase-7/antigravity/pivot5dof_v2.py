#!/usr/bin/env python3
"""Offline test of pivot5dof_v2: smooth constant-keyhole-axis 5-DOF trajectory.

Replaces per-step discontinuous re-optimization with ONE optimal seated pose
(s = 14.5 mm) followed by straight-line motion strictly along the plug's own
insertion axis (zero roll chatter, zero fast-path snapping, zero trim windup).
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
    port_cube_overlap_mm,
    nose_clearance_mm,
    rpy_port_deg,
)


def plan_keyhole_v2(ctrl: Pivot5DofController, T_port: np.ndarray, T_tip_in_tool: np.ndarray, s_vals):
    """Plan a smooth keyhole-aligned insertion trajectory along plug_z_opt.

    1. Solve optimal seated pose at s_seat = 14.5 mm (minimizing exact overlap &
       maximizing cavity margin with ADR 0005 bounds |up| <= 0.45, |lat| <= 0.45).
    2. Keep the optimal plug orientation R_opt CONSTANT and slide the plug tip
       purely along its own z-axis:
           p(s) = p_seat + (s - s_seat) / R_opt[2, 2] * R_opt[:, 2]
       (Wait: solve weighted IK holding p(s) exact and matching R_opt with the
       exact roll/yaw trade-off weights so roll stays locked within ~0.05° along
       the entire insertion!)
    """
    s_seat = 14.5
    # Optimize seat pose WITHOUT the discontinuous fast-path shortcut (force full check!)
    # Use a finer multi-ratio sweep directly targeting s = 14.5 mm!
    best = None
    q_base, T_base = ctrl.solve_weighted(
        T_port, T_tip_in_tool, [0.0, 0.0, s_seat],
        w_pos=1.0, w_yaw=0.05, w_pitch=0.05, w_roll=0.0, iters=35,
    )
    # Also check midpoint-centered straight line score (max overlap over s = [0, 7, 14.5]!)
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = T_port[:3, :3].T
    inv_T_port[:3, 3] = -T_port[:3, :3].T @ T_port[:3, 3]

    def eval_line_from_q(q_seat):
        T_s = inv_T_port @ ctrl.fk.tip_pose(q_seat, T_tip_in_tool)
        up_s, lat_s, dep_s = T_s[0, 3] * 1000.0, T_s[1, 3] * 1000.0, T_s[2, 3] * 1000.0
        if abs(up_s) > 0.45 or abs(lat_s) > 0.45 or dep_s < 14.2:
            return 999.0, 999.0, 999.0, T_s, None
        R_s = T_s[:3, :3]
        z_s = R_s[:, 2]
        # Straight line through cavity from s = 0 to s = 14.5!
        # Compute worst overlap across the whole insertion line (purely kinematic preview)
        worst_ov = 0.0
        worst_face_clr = 1e9
        for s_chk in (0.0, 2.0, 5.0, 9.0, 14.5):
            dt = (s_chk - dep_s) / max(z_s[2], 0.5)
            T_chk = np.eye(4)
            T_chk[:3, :3] = R_s
            T_chk[:3, 3] = T_s[:3, 3] + z_s * (dt / 1000.0)
            ov = port_cube_overlap_mm(T_chk, ctrl.plug_specs, ctrl.port_cubes)
            if ov > worst_ov:
                worst_ov = ov
            if s_chk == 0.0:
                worst_face_clr = nose_clearance_mm(T_chk, ctrl.plug_specs, ctrl.bounds)
        # Primary: minimize worst overlap across the entire cavity line!
        # Secondary: maximize nose clearance at s = 0!
        sc = worst_ov - 0.15 * worst_face_clr + 0.02 * (up_s * up_s + lat_s * lat_s)
        return sc, worst_ov, worst_face_clr, T_s, z_s

    def try_cand(q_c):
        nonlocal best
        sc, wov, fclr, Ts, zs = eval_line_from_q(q_c)
        if best is None or sc < best["score"]:
            best = {"q_seat": q_c.copy(), "score": sc, "line_max_ov": wov, "face_clr": fclr, "T_seat": Ts, "z_opt": zs}

    try_cand(q_base)
    # Only search off-axis if baseline doesn't already have zero line overlap & huge margin!
    if best["line_max_ov"] > 0.0 or best["face_clr"] < 0.08:
        for wr_ratio in (0.08, 0.18, 0.30, 0.45, 0.65, 0.85, 0.96):
            wy = max(0.004, 0.05 * (1.0 - 0.88 * wr_ratio))
            wr = 0.05 * wr_ratio
            q1, T1 = ctrl.solve_weighted(
                T_port, T_tip_in_tool, [0.0, 0.0, s_seat],
                w_pos=1.0, w_yaw=wy, w_pitch=0.05, w_roll=wr, q0=q_base, iters=25,
            )
            yaw1 = np.radians(rpy_port_deg(T1[:3, :3])[2])
            lat_piv = float(np.clip(7.25 * np.sin(yaw1), -0.42, 0.42))
            for mult in (0.0, 0.6, 1.0, 1.3):
                q, _ = ctrl.solve_weighted(
                    T_port, T_tip_in_tool, [0.0, lat_piv * mult, s_seat],
                    w_pos=1.0, w_yaw=wy, w_pitch=0.05, w_roll=wr, q0=q1, iters=25,
                )
                try_cand(q)
        # Small 5D joint polish directly on the FULL-LINE score!
        q = best["q_seat"].copy()
        for step_deg in (0.20, 0.07, 0.02):
            step = np.radians(step_deg)
            for _ in range(2):
                improved = False
                for j in range(5):
                    for sgn in (-1.0, 1.0):
                        cand = np.clip(q + sgn * step * np.eye(5)[j], ctrl.lo, ctrl.hi)
                        old = best["score"]
                        try_cand(cand)
                        if best["score"] < old:
                            q = cand
                            improved = True
                if not improved:
                    break

    # Now build the EXACT continuous keyhole trajectory along z_opt from s = 14.5 BACK to s = -6.0!
    T_s = best["T_seat"]
    R_opt = T_s[:3, :3]
    z_opt = R_opt[:, 2]
    p_seat = T_s[:3, 3]
    # Desired tip pose in world frame at any depth s:
    T_port_target = np.eye(4)
    T_port_target[:3, :3] = T_port[:3, :3] @ R_opt  # constant optimal plug orientation in world!

    # Solve backward from s_seat so joint continuation is strictly smooth!
    s_sorted = sorted([float(s) for s in s_vals], reverse=True)
    by_s = {}
    q_prev = best["q_seat"].copy()
    for s in s_sorted:
        dt = (s - p_seat[2] * 1000.0) / max(z_opt[2], 0.5)
        p_pt = p_seat + z_opt * (dt / 1000.0)
        p_world = T_port[:3, 3] + T_port[:3, :3] @ p_pt
        T_des_tip = T_port_target.copy()
        T_des_tip[:3, 3] = p_world
        # Track BOTH p_world tightly AND R_opt (with roll strongly prioritized to kill chatter!)
        q, T_pt = _solve_track_pose(ctrl, T_port, T_des_tip, T_tip_in_tool, q_prev)
        ov = port_cube_overlap_mm(T_pt, ctrl.plug_specs, ctrl.port_cubes)
        by_s[s] = {
            "s_mm": s,
            "q": q,
            "tip_mm": T_pt[:3, 3] * 1000.0,
            "rpy_deg": rpy_port_deg(T_pt[:3, :3]),
            "overlap_mm": ov,
            "nose_clr_mm": nose_clearance_mm(T_pt, ctrl.plug_specs, ctrl.bounds),
        }
        q_prev = q

    traj = [by_s[float(s)] for s in s_vals]
    return traj, best


def _solve_track_pose(ctrl, T_port, T_des_tip, T_tip_in_tool, q0, iters=25):
    from pivot5dof import rot_err_vec
    Rp = T_port[:3, :3].T
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = Rp
    inv_T_port[:3, 3] = -Rp @ T_port[:3, 3]
    W = np.array([1.0, 1.0, 1.0, 0.04, 0.05, 0.03], float)
    q = np.clip(q0.copy(), ctrl.lo, ctrl.hi)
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
        ok_all = 0
        print(f"\n=== {blk} (keyhole v2) ===")
        for tr in trials:
            js = tr["jack_shift_mm"] if blk in ("translation_only", "full_set1") else [0, 0, 0]
            jr = tr["jack_rot_deg"] if blk in ("rotation_only", "full_set1") else [0, 0, 0]
            gs = tr["grasp_shift_mm"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            gr = tr["grasp_rot_deg"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            T_port = fixture_transform(face, approach, js, jr) @ T_port_nom
            T_tip_in_tool = grasp_transform(gs, gr, tip_off) @ T_tip_nom
            traj, best = plan_keyhole_v2(ctrl, T_port, T_tip_in_tool, depths)
            max_ov = max(x["overlap_mm"] for x in traj)
            rolls = [x["rpy_deg"][0] for x in traj]
            roll_span = max(rolls) - min(rolls)
            seat = traj[-1]
            face_pt = min(traj, key=lambda x: abs(x["s_mm"] - 0.0))
            ok = max_ov <= 0.1 and abs(seat["tip_mm"][0]) <= 0.5 and abs(seat["tip_mm"][1]) <= 0.5 and seat["tip_mm"][2] >= 14.0
            ok_all += int(ok)
            print(f"  id {tr['id']:2d}: max_ov={max_ov:.3f}mm rspan={roll_span:.3f}deg | fclr={face_pt['nose_clr_mm']:+.3f}mm "
                  f"| seat_tip={np.round(seat['tip_mm'],2)} seat_rpy={np.round(seat['rpy_deg'],2)} | ok={int(ok)}")
        print(f"  --> {blk}: path_ok = {ok_all}/{len(trials)}")
    print(f"Done in {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
