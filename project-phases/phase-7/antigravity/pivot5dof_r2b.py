#!/usr/bin/env python3
"""pivot5dof_r2b: general 5-DOF dynamic-programming corridor planner.

Instead of holding a fixed (lat, yaw) orientation line (pivot5dof_v7 / r2),
this planner searches a smooth per-depth trajectory (lat(s), yaw(s)) across
s in [0, 14.5] mm using dynamic programming to minimize:
  1. exact 3-D port-frame cube overlap (barrier above 0.085 mm)
  2. sharp-face / latch-entry negative clearance
  3. |roll| (latch & lip vertical margin)
  4. step-to-step joint/pose jump (ensuring smooth, low-force PhysX tracking)

Zero trial-specific logic or hardcoding: the exact same algorithm runs on
every pose.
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
    port_cube_overlap_mm,
    nose_clearance_mm,
    rpy_port_deg,
)
from pivot5dof_v6 import _solve_pose_exact


def plan_corridor_r2b(ctrl: Pivot5DofController, T_port: np.ndarray, T_tip_in_tool: np.ndarray, s_vals):
    up_center_mm = 0.015  # midpoint of [-0.0827 latch-bot, +0.1163 body-top]
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = T_port[:3, :3].T
    inv_T_port[:3, 3] = -T_port[:3, :3].T @ T_port[:3, 3]

    def make_target(s_mm, up_mm, lat_mm, yaw_deg):
        T = np.eye(4)
        T[:3, :3] = T_port[:3, :3] @ _rodrigues(np.array([1.0, 0.0, 0.0]), np.radians(yaw_deg))
        T[:3, 3] = T_port[:3, 3] + T_port[:3, :3] @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        return T

    # Center yaw sweep around nominal base_roll / 2.40 at s_mid = 7.25
    q0, T0 = _solve_pose_exact(ctrl, T_port, make_target(7.25, up_center_mm, 0.0, 0.0), T_tip_in_tool, ctrl.q_default, 0.08, 0.08, 0.0, iters=25)
    base_roll = rpy_port_deg(T0[:3, :3])[0]
    yaw_star = float(np.clip(base_roll / 2.40, -1.6, 1.6))

    # Build DP nodes densely near the sharp entry lip & latch face [0.0, 2.5], then across cavity [2.5, 14.5]
    s_nodes = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0, 7.5, 10.0, 12.5, 14.5]
    lats = np.array([-0.22, -0.17, -0.12, -0.075, -0.03, 0.0, 0.03, 0.075, 0.12, 0.17, 0.22])
    yaws = np.unique(np.round(np.clip(np.concatenate([
        np.linspace(yaw_star - 0.50, yaw_star + 0.50, 9),
        np.array([0.0]),
    ]), -1.6, 1.6), 3))

    def node_cost(s_mm, ov, fc, rpy, lat_mm):
        ov_bar = 30.0 * max(0.0, ov - 0.080)
        clr_bar = 8.0 * max(0.0, 0.010 - fc) if s_mm <= 2.5 else 2.0 * max(0.0, -fc)
        return ov_bar + 2.0 * ov + clr_bar + 0.05 * abs(rpy[0]) + 0.01 * abs(lat_mm)

    layers = []
    for s_mm in s_nodes:
        layer = []
        for lm in lats:
            for yw in yaws:
                q, T_pt = _solve_pose_exact(
                    ctrl, T_port, make_target(s_mm, up_center_mm, float(lm), float(yw)),
                    T_tip_in_tool, q0, 0.10, 0.10, 0.0, iters=18
                )
                ov = port_cube_overlap_mm(T_pt, ctrl.plug_specs, ctrl.port_cubes)
                fc = nose_clearance_mm(T_pt, ctrl.plug_specs, ctrl.bounds)
                rpy = rpy_port_deg(T_pt[:3, :3])
                # Enforce ADR 0005 box margin at seated end
                if s_mm >= 14.0 and (abs(T_pt[0, 3] * 1000.0) > 0.45 or abs(T_pt[1, 3] * 1000.0) > 0.45):
                    continue
                c = node_cost(s_mm, ov, fc, rpy, float(lm))
                layer.append((c, q, float(T_pt[0, 3] * 1000.0), float(T_pt[1, 3] * 1000.0), float(rpy[2]), ov, fc, rpy))
        layers.append(layer)

    # DP over layers with smooth transition penalty on (lat, yaw)
    dp = []
    parent = []
    dp.append([x[0] for x in layers[0]])
    parent.append([-1] * len(layers[0]))
    for k in range(1, len(s_nodes)):
        prev_dp = dp[k - 1]
        prev_layer = layers[k - 1]
        cur_layer = layers[k]
        cur_dp = []
        cur_par = []
        for cur in cur_layer:
            best_val = 1e18
            best_p = 0
            c_cur, _, _, lat_c, yaw_c, _, _, _ = cur
            for j, prev in enumerate(prev_layer):
                dlat = lat_c - prev[3]
                dyaw = yaw_c - prev[4]
                trans = 1.5 * (dlat ** 2) + 0.4 * (dyaw ** 2)
                val = prev_dp[j] + c_cur + trans
                if val < best_val:
                    best_val = val
                    best_p = j
            cur_dp.append(best_val)
            cur_par.append(best_p)
        dp.append(cur_dp)
        parent.append(cur_par)

    # Backtrack optimal node sequence
    idx = int(np.argmin(dp[-1]))
    chosen = [None] * len(s_nodes)
    for k in range(len(s_nodes) - 1, -1, -1):
        chosen[k] = layers[k][idx]
        idx = parent[k][idx]

    # Interpolate smooth (up(s), lat(s), yaw(s)) across requested s_vals
    c_up = np.array([x[2] for x in chosen])
    c_lat = np.array([x[3] for x in chosen])
    c_yaw = np.array([x[4] for x in chosen])

    # Pre-entry (s < 0): hold entry (lat(0), yaw(0)) straight back along port axis
    s_arr = np.array([float(s) for s in s_vals])
    q_prev = chosen[0][1].copy()
    traj = []
    # Build sequentially from s = 0 outward in both directions for smooth IK seeding
    by_s = {}
    s_pos = sorted([s for s in s_arr if s >= 0.0])
    s_neg = sorted([s for s in s_arr if s < 0.0], reverse=True)
    for branch, q_seed0 in ((s_pos, chosen[0][1]), (s_neg, chosen[0][1])):
        qp = q_seed0.copy()
        for s in branch:
            if s <= 0.0:
                um, lm, yw = float(c_up[0]), float(c_lat[0]), float(c_yaw[0])
            else:
                um = float(np.interp(s, s_nodes, c_up))
                lm = float(np.interp(s, s_nodes, c_lat))
                yw = float(np.interp(s, s_nodes, c_yaw))
            # Remember make_target uses _rodrigues([1,0,0], +yaw_req) which gives rpy[2] = -yaw_req!
            Td = make_target(s, um, lm, -yw)
            q, T_pt = _solve_pose_exact(ctrl, T_port, Td, T_tip_in_tool, qp, 0.10, 0.10, 0.0, iters=25)
            by_s[s] = {
                "s_mm": s,
                "q": q,
                "tip_mm": T_pt[:3, 3] * 1000.0,
                "rpy_deg": rpy_port_deg(T_pt[:3, :3]),
                "overlap_mm": port_cube_overlap_mm(T_pt, ctrl.plug_specs, ctrl.port_cubes),
                "nose_clr_mm": nose_clearance_mm(T_pt, ctrl.plug_specs, ctrl.bounds),
            }
            qp = q

    traj = [by_s[float(s)] for s in s_vals]
    max_ov = max(x["overlap_mm"] for x in traj)
    fp0 = min(traj, key=lambda x: abs(x["s_mm"] - 0.0))
    return traj, {
        "best_ov": float(max_ov),
        "best_clr": float(fp0["nose_clr_mm"]),
        "entry_rpy": fp0["rpy_deg"].tolist(),
        "seat_rpy": traj[-1]["rpy_deg"].tolist(),
        "nodes_lat": [round(float(x), 3) for x in c_lat],
        "nodes_yaw": [round(float(x), 3) for x in c_yaw],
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
    print("=== zero + combined frozen set-1 (pivot5dof_r2b DP corridor) ===")
    trials = [{"id": -1, "jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
               "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0]}] + set1["trials"]
    n_ok_s1 = 0
    for tr in trials:
        T_port = fixture_transform(face, approach, tr["jack_shift_mm"], tr["jack_rot_deg"]) @ T_port_nom
        T_tip_in_tool = grasp_transform(tr["grasp_shift_mm"], tr["grasp_rot_deg"], tip_off) @ T_tip_nom
        traj, info = plan_corridor_r2b(ctrl, T_port, T_tip_in_tool, depths)
        max_ov = max(x["overlap_mm"] for x in traj)
        fp = min(traj, key=lambda x: abs(x["s_mm"] - 0.0))
        sp = traj[-1]
        ok = max_ov <= 0.1 and sp["tip_mm"][2] >= 14.0 and abs(sp["tip_mm"][0]) <= 0.5 and abs(sp["tip_mm"][1]) <= 0.5
        if tr["id"] >= 0:
            n_ok_s1 += int(ok)
        lbl = "zero" if tr["id"] < 0 else f"id{tr['id']:2d}"
        print(f"  {lbl}: max_ov={max_ov:.4f} fclr={fp['nose_clr_mm']:+.4f} "
              f"s0_rpy={np.round(fp['rpy_deg'],2).tolist()} s14_rpy={np.round(sp['rpy_deg'],2).tolist()} ok={int(ok)}")
    print(f"--> combined set-1 offline: ov<=0.1={n_ok_s1}/16 (elapsed {time.time()-t0:.1f}s)")


if __name__ == "__main__":
    main()
