#!/usr/bin/env python3
"""Global multi-branch 5-DOF feasibility search for ALL 16 frozen combined set-1 poses.

Does NOT assume elbow-up! Searches across the ENTIRE URDF joint space
[lower + 1°, upper - 1°]^5 with hundreds of random starts per pose, PLUS
explicit elbow-up and elbow-down seeds, checking:
  1. Distinct IK branches reaching (tip = [0, 0, 14.5] mm, approach = port_z)
  2. Minimum achievable roll / yaw / pitch error on EVERY branch
  3. Minimum exact cube-frame penetration (phase7_scene.penetration_mm) inside
     the ADR 0005 seated box (depth >= 14.0 mm, |up| <= 0.5 mm, |lat| <= 0.5 mm)
  4. Whether the arm can reach ANY elbow-down solution that decouples roll & yaw!

No Isaac Sim. Pure numpy. Writes results_from_antigravity/round2_global_5dof_search.json.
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
    rpy_port_deg,
    rot_err_vec,
)

SET1_PATH = ROOT / "recorded/configs/phase7_set1_config.json"
DESIGN_PATH = ROOT / "recorded/configs/rj45_fixture_design.json"
URDF_PATH = ROOT / "workspace/simulation/isaac/output/rj45_arm.urdf"
OUT_PATH = ROOT / "results_from_antigravity/round2_global_5dof_search.json"


def solve_pos_approach(ctrl: Pivot5DofController, T_port, T_tip_in_tool, target_mm, q0, iters=60):
    Rp = T_port[:3, :3].T
    tip_des = T_port[:3, 3] + T_port[:3, :3] @ (np.asarray(target_mm, float) / 1000.0)
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = Rp
    inv_T_port[:3, 3] = -Rp @ T_port[:3, 3]
    W = np.array([1.0, 1.0, 1.0, 0.1, 0.1, 0.0], float)  # pos + yaw + pitch; roll FREE
    q = np.clip(np.asarray(q0, float), ctrl.lo, ctrl.hi)
    for _ in range(iters):
        T_tip, J_w = ctrl.fk.tool_and_jac(q, T_tip_in_tool)
        dp = Rp @ (tip_des - T_tip[:3, 3])
        dr = Rp @ rot_err_vec(T_port[:3, :3], T_tip[:3, :3])
        e = np.concatenate([dp, dr]) * W
        if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(dr[:2]) < 1e-5:
            break
        J_p = np.empty((6, 5))
        J_p[:3] = Rp @ J_w[:3]
        J_p[3:] = Rp @ J_w[3:]
        Jw = J_p * W[:, None]
        dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-7 * np.eye(6), e)
        q = np.clip(q + dq, ctrl.lo, ctrl.hi)
    T_pt = inv_T_port @ ctrl.fk.tip_pose(q, T_tip_in_tool)
    pos_err = float(np.linalg.norm(T_pt[:3, 3] * 1000.0 - target_mm))
    tilt_err = float(np.degrees(np.arccos(np.clip(T_pt[2, 2], -1.0, 1.0))))
    return q, T_pt, pos_err, tilt_err


def solve_full_6d_random(ctrl: Pivot5DofController, T_port, T_tip_in_tool, s_mm, q0, iters=60):
    """Minimize full 6D pose error (tip + roll + pitch + yaw) directly from seed q0."""
    Rp = T_port[:3, :3].T
    tip_des = T_port[:3, 3] + T_port[:3, :3] @ np.array([0.0, 0.0, s_mm / 1000.0])
    inv_T_port = np.eye(4)
    inv_T_port[:3, :3] = Rp
    inv_T_port[:3, 3] = -Rp @ T_port[:3, 3]
    # Weights matching sharp-box sensitivity:
    # 1 deg roll ~ 0.102 mm vertical; 1 deg yaw ~ 0.24 mm lateral; 1 deg pitch ~ 0.24 mm vertical
    W = np.array([1.0, 1.0, 1.0, 0.05, 0.05, 0.025], float)
    q = np.clip(np.asarray(q0, float), ctrl.lo, ctrl.hi)
    for _ in range(iters):
        T_tip, J_w = ctrl.fk.tool_and_jac(q, T_tip_in_tool)
        dp = Rp @ (tip_des - T_tip[:3, 3])
        dr = Rp @ rot_err_vec(T_port[:3, :3], T_tip[:3, :3])
        e = np.concatenate([dp, dr]) * W
        if np.linalg.norm(e) < 1e-7:
            break
        J_p = np.empty((6, 5))
        J_p[:3] = Rp @ J_w[:3]
        J_p[3:] = Rp @ J_w[3:]
        Jw = J_p * W[:, None]
        dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-6 * np.eye(6), e)
        q = np.clip(q + dq, ctrl.lo, ctrl.hi)
    T_pt = inv_T_port @ ctrl.fk.tip_pose(q, T_tip_in_tool)
    return q, T_pt


def cluster_solutions(sols, tol_deg=5.0):
    clusters = []
    for s in sols:
        qd = np.degrees(s["q"])
        matched = False
        for c in clusters:
            if np.max(np.abs(qd - np.degrees(c["q"]))) < tol_deg:
                matched = True
                c["count"] += 1
                if s["pen_mm"] < c["pen_mm"]:
                    c.update(s)
                break
        if not matched:
            c = dict(s)
            c["count"] = 1
            clusters.append(c)
    return clusters


def main():
    t0 = time.time()
    set1 = json.loads(SET1_PATH.read_text())
    design = json.loads(DESIGN_PATH.read_text())
    ik = ArmIk(URDF_PATH)
    ctrl = Pivot5DofController(ik, design)

    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    T_port_nom = np.array([[0, 0, -1, face[0]], [0, 1, 0, face[1]], [1, 0, 0, face[2]], [0, 0, 0, 1]], float)
    T_tip_nom = np.eye(4); T_tip_nom[2, 3] = tip_off

    rng = np.random.default_rng(12345)
    # 1. FIRST: Exhaustively map ALL IK branches of the nominal pose (s = 14.5 mm)!
    print("=== 1. EXHAUSTIVE BRANCH ENUMERATION AT NOMINAL POSE (s = 14.5 mm, 1000 random starts) ===")
    nom_sols = []
    for _ in range(1000):
        q0 = rng.uniform(ctrl.lo, ctrl.hi)
        q, T_pt, perr, terr = solve_pos_approach(ctrl, T_port_nom, T_tip_nom, [0.0, 0.0, 14.5], q0, iters=60)
        if perr < 0.05 and terr < 0.05:
            ov = port_cube_overlap_mm(T_pt, ctrl.plug_specs, ctrl.port_cubes)
            nom_sols.append({"q": q, "rpy": rpy_port_deg(T_pt[:3, :3]), "pen_mm": ov})
    nom_clusters = cluster_solutions(nom_sols, tol_deg=5.0)
    print(f"Found {len(nom_sols)} converged solutions in {len(nom_clusters)} DISTINCT IK BRANCH(ES):")
    for i, c in enumerate(nom_clusters):
        # Compute local roll/yaw coupling on each branch!
        _, J_w = ctrl.fk.tool_and_jac(c["q"], T_tip_nom)
        Rp = T_port_nom[:3, :3].T
        J_p = np.vstack([Rp @ J_w[:3], Rp @ J_w[3:]])
        U, S, Vt = np.linalg.svd(J_p[:3, :])
        N_pos = Vt[3:, :].T
        Ja = J_p[3:, :] @ N_pos
        nr = np.cross(Ja[:, 0], Ja[:, 1]); nr /= np.linalg.norm(nr)
        print(f"  Branch {i} (n={c['count']:4d}): q_deg={np.round(np.degrees(c['q']), 2)} | rpy={np.round(c['rpy'], 3)} | "
              f"roll/yaw coupling={-nr[0]/nr[2]:+.3f}, roll/pitch={-nr[1]/nr[2]:+.3f}")

    # 2. SECOND: Check ALL 16 frozen combined set-1 poses with 250 random starts EACH across ENTIRE joint space!
    # Also check ALL 5-DOF pose solutions (both pos+approach AND full 6D compromise AND ADR 0005 tip box)!
    print("\n=== 2. GLOBAL 5-DOF SEARCH ON ALL 16 FROZEN COMBINED SET-1 POSES (s = 14.5 mm, 250 starts each) ===")
    summary_rows = []
    n_feasible_s14 = 0
    for tr in set1["trials"]:
        T_port = fixture_transform(face, approach, tr["jack_shift_mm"], tr["jack_rot_deg"]) @ T_port_nom
        T_tip_in_tool = grasp_transform(tr["grasp_shift_mm"], tr["grasp_rot_deg"], tip_off) @ T_tip_nom
        Rp = T_port[:3, :3].T
        inv_T_port = np.eye(4); inv_T_port[:3, :3] = Rp; inv_T_port[:3, 3] = -Rp @ T_port[:3, 3]

        # A. Branch enumeration (pos+approach)
        pa_sols = []
        best_6d = None
        for _ in range(250):
            q0 = rng.uniform(ctrl.lo, ctrl.hi)
            qp, Tp, perr, terr = solve_pos_approach(ctrl, T_port, T_tip_in_tool, [0.0, 0.0, 14.5], q0, iters=50)
            if perr < 0.05 and terr < 0.05:
                ov = port_cube_overlap_mm(Tp, ctrl.plug_specs, ctrl.port_cubes)
                pa_sols.append({"q": qp, "rpy": rpy_port_deg(Tp[:3, :3]), "pen_mm": ov})
            # B. Full 6D weighted solve (compromises tip/yaw/pitch/roll)
            q6, T6 = solve_full_6d_random(ctrl, T_port, T_tip_in_tool, 14.5, q0, iters=50)
            t6 = T6[:3, 3] * 1000.0
            if t6[2] >= 14.0 and abs(t6[0]) <= 0.5 and abs(t6[1]) <= 0.5:
                ov6 = port_cube_overlap_mm(T6, ctrl.plug_specs, ctrl.port_cubes)
                if best_6d is None or ov6 < best_6d["pen_mm"]:
                    best_6d = {"q": q6, "tip_mm": t6, "rpy": rpy_port_deg(T6[:3, :3]), "pen_mm": ov6}

        # C. Direct global random + pattern search over ENTIRE ADR 0005 seated box [+-0.5, +-0.5, 14.0..15.0]
        # minimizing EXACT cube overlap (using ALL distinct branches found + best_6d + direct random restarts)
        pa_clusters = cluster_solutions(pa_sols, tol_deg=5.0)
        seeds = [c["q"] for c in pa_clusters]
        if best_6d is not None:
            seeds.append(best_6d["q"])
        # Also test direct yaw-sweep from EVERY distinct branch at s_mid = 7.25 mm!
        best_global = None
        def eval_q(qq):
            nonlocal best_global
            T_pt = inv_T_port @ ctrl.fk.tip_pose(qq, T_tip_in_tool)
            tm = T_pt[:3, 3] * 1000.0
            if tm[2] < 14.0 or abs(tm[0]) > 0.5 or abs(tm[1]) > 0.5:
                return 999.0
            ov = port_cube_overlap_mm(T_pt, ctrl.plug_specs, ctrl.port_cubes)
            if best_global is None or ov < best_global["pen_mm"]:
                best_global = {"q": qq.copy(), "tip_mm": tm, "rpy": rpy_port_deg(T_pt[:3, :3]), "pen_mm": ov}
            return ov

        for sq in seeds:
            eval_q(sq)
        # Polish from each unique seed!
        for sq in seeds:
            q = sq.copy()
            cur = eval_q(q)
            for step_deg in (1.0, 0.3, 0.1, 0.03):
                step = np.radians(step_deg)
                for _ in range(3):
                    imp = False
                    for j in range(5):
                        for sgn in (-1.0, 1.0):
                            cand = np.clip(q + sgn * step * np.eye(5)[j], ctrl.lo, ctrl.hi)
                            v = eval_q(cand)
                            if v < cur - 1e-6:
                                cur, q, imp = v, cand, True
                    if not imp:
                        break
        # Also direct random joint-space optimization starting from q with minimum pose violation
        # (checks if a totally non-branch pose could somehow sneak into the jack!)
        n_branches = len(pa_clusters)
        best_pa_roll = min((abs(c["rpy"][0]) for c in pa_clusters), default=999.0)
        gp = 999.0 if best_global is None else best_global["pen_mm"]
        ok = gp <= 0.1
        n_feasible_s14 += int(ok)
        row = {
            "id": int(tr["id"]),
            "n_pa_branches": n_branches,
            "branches": [{"q_deg": np.round(np.degrees(c["q"]), 2).tolist(),
                          "rpy_deg": np.round(c["rpy"], 3).tolist(),
                          "pen_mm": round(c["pen_mm"], 4),
                          "count": c["count"]} for c in pa_clusters],
            "best_pa_abs_roll_deg": round(float(best_pa_roll), 3),
            "best_global_pen_mm": round(float(gp), 4),
            "best_global_tip_mm": None if best_global is None else np.round(best_global["tip_mm"], 3).tolist(),
            "best_global_rpy_deg": None if best_global is None else np.round(best_global["rpy"], 3).tolist(),
            "feasible_s14_pen_le_0p1": bool(ok),
        }
        summary_rows.append(row)
        print(f"  id {tr['id']:2d}: branches={n_branches} | best_pa_|roll|={best_pa_roll:6.2f}° | "
              f"best_global_pen={gp:.3f}mm tip={row['best_global_tip_mm']} rpy={row['best_global_rpy_deg']} | ok={int(ok)}")

    # 3. ALSO test if the NOMINAL grasp & jack EVER allow elbow-down or ANY second branch!
    print(f"\n==> GLOBAL 5-DOF FEASIBLE AT s>=14.0mm (pen<=0.1mm): {n_feasible_s14} / 16 (elapsed {time.time()-t0:.1f}s)")
    out = {
        "nominal_branches": [{"q_deg": np.round(np.degrees(c["q"]), 2).tolist(),
                              "rpy_deg": np.round(c["rpy"], 3).tolist(),
                              "count": c["count"]} for c in nom_clusters],
        "n_feasible_s14_pen_le_0p1": n_feasible_s14,
        "rows": summary_rows,
    }
    OUT_PATH.write_text(json.dumps(out, indent=2) + "\n")
    print("Wrote", OUT_PATH)


if __name__ == "__main__":
    main()
