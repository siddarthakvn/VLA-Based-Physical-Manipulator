#!/usr/bin/env python3
"""Offline probe: can a 5-DOF compromise pose reduce plug roll error?

Written after the position-plus-approach probe showed that roll is fixed once
tip position and approach are constrained. No Isaac Sim and no insertion score.

  python3 scripts/probe_phase7_roll_compromise_ik.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "simulation/isaac"))
from check_fk import Urdf  # noqa: E402
from ik_solver import ARM, ArmIk  # noqa: E402
from phase7_scene import fixture_transform, grasp_transform  # noqa: E402

URDF = ROOT / "simulation/isaac/output/rj45_arm.urdf"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
PRIOR = ROOT / "experiments/2026-12-20-phase7-option-b/reachability.json"
OUT = ROOT / "experiments/2026-12-20-phase7-option-b/roll_compromise.json"
ALIGN_S_MM = -6.0
RESTARTS = 24
TIP_TOL_MM = 0.5
ROLL_TOL_DEG = 1.0


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def port_axes(z):
    z = unit(z)
    x = np.array([0.0, 0.0, 1.0])
    y = unit(np.cross(z, x))
    x = unit(np.cross(y, z))
    return np.column_stack([x, y, z])


def rot_err_deg(Ra, Rb):
    rel = np.asarray(Ra, float).T @ np.asarray(Rb, float)
    c = np.clip((np.trace(rel) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


def roll_deg(R_port, R_plug):
    plug_x = R_plug[:, 0]
    return float(np.degrees(np.arctan2(np.dot(plug_x, R_port[:, 1]), np.dot(plug_x, R_port[:, 0]))))


def plug_pose(urdf, q, T_grasp, tip_off):
    T_tool = urdf.fk(dict(zip(ARM, q)), "tool0")
    T_tip_nom = np.eye(4)
    T_tip_nom[2, 3] = tip_off
    return T_tool @ T_grasp @ T_tip_nom


def solve_compromise(ik, urdf, T_des, T_grasp, tip_off, seed):
    rng = np.random.default_rng(seed)
    starts = [np.zeros(5)] + [rng.uniform(ik.lower, ik.upper) for _ in range(RESTARTS)]
    best = None
    for start in starts:
        q = start.copy()
        for _ in range(80):
            T = plug_pose(urdf, q, T_grasp, tip_off)
            pos = T_des[:3, 3] - T[:3, 3]
            # Rotation vector from current plug frame to desired plug frame.
            R_err = T_des[:3, :3] @ T[:3, :3].T
            ang = np.arccos(np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0))
            if ang < 1e-9:
                rot = np.zeros(3)
            else:
                axis = np.array([
                    R_err[2, 1] - R_err[1, 2],
                    R_err[0, 2] - R_err[2, 0],
                    R_err[1, 0] - R_err[0, 1],
                ])
                n = np.linalg.norm(axis)
                rot = np.zeros(3) if n < 1e-12 else axis / n * ang
            err = np.concatenate([pos, 0.05 * rot])
            jac = np.zeros((6, 5))
            eps = 1e-6
            for j in range(5):
                dq = q.copy()
                dq[j] += eps
                Tp = plug_pose(urdf, dq, T_grasp, tip_off)
                jac[:3, j] = (Tp[:3, 3] - T[:3, 3]) / eps
                R_step = Tp[:3, :3] @ T[:3, :3].T
                ang_s = np.arccos(np.clip((np.trace(R_step) - 1.0) / 2.0, -1.0, 1.0))
                axis_s = np.array([
                    R_step[2, 1] - R_step[1, 2],
                    R_step[0, 2] - R_step[2, 0],
                    R_step[1, 0] - R_step[0, 1],
                ])
                ns = np.linalg.norm(axis_s)
                rot_s = np.zeros(3) if ns < 1e-12 else axis_s / ns * ang_s
                jac[3:, j] = 0.05 * rot_s / eps
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), err)
            q = np.clip(q + step, ik.lower, ik.upper)
        T = plug_pose(urdf, q, T_grasp, tip_off)
        rec = {
            "q_deg": np.degrees(q).tolist(),
            "tip_err_mm": float(np.linalg.norm(T[:3, 3] - T_des[:3, 3]) * 1000.0),
            "orient_err_deg": rot_err_deg(T[:3, :3], T_des[:3, :3]),
            "roll_err_deg": abs(roll_deg(T_des[:3, :3], T[:3, :3])),
            "approach_err_deg": float(np.degrees(np.arccos(np.clip(
                np.dot(unit(T[:3, 2]), unit(T_des[:3, 2])), -1.0, 1.0
            )))),
        }
        score = rec["tip_err_mm"] + rec["roll_err_deg"]
        if best is None or score < best["tip_err_mm"] + best["roll_err_deg"]:
            best = rec
    best["tip_and_roll_ok"] = bool(best["tip_err_mm"] <= TIP_TOL_MM and best["roll_err_deg"] <= ROLL_TOL_DEG)
    return best


def main():
    if not PRIOR.is_file():
        raise SystemExit("missing prior reachability report")
    design = json.loads(DESIGN.read_text())
    set1 = json.loads(SET1.read_text())
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    ik = ArmIk(URDF)
    urdf = Urdf(URDF)
    R_nom = port_axes(approach)
    rows = []
    cases = [("none", None, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])]
    for trial in set1["trials"]:
        cases.append(("rotation", int(trial["id"]), [0.0, 0.0, 0.0], trial["jack_rot_deg"], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
    for trial in set1["trials"]:
        cases.append(("grasp", int(trial["id"]), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], trial["grasp_shift_mm"], trial["grasp_rot_deg"]))

    for factor, source, shift, rot, gshift, grot in cases:
        T_fix = fixture_transform(face, approach, shift, rot)
        port_p = face + np.asarray(shift, float) / 1000.0
        R_port = T_fix[:3, :3] @ R_nom
        T_grasp = grasp_transform(gshift, grot, tip_off)
        T_des = np.eye(4)
        T_des[:3, :3] = R_port
        T_des[:3, 3] = port_p + R_port @ np.array([0.0, 0.0, ALIGN_S_MM / 1000.0])
        best = solve_compromise(ik, urdf, T_des, T_grasp, tip_off, 20261220 + (0 if source is None else int(source)))
        rows.append({
            "factor": factor,
            "source_set1_id": source,
            "jack_rot_deg": rot,
            "grasp_rot_deg": grot,
            "compromise": best,
        })
        print(
            factor, source,
            "tip", round(best["tip_err_mm"], 3),
            "roll", round(best["roll_err_deg"], 3),
            "approach", round(best["approach_err_deg"], 3),
            "ok", best["tip_and_roll_ok"],
            flush=True,
        )

    def tally(factor):
        block = [r for r in rows if r["factor"] == factor]
        return {
            "n": len(block),
            "tip_and_roll_ok": sum(int(r["compromise"]["tip_and_roll_ok"]) for r in block),
            "max_roll_err_deg": max(r["compromise"]["roll_err_deg"] for r in block),
            "max_tip_err_mm": max(r["compromise"]["tip_err_mm"] for r in block),
        }

    out = {
        "label": "MEASUREMENT: offline 5-DOF roll-compromise IK probe. No insertion score.",
        "note": "Written after the position-plus-approach probe. Not a set-1 score. Not a robustness claim.",
        "prior": str(PRIOR.relative_to(ROOT)),
        "bounds": {
            "label": "ASSUMPTION bounds for this probe. Not ADR 0005.",
            "tip_err_mm": TIP_TOL_MM,
            "roll_err_deg": ROLL_TOL_DEG,
        },
        "summary": {"none": tally("none"), "rotation": tally("rotation"), "grasp": tally("grasp")},
        "rows": rows,
    }
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out["summary"], indent=1))


if __name__ == "__main__":
    main()
