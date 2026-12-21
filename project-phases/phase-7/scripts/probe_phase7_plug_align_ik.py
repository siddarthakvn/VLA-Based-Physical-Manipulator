#!/usr/bin/env python3
"""Offline IK probe: can the plug be aligned to the frozen set-1 port frames?

No Isaac Sim and no insertion score. The current aim uses the tool tip and the
port approach. This probe also asks whether a plug-frame aim can recover roll.

  python3 scripts/probe_phase7_plug_align_ik.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "simulation/isaac"))
from check_fk import Urdf  # noqa: E402
from ik_solver import ArmIk  # noqa: E402
from phase7_scene import fixture_transform, grasp_transform  # noqa: E402

URDF = ROOT / "simulation/isaac/output/rj45_arm.urdf"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
OUT = ROOT / "experiments/2026-12-20-phase7-option-b/reachability.json"
ALIGN_S_MM = -6.0
TIP_TOL_MM = 0.2
APPROACH_TOL_DEG = 0.5
ROLL_TOL_DEG = 1.0
RESTARTS = 40


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def port_axes(z):
    z = unit(z)
    x = np.array([0.0, 0.0, 1.0])
    y = np.cross(z, x)
    y = unit(y)
    x = unit(np.cross(y, z))
    return np.column_stack([x, y, z])


def roll_deg(R_port, R_plug):
    plug_x = R_plug[:, 0]
    return float(np.degrees(np.arctan2(np.dot(plug_x, R_port[:, 1]), np.dot(plug_x, R_port[:, 0]))))


def angle_deg(a, b):
    a = unit(a)
    b = unit(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def plug_pose(urdf, q, T_grasp, tip_off):
    T_tool = urdf.fk(dict(zip(["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"], q)), "tool0")
    T_tip_nom = np.eye(4)
    T_tip_nom[2, 3] = tip_off
    return T_tool @ T_grasp @ T_tip_nom


def solve_current(ik, urdf, tip_m, z, T_grasp, tip_off, q0=None):
    tool = tip_m - tip_off * z
    sol = ik.solve(tool, z, q0=q0, restarts=6)
    if sol is None:
        return None
    T_plug = plug_pose(urdf, sol["q"], T_grasp, tip_off)
    return sol["q"], T_plug


def search_plug_aim(ik, urdf, T_plug_des, T_grasp, tip_off, seed):
    T_tip_nom = np.eye(4)
    T_tip_nom[2, 3] = tip_off
    T_tool_des = T_plug_des @ np.linalg.inv(T_grasp @ T_tip_nom)
    tool = T_tool_des[:3, 3]
    z = T_tool_des[:3, 2]
    rng = np.random.default_rng(seed)
    starts = [np.zeros(5)]
    starts += [rng.uniform(ik.lower, ik.upper) for _ in range(RESTARTS)]
    best = None
    n_ok = 0
    rolls = []
    for start in starts:
        q, ok, _ = ik.solve_from(start.copy(), tool, z)
        if not ok:
            continue
        n_ok += 1
        T_plug = plug_pose(urdf, q, T_grasp, tip_off)
        tip_err = float(np.linalg.norm(T_plug[:3, 3] - T_plug_des[:3, 3]) * 1000.0)
        approach_err = angle_deg(T_plug[:3, 2], T_plug_des[:3, 2])
        roll_err = abs(roll_deg(T_plug_des[:3, :3], T_plug[:3, :3]))
        rolls.append(roll_err)
        rec = {
            "q_deg": np.degrees(q).tolist(),
            "tip_err_mm": tip_err,
            "approach_err_deg": approach_err,
            "roll_err_deg": roll_err,
        }
        if best is None or roll_err < best["roll_err_deg"]:
            best = rec
    return {
        "n_starts": len(starts),
        "n_solved": n_ok,
        "best": best,
        "roll_err_min_deg": None if not rolls else float(min(rolls)),
        "roll_err_max_deg": None if not rolls else float(max(rolls)),
        "reachable": bool(
            best is not None
            and best["tip_err_mm"] <= TIP_TOL_MM
            and best["approach_err_deg"] <= APPROACH_TOL_DEG
            and best["roll_err_deg"] <= ROLL_TOL_DEG
        ),
    }


def desired_plug(port_p, R_port):
    T = np.eye(4)
    T[:3, :3] = R_port
    T[:3, 3] = port_p + R_port @ np.array([0.0, 0.0, ALIGN_S_MM / 1000.0])
    return T


def main():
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
        cases.append((
            "rotation", int(trial["id"]), [0.0, 0.0, 0.0], trial["jack_rot_deg"],
            [0.0, 0.0, 0.0], [0.0, 0.0, 0.0],
        ))
    for trial in set1["trials"]:
        cases.append((
            "grasp", int(trial["id"]), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0],
            trial["grasp_shift_mm"], trial["grasp_rot_deg"],
        ))

    for factor, source, shift, rot, gshift, grot in cases:
        T_fix = fixture_transform(face, approach, shift, rot)
        port_p = T_fix[:3, :3] @ face + T_fix[:3, 3]
        # fixture_transform maps the authored face point; with identity authored fixture
        # the live port origin is face + shift when rotation is about the face.
        port_p = face + np.asarray(shift, float) / 1000.0
        R_port = T_fix[:3, :3] @ R_nom
        T_grasp = grasp_transform(gshift, grot, tip_off)
        T_des = desired_plug(port_p, R_port)
        current = solve_current(ik, urdf, T_des[:3, 3], R_port[:, 2], T_grasp, tip_off)
        current_rec = None
        if current is not None:
            _, T_plug = current
            current_rec = {
                "tip_err_mm": float(np.linalg.norm(T_plug[:3, 3] - T_des[:3, 3]) * 1000.0),
                "approach_err_deg": angle_deg(T_plug[:3, 2], R_port[:, 2]),
                "roll_err_deg": abs(roll_deg(R_port, T_plug[:3, :3])),
            }
        search = search_plug_aim(ik, urdf, T_des, T_grasp, tip_off, seed=20261220 + (0 if source is None else source))
        rows.append({
            "factor": factor,
            "source_set1_id": source,
            "jack_shift_mm": shift,
            "jack_rot_deg": rot,
            "grasp_shift_mm": gshift,
            "grasp_rot_deg": grot,
            "current_tool_aim": current_rec,
            "plug_frame_search": search,
        })
        print(
            factor, source,
            "current_roll", None if current_rec is None else round(current_rec["roll_err_deg"], 3),
            "search_roll", None if search["best"] is None else round(search["best"]["roll_err_deg"], 3),
            "reachable", search["reachable"],
            flush=True,
        )

    def tally(factor):
        block = [r for r in rows if r["factor"] == factor]
        return {
            "n": len(block),
            "current_solved": sum(r["current_tool_aim"] is not None for r in block),
            "plug_reachable": sum(int(r["plug_frame_search"]["reachable"]) for r in block),
        }

    out = {
        "label": "MEASUREMENT: offline plug-alignment IK probe. No insertion score.",
        "note": "Not a Phase 7 set-1 score. Not a robustness claim. joint_6 is not used.",
        "urdf": str(URDF.relative_to(ROOT)),
        "set1": str(SET1.relative_to(ROOT)),
        "bounds": {
            "label": "ASSUMPTION bounds for this probe. Not ADR 0005.",
            "tip_err_mm": TIP_TOL_MM,
            "approach_err_deg": APPROACH_TOL_DEG,
            "roll_err_deg": ROLL_TOL_DEG,
            "restarts": RESTARTS,
        },
        "summary": {
            "none": tally("none"),
            "rotation": tally("rotation"),
            "grasp": tally("grasp"),
        },
        "rows": rows,
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out["summary"], indent=1))


if __name__ == "__main__":
    main()
