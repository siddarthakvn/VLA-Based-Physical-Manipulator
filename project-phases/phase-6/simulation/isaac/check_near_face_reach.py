#!/usr/bin/env python3
"""Phase 6: IK reachability of near-face Cartesian deltas (model only, no Isaac).

ADR 0006 leaves the first action set TBD until this check. The arm has 5 joints, so the
IK target is plug-tip position plus the approach direction (scripts/ik_solver.py). Roll
about the approach axis is not an independent command.

Port frame and pose come from the Phase 3 scene measurement
(robot/reports/data/isaac_scene_check.json) and the port rotation written in
simulation/isaac/build_scene.py (x up, y lateral, z into the jack).

  python3 simulation/isaac/check_near_face_reach.py simulation/isaac/output/rj45_arm.urdf
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from ik_solver import ArmIk  # noqa: E402

SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/near_face_reach.json"

# Phase 5 near-face command depth and the ADR 0005 supervisor near-face tip-step cap.
NEAR_S_MM = -1.0
ALIGN_S_MM = -6.0
STEP_CAP_MM = 1.0
JOINT_STEP_CAP_DEG = 3.0
# Candidate command sizes. The 1.0 mm values are the supervisor cap, not a tuned action scale.
DELTAS_MM = (0.25, 0.5, 1.0)
# Approach-direction tilts. 5-DOF IK can change approach; roll cannot be commanded.
TILTS_DEG = (0.5, 1.0, 2.0)


def port_frame():
    """Port pose from the measured scene. Rotation matches build_scene.py."""
    scene = json.loads(SCENE_CHECK.read_text())
    # build_scene.py: Gf.Rotation(Y, -90 deg) maps port z to world -X and port x to world +Z.
    rot = np.array([[0.0, 0.0, -1.0],
                    [0.0, 1.0, 0.0],
                    [1.0, 0.0, 0.0]])
    pos = np.asarray(scene["port_position_mm"], float) / 1000.0
    z_meas = np.asarray(scene["port_z_axis"], float)
    z_meas = z_meas / np.linalg.norm(z_meas)
    return rot, pos, z_meas


def tip_target(port_R, port_p, up_mm, lat_mm, s_mm, tip_off_m):
    tip = port_p + port_R @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
    z = port_R[:, 2]
    tool = tip - tip_off_m * z
    return tool, z, tip


def solve_tip(ik, port_R, port_p, up, lat, s, tip_off, q0, approach=None):
    tool, z, tip = tip_target(port_R, port_p, up, lat, s, tip_off)
    if approach is not None:
        z = np.asarray(approach, float)
        z = z / np.linalg.norm(z)
        tool = tip - tip_off * z
    sol = ik.solve(tool, z, q0=None if q0 is None else q0, restarts=6)
    return None if sol is None else sol["q"]


def main():
    urdf = Path(sys.argv[1])
    design = json.loads(DESIGN.read_text())
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    port_R, port_p, z_meas = port_frame()
    z_err = float(np.linalg.norm(port_R[:, 2] - z_meas))
    ik = ArmIk(urdf)

    q_home = np.zeros(5)
    q_align = solve_tip(ik, port_R, port_p, 0.0, 0.0, ALIGN_S_MM, tip_off, q_home)
    q_near = solve_tip(ik, port_R, port_p, 0.0, 0.0, NEAR_S_MM, tip_off, q_align)
    if q_align is None or q_near is None:
        raise SystemExit("IK failed at the nominal align or near-face pose")

    axes = {
        "up": np.array([1.0, 0.0, 0.0]),
        "lateral": np.array([0.0, 1.0, 0.0]),
        "depth": np.array([0.0, 0.0, 1.0]),
    }
    position_rows = []
    for name, axis in axes.items():
        for mag in DELTAS_MM:
            for sign in (-1.0, 1.0):
                delta = sign * mag * axis
                q1 = solve_tip(
                    ik, port_R, port_p,
                    float(delta[0]), float(delta[1]), NEAR_S_MM + float(delta[2]),
                    tip_off, q_near,
                )
                row = {
                    "axis": name,
                    "delta_mm": (sign * mag),
                    "solved": q1 is not None,
                }
                if q1 is not None:
                    step = np.max(np.abs(np.degrees(q1 - q_near)))
                    row["max_joint_step_deg"] = float(step)
                    row["within_joint_step_cap"] = bool(step <= JOINT_STEP_CAP_DEG + 1e-9)
                position_rows.append(row)

    # Diagonal whose Euclidean length equals the 1 mm near-face cap.
    diag = (STEP_CAP_MM / np.sqrt(3.0)) * np.ones(3)
    q_diag = solve_tip(
        ik, port_R, port_p, float(diag[0]), float(diag[1]), NEAR_S_MM + float(diag[2]),
        tip_off, q_near,
    )
    diag_row = {"delta_mm": diag.tolist(), "solved": q_diag is not None}
    if q_diag is not None:
        step = float(np.max(np.abs(np.degrees(q_diag - q_near))))
        diag_row["max_joint_step_deg"] = step
        diag_row["within_joint_step_cap"] = bool(step <= JOINT_STEP_CAP_DEG + 1e-9)

    tilt_rows = []
    z0 = port_R[:, 2]
    up = port_R[:, 0]
    lat = port_R[:, 1]
    tip = port_p + port_R @ (np.array([0.0, 0.0, NEAR_S_MM]) / 1000.0)
    for mag in TILTS_DEG:
        for axis_name, axis in (("pitch_about_lateral", lat), ("yaw_about_up", up)):
            for sign in (-1.0, 1.0):
                ang = np.radians(sign * mag)
                # Rodrigues rotation of the approach axis.
                k = axis / np.linalg.norm(axis)
                z_tilt = (z0 * np.cos(ang)
                          + np.cross(k, z0) * np.sin(ang)
                          + k * np.dot(k, z0) * (1.0 - np.cos(ang)))
                tool = tip - tip_off * z_tilt
                sol = ik.solve(tool, z_tilt, q0=q_near, restarts=6)
                row = {"axis": axis_name, "tilt_deg": sign * mag, "solved": sol is not None}
                if sol is not None:
                    step = float(np.max(np.abs(np.degrees(sol["q"] - q_near))))
                    row["max_joint_step_deg"] = step
                    row["within_joint_step_cap"] = bool(step <= JOINT_STEP_CAP_DEG + 1e-9)
                tilt_rows.append(row)

    pos_ok = all(r["solved"] and r.get("within_joint_step_cap") for r in position_rows)
    report = {
        "label": "MEASUREMENT (model): near-face IK reachability, no simulator",
        "urdf": str(urdf),
        "port_z_vs_scene_check": z_err,
        "align_s_mm": ALIGN_S_MM,
        "near_s_mm": NEAR_S_MM,
        "supervisor_tip_step_cap_mm": STEP_CAP_MM,
        "joint_step_cap_deg": JOINT_STEP_CAP_DEG,
        "q_near_deg": np.degrees(q_near).tolist(),
        "position_deltas": position_rows,
        "diagonal_1mm": diag_row,
        "approach_tilts": tilt_rows,
        "position_deltas_solvable_within_caps": pos_ok,
        "roll_command": "not available: 5-DOF chain, IK constrains approach direction only",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("reach", json.dumps({
        "position_ok": pos_ok,
        "n_pos": len(position_rows),
        "n_pos_fail": sum(not (r["solved"] and r.get("within_joint_step_cap")) for r in position_rows),
        "diag": diag_row,
        "tilt_solved": sum(r["solved"] for r in tilt_rows),
        "tilt_n": len(tilt_rows),
        "max_pos_joint_step_deg": max(r.get("max_joint_step_deg", 0.0) for r in position_rows),
    }), flush=True)


if __name__ == "__main__":
    main()
