#!/usr/bin/env python3
"""RJ45 fixture design for the Phase 3 simulation: dimensions, grasp, plug_tip and port placement.

Model only; no hardware. Dimensions come from 47 CFR 68.500 (FCC Part 68, subpart F) and
the Molex SD-44915 plug drawing; values those sources do not state are labelled
ASSUMPTION and kept as named parameters.

  python3 scripts/rj45_fixture_design.py /tmp/rj45_arm.urdf

Writes robot/reports/data/rj45_fixture_design.json (read by simulation/isaac/build_scene.py).
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
from check_fk import Urdf  # noqa: E402
from ik_solver import ArmIk, TABLE_Z_MM  # noqa: E402
from stl_geometry_audit import read_stl  # noqa: E402

OUT = ROOT / "robot/reports/data/rj45_fixture_design.json"
MESH_DIR = ROOT / "ros2_ws/src/rj45_arm_description/meshes"

FCC = "47 CFR 68.500"
DIMENSIONS_MM = {
    "plug_width": (11.684, "STANDARD", f"{FCC}(c) note 6: plug width 11.6840 mm ref (.460 in)"),
    "plug_body_height": (6.60, "STANDARD", "Molex SD-44915 front view .260 in (6.6 mm); insertion-area height"),
    "plug_max_height": (8.001, "STANDARD", f"{FCC}(c) note 2: height 8.0010 mm max (body + latch)"),
    "plug_length": (22.48, "STANDARD", f"Molex SD-44915 overall .885 in; {FCC}(c) note 2 max 23.114 mm"),
    "latch_length": (14.605, "STANDARD", f"{FCC}(c) note 3: tab length 14.6050 mm min"),
    "latch_width": (6.10, "DATASHEET", "EASE RJ45-5U drawing: upper end width 6.10 ± 0.10 mm"),
    "jack_opening_width": (11.9126, "STANDARD", f"{FCC}(d) note 4: jack opening width 11.9126 mm ref"),
    "jack_opening_height": (6.8326, "STANDARD", f"{FCC}(d) note 7: 6.8326 mm ref"),
    "jack_latch_slot_width": (6.2992, "STANDARD", f"{FCC}(d) note 8: 6.2992 mm, centred on the opening"),
    "jack_latch_slot_height": (8.20, "ASSUMPTION", "Plug max height 8.001 + 0.2 clearance; jack figure not in text"),
    "insertion_depth": (15.0, "ASSUMPTION", "Plug front to jack face when latched; in FCC figures only (TBD)"),
    "cable_diameter": (6.0, "ASSUMPTION", "Typical Cat5e/6 jacket; user's cable not measured"),
    "cable_stub_length": (60.0, "DEFINITION", "Short stub behind the plug, enough to show the cable"),
    "panel_thickness": (3.0, "DEFINITION", "Fixture wall the jack sits in"),
    "panel_width": (40.0, "DEFINITION", ""),
    "panel_height_above_jack": (31.0, "DEFINITION", "ADR 0004: room for the 16 mm ArUco marker centred 22 mm above the port"),
}
GRASP_LENGTH_MM = 4.0  # ASSUMPTION: fingers hold only the rear 4 mm, so they stay out of the jack face
FACE_CLEARANCE_MM = 2.0  # fingertips must stop at least this far from the jack face when seated
PRE_INSERT_MM = 25.0  # plug tip this far in front of the jack face before the straight insertion
PATH_STEP_MM = 2.5
MAX_STEP_JOINT_DEG = 3.0
APPROACH = np.array([-1.0, 0.0, 0.0])  # arm reaches toward -X; jack face normal is +X
GRID_MM = 10.0
MAX_JACK_Z_MM = 100.0  # DEFINITION: jack centre at most 100 mm above base_link (desk-height port)


def choose(grid):
    """Cell (face_x, z) maximising the worst joint margin over itself and its 4 neighbours,
    so a jack misplaced by one grid step is still insertable."""
    m = {(x, z): s for x, z, s in grid}
    best, best_score = None, -1.0
    for (x, z), s in m.items():
        nbrs = [(x + GRID_MM, z), (x - GRID_MM, z), (x, z + GRID_MM), (x, z - GRID_MM)]
        if z > MAX_JACK_Z_MM or not all(n in m for n in nbrs):
            continue
        score = min([s] + [m[n] for n in nbrs])
        if score > best_score:
            best, best_score = (x, z), score
    return best, best_score


def d(name):
    return DIMENSIONS_MM[name][0]


def finger_points(u, deg):
    q = {"gripper_joint": np.radians(deg)}
    inv = np.linalg.inv(u.fk(q, "tool0"))
    pts = {}
    for s in (1, 2):
        v = read_stl(MESH_DIR / f"gripper_finger_{s}.stl").reshape(-1, 3)
        tf = u.fk(q, f"gripper_finger_{s}")
        w = v @ tf[:3, :3].T + tf[:3, 3]
        pts[s] = (w @ inv[:3, :3].T + inv[:3, 3]) * 1000
    return pts


def grasp(u):
    """gripper_joint angle where the inner faces over the rear-grip zone are one plug width apart."""
    def gap(deg):
        p = finger_points(u, deg)
        zone = lambda a: a[(a[:, 2] <= 0.5) & (a[:, 2] >= -GRASP_LENGTH_MM - 0.5)]
        return zone(p[1])[:, 1].min() - zone(p[2])[:, 1].max()

    lo, hi = 0.0, 30.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if gap(mid) < d("plug_width") else (lo, mid)
    p = finger_points(u, hi)
    both = np.vstack([p[1], p[2]])
    return {"gripper_joint_deg": hi, "jaw_axis_in_tool0": "y",
            "finger_tip_z_max_mm": float(both[:, 2].max()),
            "finger_x_extent_mm": [float(both[:, 0].min()), float(both[:, 0].max())],
            "note": "URDF linear mimic; its fingertip gap is within 3.8 mm of the exact linkage below a 20 mm gap"}


def roll_error_deg(t):
    """Angle between tool0 x and world up projected perpendicular to the approach (latch-down check)."""
    z = t[:3, 2]
    up = np.array([0, 0, 1.0]) - z[2] * z
    up /= np.linalg.norm(up)
    return float(np.degrees(np.arccos(np.clip(t[:3, 0] @ up, -1, 1))))


def evaluate(ik, face_x, y, zc, tip_offset):
    """Straight insertion from PRE_INSERT_MM out to the seated pose; tool0 targets in metres."""
    s_vals = np.arange(-PRE_INSERT_MM, d("insertion_depth") + 1e-9, PATH_STEP_MM)
    q_prev, worst_margin, worst_roll, max_step, min_sv = None, 1e9, 0.0, 0.0, 1e9
    qs = []
    for s in s_vals:
        tip = np.array([face_x - s, y, zc])
        tool0 = (tip - tip_offset * APPROACH) / 1000.0
        sol = ik.solve(tool0, APPROACH, q0=q_prev, restarts=20 if q_prev is None else 4)
        if sol is None:
            return None
        q = sol["q"]
        if q_prev is not None:
            max_step = max(max_step, float(np.degrees(np.abs(q - q_prev)).max()))
        t, axes = ik.fk(q)
        worst_roll = max(worst_roll, roll_error_deg(t))
        margin = np.degrees(np.minimum(q - ik.lower, ik.upper - q)).min()
        worst_margin = min(worst_margin, float(margin))
        jv = np.column_stack([np.cross(a, t[:3, 3] - o) for o, a in axes])
        min_sv = min(min_sv, float(np.linalg.svd(jv, compute_uv=False)[-1]))
        q_prev = q
        qs.append(np.degrees(q).round(3).tolist())
    return {"face_x_mm": face_x, "y_mm": y, "z_mm": zc, "worst_joint_margin_deg": worst_margin,
            "worst_roll_error_deg": worst_roll, "max_joint_step_deg": max_step,
            "min_position_singular_value_m": min_sv, "path_q_deg": qs, "path_s_mm": s_vals.tolist()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    ap.add_argument("--reuse-grid", action="store_true", help="reuse feasible_grid from the last run (search takes ~11 min)")
    args = ap.parse_args()
    u = Urdf(args.urdf)
    ik = ArmIk(args.urdf)

    g = grasp(u)
    tip_offset = d("plug_length") - GRASP_LENGTH_MM
    finger_to_face = d("insertion_depth") - tip_offset + g["finger_tip_z_max_mm"]
    print(f"grasp: gripper_joint {g['gripper_joint_deg']:.2f} deg; plug_tip {tip_offset:.2f} mm ahead of tool0; "
          f"seated fingertips {-finger_to_face:.2f} mm in front of the jack face")

    t_home, _ = ik.fk(np.zeros(5))
    y0 = float(t_home[2 - 1, 3] * 1000)
    bottom = TABLE_Z_MM + d("jack_latch_slot_height") / 2 + 5.0
    if args.reuse_grid:
        grid = json.loads(OUT.read_text())["feasible_grid"]
    else:
        grid = []
        for face_x in np.arange(-320.0, -100.0, GRID_MM):
            for zc in np.arange(np.ceil(bottom / GRID_MM) * GRID_MM, 160.0, GRID_MM):
                r = evaluate(ik, face_x, y0, zc, tip_offset)
                if r and r["worst_roll_error_deg"] < 1.0 and r["max_joint_step_deg"] < MAX_STEP_JOINT_DEG:
                    grid.append([float(face_x), float(zc), round(r["worst_joint_margin_deg"], 2)])
            print(f"  face x = {face_x:.0f} mm: {len(grid)} feasible so far", flush=True)
    if not grid:
        raise SystemExit("no feasible jack placement")
    cell, robust_margin = choose(grid)
    best = evaluate(ik, cell[0], y0, cell[1], tip_offset)
    best["neighbourhood_worst_margin_deg"] = robust_margin

    out = {
        "dimensions_mm": {k: {"value": v, "label": lab, "source": src} for k, (v, lab, src) in DIMENSIONS_MM.items()},
        "clearance_mm": {"width": d("jack_opening_width") - d("plug_width"),
                         "height": d("jack_opening_height") - d("plug_body_height")},
        "grasp": g | {"grasp_length_mm": GRASP_LENGTH_MM, "label": "ASSUMPTION"},
        "plug_tip_from_tool0_mm": [0.0, 0.0, tip_offset],
        "plug_frame": "plug long axis = tool0 z; width along tool0 y; latch on tool0 -x (down when x is up)",
        "seated_fingertip_gap_to_face_mm": -finger_to_face,
        "face_clearance_ok": -finger_to_face >= FACE_CLEARANCE_MM,
        "approach_base": APPROACH.tolist(),
        "jack_y_mm_from_home_tool0": y0,
        "pre_insert_mm": PRE_INSERT_MM,
        "feasible_rule": f"IK solves every {PATH_STEP_MM} mm of the straight insertion, roll < 1 deg, "
                         f"joint step < {MAX_STEP_JOINT_DEG} deg; grid {GRID_MM} mm, face x -320..-110, z up to 150",
        "feasible_placements": len(grid),
        "feasible_grid": grid,
        "chosen": best,
        "choice_rule": f"jack z <= {MAX_JACK_Z_MM} mm (DEFINITION); max worst joint margin over the cell "
                       "and its 4 neighbours (robust to a 10 mm misplacement)",
    }
    OUT.write_text(json.dumps(out, indent=1))
    b = best
    print(f"{len(grid)} feasible; neighbourhood margin {robust_margin:.1f} deg; chosen jack face x {b['face_x_mm']:.0f}, y {b['y_mm']:.2f}, z {b['z_mm']:.0f} mm; "
          f"margin {b['worst_joint_margin_deg']:.1f} deg, roll {b['worst_roll_error_deg']:.3f} deg, "
          f"step {b['max_joint_step_deg']:.2f} deg, min sv {b['min_position_singular_value_m']*1000:.1f} mm")


if __name__ == "__main__":
    main()
