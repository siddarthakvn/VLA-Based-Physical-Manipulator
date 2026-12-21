#!/usr/bin/env python3
"""Offline benchmark of pivot5dof_v1 across zero + 4 set-1 blocks (65 poses)."""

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
from pivot5dof import Pivot5DofController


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

    depths = [-6.0, -1.0, 0.0, 2.0, 6.0, 10.0, 14.5]
    t0 = time.time()
    summary = {}
    out = {}
    for blk in ("zero", "translation_only", "rotation_only", "grasp_only", "full_set1"):
        trials = [{"id": 0, "jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
                   "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0]}] if blk == "zero" else set1["trials"]
        ok_all, ok_seat = 0, 0
        rows = []
        print(f"\n=== {blk} ===")
        for tr in trials:
            js = tr["jack_shift_mm"] if blk in ("translation_only", "full_set1") else [0, 0, 0]
            jr = tr["jack_rot_deg"] if blk in ("rotation_only", "full_set1") else [0, 0, 0]
            gs = tr["grasp_shift_mm"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            gr = tr["grasp_rot_deg"] if blk in ("grasp_only", "full_set1") else [0, 0, 0]
            T_port = fixture_transform(face, approach, js, jr) @ T_port_nom
            T_tip_in_tool = grasp_transform(gs, gr, tip_off) @ T_tip_nom
            traj = ctrl.plan_trajectory(T_port, T_tip_in_tool, depths)
            max_ov = max(x["overlap_mm"] for x in traj)
            seat = traj[-1]
            face_pt = traj[2]
            is_seat_ok = (seat["overlap_mm"] <= 0.1 and abs(seat["tip_mm"][0]) <= 0.5
                          and abs(seat["tip_mm"][1]) <= 0.5 and seat["tip_mm"][2] >= 14.0)
            is_all_ok = max_ov <= 0.1 and is_seat_ok
            ok_seat += int(is_seat_ok)
            ok_all += int(is_all_ok)
            tid = tr["id"]
            sov = seat["overlap_mm"]
            stip = np.round(seat["tip_mm"], 2)
            srpy = np.round(seat["rpy_deg"], 2)
            fclr = face_pt["nose_clr_mm"]
            print(f"  id {tid:2d}: max_ov={max_ov:.3f}mm | seat_ov={sov:.3f}mm tip={stip} rpy={srpy} | face_clr={fclr:+.3f}mm | ok={int(is_all_ok)}")
            rows.append({"id": tid, "max_ov_mm": max_ov, "seat_ov_mm": sov, "face_clr_mm": fclr,
                         "seat_tip_mm": seat["tip_mm"].tolist(), "seat_rpy_deg": seat["rpy_deg"].tolist(),
                         "path_ok": bool(is_all_ok), "seat_ok": bool(is_seat_ok)})
        print(f"  --> {blk}: path_ok={ok_all}/{len(trials)} | seat_ok={ok_seat}/{len(trials)}")
        summary[blk] = {"path_ok": ok_all, "seat_ok": ok_seat, "n": len(trials)}
        out[blk] = rows
    print(f"\nDone in {time.time() - t0:.2f}s. Summary:", summary)
    (ROOT / "results_from_antigravity/pivot5dof_offline_bench.json").write_text(
        json.dumps({"summary": summary, "blocks": out}, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
