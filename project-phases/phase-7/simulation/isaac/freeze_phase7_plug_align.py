#!/usr/bin/env python3
"""Freeze the plug-align diagnostic list from the written set-1 values.

No simulator and no insertion score. Rotation and grasp are tested alone.
Jack translation stays zero. The frozen set-1 file is not modified.

  python3 simulation/isaac/freeze_phase7_plug_align.py
"""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
OUT = ROOT / "robot/reports/data/phase7_plug_align_config.json"
EXPECTED_SET1 = "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1"
ZERO = [0.0, 0.0, 0.0]


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def trial(tid, factor, source, rot, grasp_shift, grasp_rot):
    return {
        "id": tid,
        "factor": factor,
        "source_set1_id": source,
        "jack_shift_mm": list(ZERO),
        "jack_rot_deg": [float(v) for v in rot],
        "grasp_shift_mm": [float(v) for v in grasp_shift],
        "grasp_rot_deg": [float(v) for v in grasp_rot],
    }


def main():
    if OUT.exists():
        raise SystemExit(f"refusing to overwrite frozen file {OUT}")
    digest = sha256(SET1)
    if digest != EXPECTED_SET1:
        raise SystemExit(f"set-1 hash mismatch: {digest}")
    src = json.loads(SET1.read_text())["trials"]
    if [row["id"] for row in src] != list(range(16)):
        raise SystemExit("set-1 trial list is not the frozen 16-id list")
    trials = [trial(0, "none", None, ZERO, ZERO, ZERO)]
    for row in src:
        trials.append(trial(1 + int(row["id"]), "rotation", int(row["id"]), row["jack_rot_deg"], ZERO, ZERO))
    for row in src:
        trials.append(trial(17 + int(row["id"]), "grasp", int(row["id"]), ZERO, row["grasp_shift_mm"], row["grasp_rot_deg"]))
    out = {
        "label": "DEFINITION: Phase 7 plug-align diagnostic, written before the run",
        "purpose": "Measure a new plug-frame controller on frozen set-1 rotation and grasp values, one group at a time.",
        "note": "Not a Phase 7 set-1 score. Not a robustness claim. Teacher v8 stays the comparison controller and is not modified.",
        "source_set1": "robot/reports/data/phase7_set1_config.json",
        "source_set1_sha256": digest,
        "controller": "plug_frame_compromise",
        "teacher_comparison": "check_insert_teacher_v8.teacher_action remains the translation law",
        "success": "ADR 0005",
        "penetration_budget_mm": 0.1,
        "max_steps": 80,
        "step_hold_s": 0.1,
        "physics_steps_after_reset": 6,
        "pose_bounds": {
            "label": "ASSUMPTION bounds reused from the Phase 7 pose-after-reset check. Not an ADR 0005 change.",
            "port_origin_mm": 0.2,
            "port_axis_deg": 0.2,
            "grasp_tip_mm": 0.2,
            "grasp_rot_deg": 0.2,
        },
        "report": "experiments/2026-12-20-phase7-plug-align/results/phase7_plug_align.json",
        "trace_dir": "experiments/2026-12-20-phase7-plug-align/traces",
        "n_trials": 33,
        "trials": trials,
    }
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps({"wrote": str(OUT.relative_to(ROOT)), "n_trials": 33, "set1_sha256": digest}))


if __name__ == "__main__":
    main()
