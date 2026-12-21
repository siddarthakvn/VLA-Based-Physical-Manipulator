#!/usr/bin/env python3
"""Freeze the Phase 7 factor-isolation trial list from the written set-1 values.

No simulator and no insertion score. This script copies the frozen set-1 factors
and writes one trial per group. It refuses to overwrite an existing file.

  python3 simulation/isaac/freeze_phase7_factor_isolation.py
"""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
OUT = ROOT / "robot/reports/data/phase7_factor_isolation_config.json"
EXPECTED_SET1 = "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1"
ZERO = [0.0, 0.0, 0.0]


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def trial(tid, factor, source, shift, rot, grasp_shift, grasp_rot):
    rec = {
        "id": tid,
        "factor": factor,
        "source_set1_id": source,
        "jack_shift_mm": [float(v) for v in shift],
        "jack_rot_deg": [float(v) for v in rot],
        "grasp_shift_mm": [float(v) for v in grasp_shift],
        "grasp_rot_deg": [float(v) for v in grasp_rot],
    }
    return rec


def main():
    if OUT.exists():
        raise SystemExit(f"refusing to overwrite frozen file {OUT}")
    digest = sha256(SET1)
    if digest != EXPECTED_SET1:
        raise SystemExit(f"set-1 hash mismatch: {digest}")
    set1 = json.loads(SET1.read_text())
    src = set1["trials"]
    if len(src) != 16 or [row["id"] for row in src] != list(range(16)):
        raise SystemExit("set-1 trial list is not the frozen 16-id list")

    trials = [trial(0, "none", None, ZERO, ZERO, ZERO, ZERO)]
    for row in src:
        trials.append(trial(
            1 + int(row["id"]), "translation", int(row["id"]),
            row["jack_shift_mm"], ZERO, ZERO, ZERO,
        ))
    for row in src:
        trials.append(trial(
            17 + int(row["id"]), "rotation", int(row["id"]),
            ZERO, row["jack_rot_deg"], ZERO, ZERO,
        ))
    for row in src:
        trials.append(trial(
            33 + int(row["id"]), "grasp", int(row["id"]),
            ZERO, ZERO, row["grasp_shift_mm"], row["grasp_rot_deg"],
        ))
    if len(trials) != 49:
        raise SystemExit(f"expected 49 trials, got {len(trials)}")

    out = {
        "label": "DEFINITION: Phase 7 factor-isolation diagnostic, written before the run",
        "purpose": (
            "Measure teacher v8 insertion when each frozen set-1 factor group is applied alone: "
            "jack translation, the three jack rotations together, and grasp shift plus grasp rotation."
        ),
        "note": (
            "Not a Phase 7 set-1 score. Not a robustness claim. Teacher v8, supervisor, "
            "collision geometry, physics, and ADR 0005 stay unchanged. The frozen set-1 contract is not modified."
        ),
        "source_set1": "robot/reports/data/phase7_set1_config.json",
        "source_set1_sha256": digest,
        "rotation_apply": set1["jack_rot_deg"]["apply"],
        "grasp_apply": set1["grasp_rot_deg"]["apply"],
        "held_fixed": [
            "teacher v8",
            "safety supervisor",
            "ADR 0005",
            "0.1 mm penetration budget",
            "sharp-box jack",
            "gravity compensation on",
            "camera mount nominal",
        ],
        "blocks": [
            {"factor": "none", "ids": [0, 0], "count": 1, "applied": "all factors zero"},
            {"factor": "translation", "ids": [1, 16], "count": 16, "applied": "set-1 jack_shift_mm only"},
            {"factor": "rotation", "ids": [17, 32], "count": 16, "applied": "set-1 jack_rot_deg, all three axes together"},
            {"factor": "grasp", "ids": [33, 48], "count": 16, "applied": "set-1 grasp_shift_mm and grasp_rot_deg"},
        ],
        "not_in_this_run": [
            "full combined set-1 poses, already scored as teacher 0/16",
            "pairwise or three-group combinations",
            "perception-in-the-loop controllers",
            "learned policies",
            "single-axis rotation repeats; those remain the rotation-only diagnostic",
        ],
        "pose_bounds": {
            "label": "ASSUMPTION bounds reused from the Phase 7 pose-after-reset check. Not an ADR 0005 change.",
            "port_origin_mm": 0.2,
            "port_axis_deg": 0.2,
            "grasp_tip_mm": 0.2,
            "grasp_rot_deg": 0.2,
        },
        "runner": "simulation/isaac/eval_phase7_factor_isolation.py",
        "teacher": "check_insert_teacher_v8.teacher_action",
        "teacher_config": "robot/reports/data/insert_oracle_v8_teacher_config.json",
        "success": "ADR 0005",
        "penetration_budget_mm": 0.1,
        "max_steps": 80,
        "step_hold_s": 0.1,
        "physics_steps_after_reset": 6,
        "report": "experiments/2026-12-20-phase7-factor-isolation/results/phase7_factor_isolation.json",
        "trace_dir": "experiments/2026-12-20-phase7-factor-isolation/traces",
        "n_trials": 49,
        "trials": trials,
    }
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps({"wrote": str(OUT.relative_to(ROOT)), "n_trials": 49, "set1_sha256": digest}))


if __name__ == "__main__":
    main()
