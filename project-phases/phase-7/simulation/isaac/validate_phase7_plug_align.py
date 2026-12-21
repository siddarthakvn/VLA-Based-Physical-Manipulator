#!/usr/bin/env python3
"""Dry-check the frozen plug-align list. No Isaac Sim and no insertion score."""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
CFG = ROOT / "robot/reports/data/phase7_plug_align_config.json"
EXPECTED_SET1 = "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1"
ZERO = [0.0, 0.0, 0.0]


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def same(a, b):
    return [float(x) for x in a] == [float(x) for x in b]


def main():
    errors = []
    if sha256(SET1) != EXPECTED_SET1:
        errors.append("set-1 hash mismatch")
    if sha256(ROOT / "simulation/isaac/check_insert_teacher_v8.py") != "6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc":
        errors.append("teacher v8 hash mismatch")
    cfg = json.loads(CFG.read_text())
    src = {int(row["id"]): row for row in json.loads(SET1.read_text())["trials"]}
    trials = cfg["trials"]
    if len(trials) != 33 or [row["id"] for row in trials] != list(range(33)):
        errors.append("trial ids are not 0..32")
    if trials[0]["factor"] != "none":
        errors.append("trial 0 is not the zero control")
    for i in range(16):
        r = trials[1 + i]
        g = trials[17 + i]
        if r["factor"] != "rotation" or not same(r["jack_rot_deg"], src[i]["jack_rot_deg"]):
            errors.append(f"rotation trial {r['id']}")
        if not (same(r["jack_shift_mm"], ZERO) and same(r["grasp_shift_mm"], ZERO) and same(r["grasp_rot_deg"], ZERO)):
            errors.append(f"rotation trial {r['id']} held factor")
        if g["factor"] != "grasp" or not (
            same(g["grasp_shift_mm"], src[i]["grasp_shift_mm"]) and same(g["grasp_rot_deg"], src[i]["grasp_rot_deg"])
        ):
            errors.append(f"grasp trial {g['id']}")
        if not (same(g["jack_shift_mm"], ZERO) and same(g["jack_rot_deg"], ZERO)):
            errors.append(f"grasp trial {g['id']} held factor")
    report = ROOT / cfg["report"]
    if report.exists():
        errors.append(f"report already exists: {report}")
    print(json.dumps({"validate_only": True, "isaac_started": False, "ok": not errors, "errors": errors}, indent=1))
    if errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
