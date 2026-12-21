#!/usr/bin/env python3
"""Dry-check the frozen factor-isolation list. No Isaac Sim and no insertion score.

  python3 simulation/isaac/validate_phase7_factor_isolation.py
"""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
CFG = ROOT / "robot/reports/data/phase7_factor_isolation_config.json"
EXPECTED_SET1 = "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1"
PROTECTED = {
    "robot/reports/data/phase7_set1_config.json": EXPECTED_SET1,
    "robot/reports/data/phase7_oracle.json": "690d0ec9ea2e6e0a65f3b37eb614d0bc84553ffa12014cc217f778e4c57de46d",
    "simulation/isaac/check_insert_teacher_v8.py": "6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc",
    "simulation/isaac/safety_supervisor.py": "b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca",
    "docs/decisions/0005-baseline-insertion-contract.md": "59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c",
    "robot/reports/data/phase7_n1_perception.json": "1208eb665d16ca8623a2fb5e92ba1b0d7fc965e0f1660134f0201df230f5c5bf",
    "robot/reports/data/phase7_policy_perception.json": "f245e4d63c7882bcfa2803a7652d4a3afb33ee23bc72d01640f9bdb5d680a39b",
    "robot/reports/data/phase7_set1_eval_config.json": "ee174c49448a8370cef39c5161a5c36674bd7471a9aec96458d03d212a067f2e",
}
ZERO = [0.0, 0.0, 0.0]


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def same(a, b):
    return [float(x) for x in a] == [float(x) for x in b]


def main():
    errors = []
    for rel, expected in PROTECTED.items():
        got = sha256(ROOT / rel)
        if got != expected:
            errors.append(f"hash mismatch {rel}: {got}")
    if not CFG.is_file():
        raise SystemExit("missing frozen config")
    set1 = json.loads(SET1.read_text())
    cfg = json.loads(CFG.read_text())
    src = {int(row["id"]): row for row in set1["trials"]}
    trials = cfg["trials"]
    if cfg.get("n_trials") != 49 or len(trials) != 49:
        errors.append("trial count is not 49")
    if [row["id"] for row in trials] != list(range(49)):
        errors.append("trial ids are not 0..48")
    if cfg.get("source_set1_sha256") != EXPECTED_SET1:
        errors.append("config set-1 hash does not match the frozen contract")
    zero = trials[0]
    if zero["factor"] != "none" or not all(same(zero[k], ZERO) for k in (
        "jack_shift_mm", "jack_rot_deg", "grasp_shift_mm", "grasp_rot_deg",
    )):
        errors.append("trial 0 is not the zero control")
    for i in range(16):
        t = trials[1 + i]
        s = src[i]
        if t["factor"] != "translation" or t["source_set1_id"] != i:
            errors.append(f"translation trial {t['id']} mapping")
        if not same(t["jack_shift_mm"], s["jack_shift_mm"]):
            errors.append(f"translation trial {t['id']} shift differs from set-1")
        if not (same(t["jack_rot_deg"], ZERO) and same(t["grasp_shift_mm"], ZERO) and same(t["grasp_rot_deg"], ZERO)):
            errors.append(f"translation trial {t['id']} has a nonzero held factor")
        r = trials[17 + i]
        if r["factor"] != "rotation" or r["source_set1_id"] != i:
            errors.append(f"rotation trial {r['id']} mapping")
        if not same(r["jack_rot_deg"], s["jack_rot_deg"]):
            errors.append(f"rotation trial {r['id']} rotation differs from set-1")
        if not (same(r["jack_shift_mm"], ZERO) and same(r["grasp_shift_mm"], ZERO) and same(r["grasp_rot_deg"], ZERO)):
            errors.append(f"rotation trial {r['id']} has a nonzero held factor")
        g = trials[33 + i]
        if g["factor"] != "grasp" or g["source_set1_id"] != i:
            errors.append(f"grasp trial {g['id']} mapping")
        if not (same(g["grasp_shift_mm"], s["grasp_shift_mm"]) and same(g["grasp_rot_deg"], s["grasp_rot_deg"])):
            errors.append(f"grasp trial {g['id']} grasp differs from set-1")
        if not (same(g["jack_shift_mm"], ZERO) and same(g["jack_rot_deg"], ZERO)):
            errors.append(f"grasp trial {g['id']} has a nonzero jack factor")
    report = ROOT / cfg["report"]
    if report.exists():
        errors.append(f"report already exists: {report}")
    out = {
        "validate_only": True,
        "isaac_started": False,
        "ok": not errors,
        "errors": errors,
        "n_trials": len(trials),
        "set1_sha256": sha256(SET1),
        "config_sha256": sha256(CFG),
    }
    print(json.dumps(out, indent=1))
    if errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
