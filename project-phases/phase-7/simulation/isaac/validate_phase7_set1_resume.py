#!/usr/bin/env python3
"""Validate Phase 7 set-1 resume selection and output protection.

This script does not start Isaac Sim and does not launch experiment episodes.
It checks trial selection, rejected arguments, score-function text, and file hashes.
"""

import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ISAAC = Path(__file__).resolve().parent
sys.path.insert(0, str(ISAAC))

from phase7_set1_guard import (  # noqa: E402
    FROZEN_EVAL,
    FROZEN_TRIALS,
    GuardError,
    N1_PRESERVED,
    assert_unique_ids,
    load_frozen_trials,
    load_preserved_n1,
    plan_n1,
    plan_protected_run,
    select_n1_resume,
)

N1_REPORT = ROOT / "experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json"
ORACLE_REPORT = ROOT / "experiments/2026-12-20-phase7-set1/results/phase7_oracle_repeat.json"
POLICY_REPORT = ROOT / "experiments/2026-12-20-phase7-set1/results/phase7_policy_perception_repeat.json"
N1_DEFAULT = ROOT / "robot/reports/data/phase7_n1_perception.json"
N1_SMOKE = ROOT / "robot/reports/data/phase7_n1_perception_smoke.json"
ORACLE_DEFAULT = ROOT / "robot/reports/data/phase7_oracle.json"
ORACLE_SMOKE = ROOT / "robot/reports/data/phase7_oracle_smoke.json"
POLICY_DEFAULT = ROOT / "robot/reports/data/phase7_policy_perception.json"
POLICY_SMOKE = ROOT / "robot/reports/data/phase7_policy_perception_smoke.json"
SNAPSHOT = ROOT / "experiments/2026-12-19-phase7-stopped-234434/scripts"
RUNNERS = {
    "check_phase7_n1.py": ISAAC / "check_phase7_n1.py",
    "eval_phase7_oracle.py": ISAAC / "eval_phase7_oracle.py",
    "eval_phase7_policy_perception.py": ISAAC / "eval_phase7_policy_perception.py",
}
WATCHED = [
    FROZEN_TRIALS,
    FROZEN_EVAL,
    N1_DEFAULT,
    ORACLE_DEFAULT,
    POLICY_DEFAULT,
    N1_SMOKE,
    ORACLE_SMOKE,
    POLICY_SMOKE,
    ROOT / "robot/reports/data/insert_oracle_v8_teacher_config.json",
    ROOT / "simulation/isaac/check_insert_teacher_v8.py",
    ROOT / "simulation/isaac/safety_supervisor.py",
    ROOT / "docs/decisions/0005-baseline-insertion-contract.md",
    ROOT / "docs/decisions/0007-domain-randomization-contract.md",
    ROOT / "simulation/isaac/phase7_scene.py",
    ROOT / "simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt",
    ROOT / "simulation/isaac/output/phase7_n1_perception.log",
    ROOT / "PROJECT_STATUS.md",
    ROOT / "ENGINEERING_LOG.md",
]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def score_block(path):
    text = Path(path).read_text()
    match = re.search(r"    def score\(tip_end, tip_hold, pen, aborted\):\n(?:        .*\n)+", text)
    if not match:
        raise SystemExit(f"score function not found in {path}")
    return match.group(0)


def expect_reject(label, fn):
    try:
        fn()
    except GuardError as exc:
        return {"case": label, "rejected": True, "message": str(exc)}
    raise SystemExit(f"expected rejection, but {label} was accepted")


def run_cli(args):
    proc = subprocess.run(
        [sys.executable, *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    return {
        "args": args,
        "returncode": proc.returncode,
        "stdout": proc.stdout.strip(),
        "stderr": proc.stderr.strip(),
    }


def main():
    before = {str(path.relative_to(ROOT)): sha256(path) for path in WATCHED if path.is_file()}
    frozen = load_frozen_trials()
    preserved = load_preserved_n1(N1_PRESERVED, frozen)
    preserved_before = json.loads(N1_PRESERVED.read_text())

    plan = plan_n1(False, 8, 15, N1_PRESERVED, N1_REPORT, N1_DEFAULT, N1_SMOKE)
    selected_ids = [row["id"] for row in plan["trials"]]
    preserved_ids = [row["id"] for row in plan["preserved_rows"]]
    if selected_ids != list(range(8, 16)):
        raise SystemExit(f"N1 selected {selected_ids}, expected 8-15")
    if preserved_ids != list(range(8)):
        raise SystemExit(f"preserved ids {preserved_ids}, expected 0-7")
    for row in plan["trials"]:
        frozen_row = frozen[row["id"]]
        if row is not frozen_row and row != frozen_row:
            raise SystemExit(f"selected trial {row['id']} is not the frozen definition")
    for row, original in zip(plan["preserved_rows"], preserved_before["trials"]):
        if row != original:
            raise SystemExit(f"preserved trial {row['id']} changed in the resume plan")

    rejections = [
        expect_reject("full N1 rerun", lambda: plan_n1(
            False, None, None, None, N1_REPORT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume 0-15", lambda: plan_n1(
            False, 0, 15, N1_PRESERVED, N1_REPORT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume 8-14", lambda: plan_n1(
            False, 8, 14, N1_PRESERVED, N1_REPORT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume 7-15", lambda: plan_n1(
            False, 7, 15, N1_PRESERVED, N1_REPORT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume missing to", lambda: plan_n1(
            False, 8, None, N1_PRESERVED, N1_REPORT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume missing report", lambda: plan_n1(
            False, 8, 15, N1_PRESERVED, None, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume historical output", lambda: plan_n1(
            False, 8, 15, N1_PRESERVED, N1_DEFAULT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("resume wrong preserved file", lambda: plan_n1(
            False, 8, 15, ORACLE_DEFAULT, N1_REPORT, N1_DEFAULT, N1_SMOKE)),
        expect_reject("oracle default overwrite", lambda: plan_protected_run(
            False, None, ORACLE_DEFAULT, ORACLE_SMOKE, "oracle")),
        expect_reject("oracle historical output", lambda: plan_protected_run(
            False, ORACLE_DEFAULT, ORACLE_DEFAULT, ORACLE_SMOKE, "oracle")),
        expect_reject("learned perception default overwrite", lambda: plan_protected_run(
            False, None, POLICY_DEFAULT, POLICY_SMOKE, "learned perception")),
        expect_reject("learned perception historical output", lambda: plan_protected_run(
            False, POLICY_DEFAULT, POLICY_DEFAULT, POLICY_SMOKE, "learned perception")),
        expect_reject("duplicate preserved ids", lambda: assert_unique_ids(
            [{"id": 0}, {"id": 0}], "duplicate check")),
    ]
    try:
        select_n1_resume(frozen, [{"id": i} for i in range(9)], 8, 15)
        raise SystemExit("overlap with preserved id 8 was accepted")
    except GuardError as exc:
        rejections.append({
            "case": "resume overlaps preserved id",
            "rejected": True,
            "message": str(exc),
        })

    oracle_plan = plan_protected_run(False, ORACLE_REPORT, ORACLE_DEFAULT, ORACLE_SMOKE, "oracle")
    policy_plan = plan_protected_run(False, POLICY_REPORT, POLICY_DEFAULT, POLICY_SMOKE, "learned perception")
    if [row["id"] for row in oracle_plan["trials"]] != list(range(16)):
        raise SystemExit("oracle plan did not keep the frozen 16-trial list")
    if [row["id"] for row in policy_plan["trials"]] != list(range(16)):
        raise SystemExit("learned perception plan did not keep the frozen 16-trial list")

    score_checks = {}
    for name, path in RUNNERS.items():
        current = score_block(path)
        snapshot = score_block(SNAPSHOT / name)
        score_checks[name] = {
            "unchanged": current == snapshot,
            "current": current,
        }
        if current != snapshot:
            raise SystemExit(f"ADR 0005 score function changed in {name}")

    urdf = "simulation/isaac/output/rj45_arm.urdf"
    cli = [
        run_cli([
            "simulation/isaac/check_phase7_n1.py", urdf, "--validate-only",
            "--resume-from", "8", "--resume-to", "15",
            "--preserved", "robot/reports/data/phase7_n1_perception.json",
            "--report", str(N1_REPORT.relative_to(ROOT)),
        ]),
        run_cli(["simulation/isaac/check_phase7_n1.py", urdf, "--validate-only"]),
        run_cli([
            "simulation/isaac/check_phase7_n1.py", urdf, "--validate-only",
            "--resume-from", "0", "--resume-to", "15",
            "--report", str(N1_REPORT.relative_to(ROOT)),
        ]),
        run_cli(["simulation/isaac/eval_phase7_oracle.py", urdf, "--validate-only"]),
        run_cli([
            "simulation/isaac/eval_phase7_oracle.py", urdf, "--validate-only",
            "--report", str(ORACLE_REPORT.relative_to(ROOT)),
        ]),
        run_cli(["simulation/isaac/eval_phase7_policy_perception.py", urdf, "--validate-only"]),
        run_cli([
            "simulation/isaac/eval_phase7_policy_perception.py", urdf, "--validate-only",
            "--report", str(POLICY_REPORT.relative_to(ROOT)),
        ]),
    ]
    n1_ok = json.loads(cli[0]["stdout"])
    if cli[0]["returncode"] != 0 or n1_ok.get("trial_ids") != list(range(8, 16)):
        raise SystemExit(f"N1 validate-only failed: {cli[0]}")
    if n1_ok.get("preserved_ids") != list(range(8)) or n1_ok.get("isaac_started") is not False:
        raise SystemExit(f"N1 validate-only did not preserve trials 0-7: {cli[0]}")
    if cli[1]["returncode"] == 0 or cli[2]["returncode"] == 0 or cli[3]["returncode"] == 0 or cli[5]["returncode"] == 0:
        raise SystemExit(f"an unsafe CLI was accepted: {cli}")
    if cli[4]["returncode"] != 0 or cli[6]["returncode"] != 0:
        raise SystemExit(f"protected validate-only with a new report failed: {cli}")
    for item in cli:
        blob = item["stdout"] + item["stderr"]
        if "SimulationApp" in blob or "isaacsim" in blob.lower():
            raise SystemExit(f"Isaac import appeared during validation: {item}")

    created = [str(path.relative_to(ROOT)) for path in (N1_REPORT, ORACLE_REPORT, POLICY_REPORT) if path.exists()]
    if created:
        raise SystemExit(f"validation created result files: {created}")

    after = {str(path.relative_to(ROOT)): sha256(path) for path in WATCHED if path.is_file()}
    changed = [name for name in before if before[name] != after.get(name)]
    if changed:
        raise SystemExit(f"watched files changed during validation: {changed}")
    preserved_after = json.loads(N1_PRESERVED.read_text())
    if preserved_after["trials"] != preserved_before["trials"]:
        raise SystemExit("preserved N1 trials 0-7 changed")

    out = {
        "isaac_started": False,
        "episodes_launched": 0,
        "n1_selected_ids": selected_ids,
        "n1_preserved_ids": preserved_ids,
        "rejections": rejections,
        "score_unchanged": {name: row["unchanged"] for name, row in score_checks.items()},
        "cli": cli,
        "hashes": after,
        "result_files_created": created,
        "watched_files_changed": changed,
    }
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
