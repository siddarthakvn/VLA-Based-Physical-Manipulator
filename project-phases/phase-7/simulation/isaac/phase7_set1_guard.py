"""Set-1 resume selection and output protection.

This module does not start Isaac Sim, score trials, or change the frozen list.
It only selects trials and refuses to overwrite existing result files.
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FROZEN_TRIALS = ROOT / "robot/reports/data/phase7_set1_config.json"
FROZEN_EVAL = ROOT / "robot/reports/data/phase7_set1_eval_config.json"
N1_PRESERVED = ROOT / "robot/reports/data/phase7_n1_perception.json"
PROTECTED_RESULTS = (
    ROOT / "robot/reports/data/phase7_n1_perception.json",
    ROOT / "robot/reports/data/phase7_oracle.json",
    ROOT / "robot/reports/data/phase7_policy_perception.json",
    ROOT / "robot/reports/data/phase7_n1_perception_smoke.json",
    ROOT / "robot/reports/data/phase7_oracle_smoke.json",
    ROOT / "robot/reports/data/phase7_policy_perception_smoke.json",
)
POSE_KEYS = ("jack_shift_mm", "jack_rot_deg", "grasp_shift_mm", "grasp_rot_deg")
N1_RESUME_FROM = 8
N1_RESUME_TO = 15
N1_PRESERVED_IDS = tuple(range(0, 8))


class GuardError(SystemExit):
    """Rejected set-1 resume or output path. No trial has started."""


def _fail(message):
    raise GuardError(message)


def load_frozen_trials(path=FROZEN_TRIALS):
    path = Path(path)
    if path.resolve() != FROZEN_TRIALS.resolve():
        _fail(f"refusing a non-frozen trial list: {path}")
    cfg = json.loads(path.read_text())
    trials = cfg.get("trials")
    if cfg.get("seed") != 20261220 or cfg.get("n_trials") != 16 or not isinstance(trials, list):
        _fail("frozen set-1 contract header does not match seed 20261220 and 16 trials")
    ids = [row.get("id") for row in trials]
    if ids != list(range(16)):
        _fail(f"frozen trial ids are not 0..15: {ids}")
    if len(set(ids)) != len(ids):
        _fail("frozen trial list contains duplicate ids")
    for row in trials:
        for key in POSE_KEYS:
            if key not in row or len(row[key]) != 3:
                _fail(f"frozen trial {row.get('id')} is missing {key}")
    return trials


def pose_tuple(row):
    return tuple(tuple(row[key]) for key in POSE_KEYS)


def assert_unique_ids(rows, label):
    ids = [row.get("id") for row in rows]
    if any(i is None for i in ids):
        _fail(f"{label} contains a row without an id")
    if len(ids) != len(set(ids)):
        _fail(f"{label} contains duplicate trial ids: {ids}")
    return ids


def assert_rows_match_frozen(rows, frozen_trials, label):
    frozen = {row["id"]: row for row in frozen_trials}
    assert_unique_ids(rows, label)
    for row in rows:
        tid = row["id"]
        if tid not in frozen:
            _fail(f"{label} trial id {tid} is not in the frozen set-1 list")
        if pose_tuple(row) != pose_tuple(frozen[tid]):
            _fail(f"{label} trial {tid} does not match the frozen set-1 definition")


def resolve_report_path(default_path, override):
    path = Path(override) if override else Path(default_path)
    if not path.is_absolute():
        path = ROOT / path
    return path.resolve()


def refuse_existing_output(path):
    path = Path(path).resolve()
    protected = {p.resolve() for p in PROTECTED_RESULTS}
    protected.update({FROZEN_TRIALS.resolve(), FROZEN_EVAL.resolve()})
    if path in protected or path.exists():
        _fail(
            "refusing to overwrite an existing result or frozen file: "
            f"{path}. Pass a new --report path."
        )
    return path


def prepare_output(default_path, override):
    return refuse_existing_output(resolve_report_path(default_path, override))


def load_preserved_n1(path, frozen_trials):
    path = Path(path)
    if not path.is_absolute():
        path = ROOT / path
    path = path.resolve()
    if path != N1_PRESERVED.resolve():
        _fail(f"N1 resume must preserve the historical partial record: {N1_PRESERVED}")
    if not path.is_file():
        _fail(f"missing preserved N1 record: {path}")
    data = json.loads(path.read_text())
    if data.get("smoke") or data.get("complete") is not False:
        _fail("preserved N1 record must be the incomplete scored partial result")
    rows = data.get("trials")
    if not isinstance(rows, list):
        _fail("preserved N1 record has no trial rows")
    ids = assert_unique_ids(rows, "preserved N1 record")
    if tuple(ids) != N1_PRESERVED_IDS:
        _fail(f"preserved N1 ids must be exactly {list(N1_PRESERVED_IDS)}, got {ids}")
    if data.get("n") != 8 or data.get("successes") != 0:
        _fail("preserved N1 record is not the audited 0/8 partial result")
    assert_rows_match_frozen(rows, frozen_trials, "preserved N1 record")
    for row in rows:
        if "success" not in row:
            _fail(f"preserved N1 trial {row['id']} has no success flag")
    return rows


def select_n1_resume(frozen_trials, preserved_rows, resume_from, resume_to):
    if resume_from is None or resume_to is None:
        _fail("N1 resume requires both --resume-from and --resume-to")
    if resume_from != N1_RESUME_FROM or resume_to != N1_RESUME_TO:
        _fail(
            "invalid N1 resume range: only trials "
            f"{N1_RESUME_FROM}-{N1_RESUME_TO} may be resumed, got {resume_from}-{resume_to}"
        )
    preserved_ids = set(assert_unique_ids(preserved_rows, "preserved N1 record"))
    selected = [row for row in frozen_trials if resume_from <= row["id"] <= resume_to]
    selected_ids = [row["id"] for row in selected]
    if selected_ids != list(range(N1_RESUME_FROM, N1_RESUME_TO + 1)):
        _fail(f"resume selection is not trials 8-15: {selected_ids}")
    overlap = preserved_ids.intersection(selected_ids)
    if overlap:
        _fail(f"resume range overlaps preserved trial ids: {sorted(overlap)}")
    return selected


def plan_n1(smoke, resume_from, resume_to, preserved, report_override, default_report, smoke_report):
    frozen = load_frozen_trials()
    if smoke and (resume_from is not None or resume_to is not None):
        _fail("N1 smoke cannot be combined with resume")
    if resume_from is None and resume_to is None:
        if not smoke:
            _fail(
                "refusing a full N1 scored rerun. Historical trials 0-7 are preserved. "
                "Resume trials 8-15 with --resume-from 8 --resume-to 15 and a new --report path."
            )
        report = prepare_output(smoke_report, report_override)
        return {
            "mode": "smoke",
            "report": report,
            "trials": frozen[:1],
            "preserved_rows": [],
            "preserved_path": None,
        }
    if smoke:
        _fail("N1 smoke cannot be combined with resume")
    if report_override is None:
        _fail("N1 resume requires an explicit new --report path")
    preserved_path = Path(preserved) if preserved else N1_PRESERVED
    preserved_rows = load_preserved_n1(preserved_path, frozen)
    selected = select_n1_resume(frozen, preserved_rows, resume_from, resume_to)
    report = prepare_output(default_report, report_override)
    if report == N1_PRESERVED.resolve():
        _fail("N1 resume must not write the historical partial record")
    return {
        "mode": "resume",
        "report": report,
        "trials": selected,
        "preserved_rows": preserved_rows,
        "preserved_path": str(N1_PRESERVED.relative_to(ROOT)),
    }


def plan_protected_run(smoke, report_override, default_report, smoke_report, label):
    frozen = load_frozen_trials()
    if report_override is None and not smoke:
        _fail(
            f"{label} historical result already exists. "
            "Pass a new --report path. The completed 16-trial file is not overwritten."
        )
    default = smoke_report if smoke else default_report
    report = prepare_output(default, report_override)
    trials = frozen[:1] if smoke else frozen
    return {"mode": "smoke" if smoke else "full", "report": report, "trials": trials}
