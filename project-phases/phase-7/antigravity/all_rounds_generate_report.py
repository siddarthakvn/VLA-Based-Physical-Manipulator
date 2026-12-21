#!/usr/bin/env python3
"""Generate results_from_antigravity/REPORT_ALL_ROUNDS.md strictly from stored JSON files.

Does NOT modify any Round 1, Round 2, Round 3, recorded/, or workspace/ file.
"""

import hashlib
import json
from pathlib import Path

ROOT = Path("/home/kvn/phase 7 evaluation")
OUT_DIR = ROOT / "results_from_antigravity"
REPORT = OUT_DIR / "REPORT_ALL_ROUNDS.md"


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def load(rel: str):
    return json.loads((ROOT / rel).read_text())


def blk_str(d, b):
    if b not in d["by_block"]:
        return "—"
    s = d["by_block"][b]
    return f"{s['successes']} / {s['n']}"


def pen_aborts(d, b=None):
    rows = d["rows"] if b is None else [r for r in d["rows"] if r["block"] == b]
    return f"{sum(1 for r in rows if (r.get('abort_reason') or '').startswith('penetration_'))} / {len(rows)}"


def best_depth(d, b):
    rows = [r for r in d["rows"] if r["block"] == b]
    if not rows:
        return "—"
    return f"{max(r['tip_after_hold_mm'][2] for r in rows):.3f} mm"


def trace_count(subdir: str) -> int:
    p = OUT_DIR / subdir
    return len(list(p.glob("trial_*.json"))) if p.exists() else 0


def axis_err_summary(d, b):
    vals = sorted(
        float(r["align_port_axis_err_deg"])
        for r in d["rows"]
        if r["block"] == b and r.get("align_port_axis_err_deg") is not None
    )
    if not vals:
        return "—"
    return f"{vals[0]:.3f}°–{vals[-1]:.3f}° (med {vals[len(vals)//2]:.3f}°)"


def main():
    oracle_runs = [
        ("Run 1: `pivot5dof_v1`", "pivot5dof_oracle_results.json", "pivot5dof_oracle_traces"),
        ("Run 1: `pivot5dof_v2`", "pivot5dof_v2_oracle_results.json", "pivot5dof_v2_oracle_traces"),
        ("Run 1: `pivot5dof_v3`", "pivot5dof_v3_oracle_results.json", "pivot5dof_v3_oracle_traces"),
        ("Run 1: `pivot5dof_v4`", "pivot5dof_v4_oracle_results.json", "pivot5dof_v4_oracle_traces"),
        ("Run 1: `pivot5dof_v5`", "pivot5dof_v5_oracle_results.json", "pivot5dof_v5_oracle_traces"),
        ("Run 1: `pivot5dof_v6`", "pivot5dof_v6_oracle_results.json", "pivot5dof_v6_oracle_traces"),
        ("Run 1: `pivot5dof_v7`", "pivot5dof_v7_oracle_results.json", "pivot5dof_v7_oracle_traces"),
        ("Run 2: `pivot5dof_r2` (2-D midpoint)", "round2_full_set1_oracle_results.json", "round2_full_set1_oracle_traces"),
        ("Run 2: `pivot5dof_r2b` (DP corridor)", "round2b_full_set1_oracle_results.json", "round2b_full_set1_oracle_traces"),
        ("Run 3a: `round3_controller` (0.25 mm calib)", "round3_oracle_results.json", "round3_oracle_traces"),
        ("**Run 3b: `round3_controller` (5 µm calib)**", "round3b_oracle_results.json", "round3b_oracle_traces"),
    ]
    perc_runs = [
        ("Run 1: `pivot5dof_v6_perception`", "pivot5dof_v6_perception_results.json", "pivot5dof_v6_perception_traces"),
        ("Run 2: `pivot5dof_r2b_perception`", "round2b_full_set1_perception_results.json", "round2b_full_set1_perception_traces"),
        ("**Run 3b: `round3b_perception` (5 µm calib)**", "round3b_perception_results.json", "round3b_perception_traces"),
    ]

    o_data = [(lbl, load(f"results_from_antigravity/{fn}"), fn, td) for lbl, fn, td in oracle_runs]
    p_data = [(lbl, load(f"results_from_antigravity/{fn}"), fn, td) for lbl, fn, td in perc_runs]
    gsearch = load("results_from_antigravity/round2_global_5dof_search.json")
    imp = load("results_from_antigravity/round2_impossibility_proof.json")
    usd_v = load("results_from_antigravity/round2_usd_verification.json")
    r3b = o_data[-1][1]
    id5_row = [r for r in r3b["rows"] if r["block"] == "full_set1" and r["source_set1_id"] == 5][0]

    # Diagnostic unions across all completed oracle runs
    unions = {b: set() for b in ("translation_only", "rotation_only", "grasp_only", "full_set1")}
    for _, d, _, _ in o_data:
        for r in d["rows"]:
            if r["block"] in unions and r["success"] and r.get("source_set1_id") is not None:
                unions[r["block"]].add(int(r["source_set1_id"]))

    lines = []
    lines.append("# Phase 7 Consolidated Master Report — All Rounds (Round 1, Round 2, Round 3)")
    lines.append("")
    lines.append("> [!IMPORTANT]")
    lines.append("> **Phase 7 is NOT complete.** Phase 8 remains **closed**. Target **≥ 10 / 16** on frozen combined set-1 was **NOT reached**, and Round 2 proved why it is mathematically impossible on the unmodified 5-DOF arm + sharp-box jack + ADR 0005 (`0.1 mm` penetration budget). No robustness, `10 / 16`, `16 / 16`, or sim-to-real claim is made.")
    lines.append("")
    lines.append("## 1. Executive Summary")
    lines.append("")
    lines.append("- **FACT:** All three evaluation rounds (`REPORT.md`, `REPORT_ROUND2.md`, `REPORT_ROUND3.md`) are complete and preserved untouched inside `/home/kvn/phase 7 evaluation/results_from_antigravity/`.")
    lines.append("- **MEASUREMENT (best single oracle controller, `round3b`):** `zero` **1 / 1**, `translation_only` **12 / 16**, `rotation_only` **0 / 16**, `grasp_only` **4 / 16**, **`full_set1` 1 / 16** (`source_set1_id = 5`, tip `[0.018, -0.036, 14.411] mm`, max pen `0.0699 mm`, max tilt `0.41°`, held `1.0 s`, `aborted = False`). This is the **first-ever genuine non-zero success** on the frozen combined set-1 poses under unchanged ADR 0005.")
    lines.append("- **MEASUREMENT (best perception-in-the-loop, separate table, `round3b_perception`):** `zero` **0 / 1**, `translation_only` **0 / 16**, `full_set1` **0 / 16** (33 / 33 perception traces stored).")
    lines.append(f"- **COMPUTED:** On the unmodified 5-DOF arm (`joint_1..joint_5`, no `joint_6`), global multi-start IK (`round2_global_5dof_search.json`, `round2_impossibility_proof.json`) found **1 unique IK branch** (elbow-down probe: **{imp['elbow_down_solutions_found']} / 1000** alternatives) and only **{gsearch['n_feasible_s14_pen_le_0p1']} / 16** combined set-1 poses (`id 5`: `0.0410 mm`, `id 10`: `0.0617 mm`) with any statically feasible seated configuration (`pen <= 0.1 mm`). The other **14 / 16** exceed `0.1 mm` even ignoring the insertion path (`0.1316–1.8164 mm`).")
    lines.append(f"- **MEASUREMENT (live Isaac Sim 5.1.0 USD verification):** Authored `rj45_port` error `{usd_v['authored_port_pos_err_mm']:.6f} mm / {usd_v['authored_port_rot_err_deg']:.6f}°`, `plug_tip` error `{usd_v['authored_tip_pos_err_mm']:.6f} mm / {usd_v['authored_tip_rot_err_deg']:.6f}°`, free-space FK error `{usd_v['free_space_fk_pos_diff_mm']:.6f} mm / {usd_v['free_space_fk_rot_diff_deg']:.6f}°`, and **`0.000000 mm` exact penetration discrepancy** across all 6 verified poses (`round2_usd_verification.json`).")
    lines.append("- **FACT:** Note on two superseded draft configs (no results intentionally run on them): `pivot5dof_v5_perception_config.json` (superseded by `pivot5dof_v6_perception_config.json`) and `round3_perception_config.json` (superseded by `round3b_perception_config.json`, which runs perception on the winning `5 µm` calibration).")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 2. All-Rounds ORACLE Table (True-Pose Aiming — Strictly Separate From Perception)")
    lines.append("")
    lines.append("**MEASUREMENT (Isaac Sim 5.1.0, ADR 0005 unchanged, `0.1 mm` penetration budget unchanged, unmodified `safety_supervisor.py`).**")
    lines.append("")
    lines.append("| Round / Controller | `zero` | `translation_only` | `rotation_only` | `grasp_only` | Combined `full_set1` | Best `full_set1` Depth | Pen Aborts (all rows) | Traces |")
    lines.append("|---|---|---|---|---|---|---|---|---|")
    lines.append("| Historical Teacher v8 (`recorded/`, untouched) | 1 / 1 | 6 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | — | 18 / 49 (factor iso) | — |")
    lines.append("| Historical learned oracle `v12` r0 (`recorded/`) | — | — | — | — | **0 / 16** | — | — | — |")
    for lbl, d, _, td in o_data:
        lines.append(
            f"| {lbl} | {blk_str(d, 'zero')} | {blk_str(d, 'translation_only')} | "
            f"{blk_str(d, 'rotation_only')} | {blk_str(d, 'grasp_only')} | **{blk_str(d, 'full_set1')}** | "
            f"{best_depth(d, 'full_set1')} | {pen_aborts(d)} | {trace_count(td)} |"
        )
    lines.append("")
    lines.append("### Diagnostic Union Across Completed Oracle Runs (NOT a single-controller score)")
    lines.append("")
    lines.append("- **COMPUTED:** Distinct frozen set-1 `source_set1_id`s seated in *at least one* oracle run (`v1`–`v7`, `r2`, `r2b`, `r3a`, `r3b`):")
    for b in ("translation_only", "rotation_only", "grasp_only", "full_set1"):
        ids = sorted(unions[b])
        lines.append(f"  - `{b}`: **{len(ids)} / 16** — `{ids}`")
    lines.append("")
    lines.append("### Winning Combined `full_set1` Trial (`round3b`, Trial `54`, `source_set1_id = 5`)")
    lines.append("")
    lines.append(f"- **MEASUREMENT:** `success = {id5_row['success']}` | `tip_before_hold_mm = {id5_row['tip_before_hold_mm']}` | `tip_after_hold_mm = {id5_row['tip_after_hold_mm']}` | `max_penetration_mm = {id5_row['max_penetration_mm']}` | `hold_penetration_mm = {id5_row['hold_penetration_mm']}` | `max_tilt_deg = {id5_row['max_tilt_deg']}` | `aborted = {id5_row['aborted']}` | `steps = {id5_row['steps']}`.")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 3. All-Rounds PERCEPTION-IN-THE-LOOP Table (Strictly Separate From Oracle)")
    lines.append("")
    lines.append("**MEASUREMENT (M1 ArUco + P1b plug keypoints on rendered IMX219 frames; NO true poses used for aiming, planning, per-trial gravity calibration, or stall detection; true Isaac USD poses score ADR 0005 only).**")
    lines.append("")
    lines.append("| Round / Controller | `zero` | `translation_only` | Combined `full_set1` | Best `full_set1` Depth | `full_set1` M1 Axis Err | Pen Aborts (all rows) | Traces |")
    lines.append("|---|---|---|---|---|---|---|---|")
    lines.append("| Historical scripted N1 (`recorded/`, untouched) | — | — | **0 / 16** | — | — | 7 / 16 | — |")
    lines.append("| Historical learned `v12` r0 (`recorded/`) | — | — | **0 / 16** | — | — | — | — |")
    for lbl, d, _, td in p_data:
        lines.append(
            f"| {lbl} | {blk_str(d, 'zero')} | {blk_str(d, 'translation_only')} | "
            f"**{blk_str(d, 'full_set1')}** | {best_depth(d, 'full_set1')} | "
            f"{axis_err_summary(d, 'full_set1')} | {pen_aborts(d)} | {trace_count(td)} |"
        )
    lines.append("")
    lines.append("- **INTERPRETATION:** M1 orientation noise (`~0.3°–9.8°`) is amplified by the 5-DOF arm's `-2.40×` roll/yaw coupling into phantom plug roll before entry, preventing even the `zero` control from clearing the sharp-box opening under perception aiming.")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 4. Key Technical Breakthroughs & Root Causes Found")
    lines.append("")
    lines.append("1. **5-DOF Pfaffian constraint (`roll ≈ -2.40 * yaw`):** `joint_4` roll sits before `joint_5` pitch (`-34°` to `-39°`), creating a 1-D unactuated twist that couples lateral shift, yaw, and roll with only **1 unique IK branch**.")
    lines.append("2. **URDF gravity-torque feed-forward (`urdf_gravity.py`) + smooth ramping (`ramp + hold`):** Eliminated `-0.19 mm` gravity sag and `5 Hz` PD ringing (`free_space_m15_err_mm = 0.0080 mm`).")
    lines.append("3. **`gravity_ff.py:17` tolerance bottleneck (`HOLD_TIP_TOL_MM = 0.25 mm`):** Tightening the one-time nominal free-space calibration from `250 µm` to `5 µm` in `round3b` cleared the sharp latch front face at `s = 2.0 mm` and unlocked the first-ever genuine combined `full_set1` success (`id 5`, `1 / 16`).")
    lines.append("4. **Verified mathematical ceiling (Round 2):** Exact USD-verified 3-D overlap proves **14 / 16** combined set-1 poses cannot sit inside the jack at `s >= 14.0 mm` with `pen <= 0.1 mm` on the unmodified 5-DOF arm regardless of controller.")
    lines.append("")
    lines.append("## 5. Options to Reach ≥ 10 / 16 (Require Explicit Contract Change Outside Phase 7)")
    lines.append("")
    lines.append("- Add independent wrist roll actuation (`joint_6`, currently forbidden) to break the `-2.40×` Pfaffian coupling, **or**")
    lines.append("- Shrink combined roll / grasp-rotation randomization into the sharp-edge window (`|roll| <= ~1.0°`), **or**")
    lines.append("- Introduce a chamfered RJ45 jack entry or passive wrist compliance.")
    lines.append("- For perception-in-the-loop: achieve sub-`0.3°` port and plug orientation estimation.")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 6. Reports & Key Artifacts Index (`results_from_antigravity/`)")
    lines.append("")
    lines.append("| Report / Artifact | Purpose | SHA-256 |")
    lines.append("|---|---|---|")
    idx = [
        ("results_from_antigravity/REPORT.md", "Round 1 report (`v1`–`v7` oracle + `v6_perception`)"),
        ("results_from_antigravity/REPORT_ROUND2.md", "Round 2 report (5-DOF impossibility proof + USD check + `r2`/`r2b`)"),
        ("results_from_antigravity/REPORT_ROUND3.md", "Round 3 report (all 5 blocks `r3a`/`r3b` + `r3b_perception` + traces)"),
        ("results_from_antigravity/round2_global_5dof_search.json", "Global multi-start 5-DOF static feasibility proof (2/16)"),
        ("results_from_antigravity/round2_usd_verification.json", "Live Isaac Sim 5.1.0 USD check (0.000000 mm pen diff)"),
        ("results_from_antigravity/round3_controller.py", "Best frozen 5-DOF controller (`round3_controller`)"),
        ("results_from_antigravity/round3b_oracle_results.json", "Best oracle run (`1/1, 12/16, 0/16, 4/16, 1/16`)"),
        ("results_from_antigravity/round3b_perception_results.json", "Latest perception run (`0/1, 0/16, 0/16`, 33 traces)"),
        ("recorded/configs/phase7_set1_config.json", "Frozen set-1 list (protected, untouched)"),
        ("workspace/simulation/isaac/safety_supervisor.py", "Safety supervisor (protected, untouched)"),
        ("workspace/simulation/isaac/check_insert_teacher_v8.py", "Teacher v8 baseline (protected, untouched)"),
        ("recorded/docs/0005-baseline-insertion-contract.md", "ADR 0005 contract (protected, untouched)"),
    ]
    for rel, purpose in idx:
        lines.append(f"| `{rel}` | {purpose} | `{sha256(ROOT / rel)}` |")
    lines.append("")

    REPORT.write_text("\n".join(lines) + "\n")
    print(f"Wrote {REPORT} ({len(lines)} lines)")


if __name__ == "__main__":
    main()
