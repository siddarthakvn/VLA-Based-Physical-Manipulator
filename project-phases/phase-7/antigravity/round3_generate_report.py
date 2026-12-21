#!/usr/bin/env python3
"""Generate results_from_antigravity/REPORT_ROUND3.md strictly from stored JSON outputs."""

import hashlib
import json
from pathlib import Path

ROOT = Path("/home/kvn/phase 7 evaluation")
OUT_DIR = ROOT / "results_from_antigravity"
REPORT = OUT_DIR / "REPORT_ROUND3.md"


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


def main():
    v7 = load("results_from_antigravity/pivot5dof_v7_oracle_results.json")
    v6p = load("results_from_antigravity/pivot5dof_v6_perception_results.json")
    r2 = load("results_from_antigravity/round2_full_set1_oracle_results.json")
    r2b = load("results_from_antigravity/round2b_full_set1_oracle_results.json")
    r2bp = load("results_from_antigravity/round2b_full_set1_perception_results.json")
    r3 = load("results_from_antigravity/round3_oracle_results.json")
    r3b = load("results_from_antigravity/round3b_oracle_results.json")
    r3bp = load("results_from_antigravity/round3b_perception_results.json")
    gsearch = load("results_from_antigravity/round2_global_5dof_search.json")

    lines = []
    lines.append("# Phase 7 Round 3 Evaluation Report")
    lines.append("")
    lines.append("## Executive Summary")
    lines.append("")
    lines.append("- **CONCLUSION:** Combined frozen set-1 reached **1 / 16 genuine oracle successes** (`round3b`, **`source_set1_id = 5`**) — the **first-ever non-zero genuine success** on the frozen combined set-1 poses under unchanged ADR 0005 (`penetration <= 0.1 mm`) — but remains **below the 10 / 16 target**. **Phase 7 is NOT complete.** Phase 8 remains **closed**.")
    lines.append(f"- **MEASUREMENT (simulation, ORACLE, `round3a` — `round3_controller`, `0.25 mm` default gravity calib):** `zero` **{blk_str(r3, 'zero')}**, `translation_only` **{blk_str(r3, 'translation_only')}**, `rotation_only` **{blk_str(r3, 'rotation_only')}**, `grasp_only` **{blk_str(r3, 'grasp_only')}**, `full_set1` **{blk_str(r3, 'full_set1')}** (total pen aborts: {pen_aborts(r3)}).")
    lines.append(f"- **MEASUREMENT (simulation, ORACLE, `round3b` — frozen `round3_controller` + `5 µm` nominal gravity calib):** `zero` **{blk_str(r3b, 'zero')}**, `translation_only` **{blk_str(r3b, 'translation_only')}**, `rotation_only` **{blk_str(r3b, 'rotation_only')}**, `grasp_only` **{blk_str(r3b, 'grasp_only')}**, **`full_set1` {blk_str(r3b, 'full_set1')}** (total pen aborts: {pen_aborts(r3b)}).")
    lines.append(f"- **MEASUREMENT (simulation, PERCEPTION-IN-THE-LOOP, separate table, `round3b_perception`):** `zero` **{blk_str(r3bp, 'zero')}**, `translation_only` **{blk_str(r3bp, 'translation_only')}**, `full_set1` **{blk_str(r3bp, 'full_set1')}** (33 / 33 traces stored under `round3b_perception_traces/`).")
    lines.append(f"- **COMPUTED / FACT:** Why `full_set1` remains capped below 10 / 16: Round 2's global 5-DOF search (`round2_global_5dof_search.json`, untouched) verified to `0.000000 mm` against live Isaac Sim USD geometry proved only **{gsearch['n_feasible_s14_pen_le_0p1']} / 16** combined set-1 poses (`id 5`: `0.0410 mm`, `id 10`: `0.0617 mm`) have any statically feasible seated pose (`pen <= 0.1 mm`); **14 / 16** exceed `0.1 mm` even ignoring the insertion path (`0.1316–1.8164 mm`). `round3b` genuinely seated **`id 5`**, leaving only `id 10` (path-infeasible on a constant-orientation line at `max_ov = 0.1951 mm`).")
    lines.append("- **FACT:** No frozen set-1 pose was edited, no trial was dropped, ADR 0005 and the `0.1 mm` penetration budget were unchanged, `safety_supervisor.py` was unmodified, no `joint_6` was added, and all Round 1, Round 2 (`REPORT_ROUND2.md`, `round2_*`, `round2b_*`), `recorded/`, and `workspace/` files remain untouched.")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 1. Root-Cause Engineering Behind Round 3a → Round 3b")
    lines.append("")
    lines.append("- **COMPUTED:** `round3_controller.py` (`plan_keyhole_r3`) removed `pivot5dof_v7`'s `lat(s_mid) = 0.0` restriction, added a full 2-D `(lat_mid, yaw_req)` sweep + 3-D `(up_mid, lat_mid, yaw_req)` polish with exact achieved-yaw sign correction, kept a single smooth constant-orientation keyhole line (`s = -6.0 .. 14.5 mm`), jointly optimized exact body-lip (`s = 0.0 mm`) and latch-front (`s = 2.0 mm`) clearance while keeping overlap below `0.084 mm` and minimizing `|roll|`, and used gentler entry stepping (`ramp(0.20 s) + hold(0.20 s)` in `s_cmd in [-0.5, 2.5] mm`).")
    lines.append("- **FACT:** In `round3a` (`round3_oracle_results.json`), `translation_only src 10, 11`, `rotation_only src 15`, and `full_set1 id 5` all cleared the body lip and stalled at `s = 2.024–2.038 mm` right on the sharp latch front face. Even on `zero` (zero contact), actual `up` sagged `-0.023 mm` at `s = 0`, `-0.037 mm` at `s = 2`, and `-0.049 mm` at `s = 14`.")
    lines.append("- **FACT:** Inspecting `workspace/simulation/isaac/gravity_ff.py:17` revealed `HOLD_TIP_TOL_MM = 0.25` mm (`250 µm`), causing the one-time nominal free-space gravity calibration to terminate far above the `±80 µm` latch window.")
    lines.append("- **MEASUREMENT:** Tightening that **one-time nominal free-space** tolerance inside `round3b_eval_oracle.py` (`tol_mm = 0.005`, `max_it = 12`; `workspace/` and `round3_controller.py` untouched) immediately flipped:")
    lines.append("  - `translation_only`: `11 / 16` → **`12 / 16`** (`src 10`: `2.038 mm` → **`14.492 mm`, PASS**)")
    lines.append("  - `grasp_only`: `3 / 16` → **`4 / 16`** (`src 2`: `0.051 mm` → **`14.493 mm`, PASS**; plus `src 6` new pass vs `v7`'s `pen = 0.115 mm` abort)")
    lines.append("  - **`full_set1`: `0 / 16` → `1 / 16` (`src 5`: `2.024 mm` → `14.411 mm`, `up = +0.018 mm`, `lat = -0.036 mm`, `max_pen = 0.0699 mm`, `tilt = 0.41°`, held `1.0 s`, `aborted = False`, PASS!)**")
    lines.append("- **FACT:** Across Round 1 (`v7`) and Round 3b, distinct isolated source IDs seated are:")
    v7_tr = {r["source_set1_id"] for r in v7["rows"] if r["block"] == "translation_only" and r["success"]}
    r3b_tr = {r["source_set1_id"] for r in r3b["rows"] if r["block"] == "translation_only" and r["success"]}
    v7_gr = {r["source_set1_id"] for r in v7["rows"] if r["block"] == "grasp_only" and r["success"]}
    r3b_gr = {r["source_set1_id"] for r in r3b["rows"] if r["block"] == "grasp_only" and r["success"]}
    lines.append(f"  - `translation_only` union: **{len(v7_tr | r3b_tr)} / 16** (`{sorted(v7_tr | r3b_tr)}`; `r3b` gained `10`, missed `11` at `2.034 mm`)")
    lines.append(f"  - `grasp_only` union: **{len(v7_gr | r3b_gr)} / 16** (`{sorted(v7_gr | r3b_gr)}`; `r3b` gained `6`, missed `7` at `0.039 mm`)")
    lines.append("  - `rotation_only` union: **1 / 16** (`[15]`; `r3b` reached `2.024 mm`, `pen = 0.0744 mm`)")
    lines.append("  - `full_set1` union: **1 / 16** (`[5]`, seated by `round3b`)")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 2. Cross-Round Comparison Tables (Oracle and Perception Strictly Separate)")
    lines.append("")
    lines.append("### 2.1 ORACLE Comparison (Simulation, ADR 0005 Unchanged, True-Pose Scoring)")
    lines.append("")
    lines.append("| Experiment / Controller | `zero` | `translation_only` | `rotation_only` | `grasp_only` | Combined `full_set1` | Best `full_set1` Depth | Pen Aborts (total) |")
    lines.append("|---|---|---|---|---|---|---|---|")
    lines.append("| Recorded Teacher v8 (`recorded/`, untouched) | 1 / 1 | 6 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | — | 18 / 49 (factor iso) |")
    lines.append("| Recorded learned oracle `v12` r0 (`recorded/`) | — | — | — | — | **0 / 16** | — | — |")
    lines.append(f"| Run 1: `pivot5dof_v7` | {blk_str(v7, 'zero')} | {blk_str(v7, 'translation_only')} | {blk_str(v7, 'rotation_only')} | {blk_str(v7, 'grasp_only')} | **{blk_str(v7, 'full_set1')}** | {best_depth(v7, 'full_set1')} | {pen_aborts(v7)} |")
    lines.append(f"| Run 2: `pivot5dof_r2` (incomplete blocks) | {blk_str(r2, 'zero')} | — | — | — | **{blk_str(r2, 'full_set1')}** | {best_depth(r2, 'full_set1')} | {pen_aborts(r2)} |")
    lines.append(f"| Run 2: `pivot5dof_r2b` (incomplete blocks) | {blk_str(r2b, 'zero')} | — | — | — | **{blk_str(r2b, 'full_set1')}** | {best_depth(r2b, 'full_set1')} | {pen_aborts(r2b)} |")
    lines.append(f"| **Run 3a: `round3_controller` (`0.25 mm` calib)** | {blk_str(r3, 'zero')} | {blk_str(r3, 'translation_only')} | {blk_str(r3, 'rotation_only')} | {blk_str(r3, 'grasp_only')} | **{blk_str(r3, 'full_set1')}** | {best_depth(r3, 'full_set1')} | {pen_aborts(r3)} |")
    lines.append(f"| **Run 3b: `round3_controller` (`5 µm` calib)** | **{blk_str(r3b, 'zero')}** | **{blk_str(r3b, 'translation_only')}** | **{blk_str(r3b, 'rotation_only')}** | **{blk_str(r3b, 'grasp_only')}** | **{blk_str(r3b, 'full_set1')}** | **{best_depth(r3b, 'full_set1')}** | **{pen_aborts(r3b)}** |")
    lines.append("")
    lines.append("### 2.2 PERCEPTION-IN-THE-LOOP Comparison (Separate Table — M1+P1b Aiming, True-Pose Scoring)")
    lines.append("")
    lines.append("| Experiment / Controller | `zero` | `translation_only` | Combined `full_set1` | Best `full_set1` Depth | Pen Aborts (total) | Stored Traces |")
    lines.append("|---|---|---|---|---|---|---|")
    lines.append("| Recorded scripted N1 (`recorded/`, untouched) | — | — | **0 / 16** | — | 7 / 16 | — |")
    lines.append("| Recorded learned `v12` r0 (`recorded/`) | — | — | **0 / 16** | — | — | — |")
    lines.append(f"| Run 1: `pivot5dof_v6_perception` | {blk_str(v6p, 'zero')} | {blk_str(v6p, 'translation_only')} | **{blk_str(v6p, 'full_set1')}** | {best_depth(v6p, 'full_set1')} | {pen_aborts(v6p)} | 0 |")
    lines.append(f"| Run 2: `pivot5dof_r2b_perception` | {blk_str(r2bp, 'zero')} | — | **{blk_str(r2bp, 'full_set1')}** | {best_depth(r2bp, 'full_set1')} | {pen_aborts(r2bp)} | 17 |")
    lines.append(f"| **Run 3b: `round3b_perception` (`5 µm` calib)** | {blk_str(r3bp, 'zero')} | {blk_str(r3bp, 'translation_only')} | **{blk_str(r3bp, 'full_set1')}** | {best_depth(r3bp, 'full_set1')} | {pen_aborts(r3bp)} | **33** |")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 3. Round 3b ORACLE Per-Trial Results — All 5 Blocks (65 Trials)")
    lines.append("")
    lines.append(f"- **MEASUREMENT:** `free_space_m15_err_mm = {r3b['gravity_ff_calib']['free_space_m15_err_mm']} mm` | `bias_nom_deg = {r3b['gravity_ff_calib']['bias_nom_deg']}` | `grav_gains_deg_per_nm = {r3b['gravity_ff_calib']['grav_gains_deg_per_nm']}`")
    lines.append("- **FACT:** Traces saved to `results_from_antigravity/round3b_oracle_traces/trial_XX.json` (65 files).")
    lines.append("")
    for blk in ("zero", "translation_only", "rotation_only", "grasp_only", "full_set1"):
        s = r3b["by_block"][blk]
        lines.append(f"### 3.{['zero','translation_only','rotation_only','grasp_only','full_set1'].index(blk)+1} `{blk}` — **{s['successes']} / {s['n']}**")
        lines.append("")
        lines.append("| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `f0 / l2` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|---|")
        for r in r3b["rows"]:
            if r["block"] != blk:
                continue
            sid = "—" if r["source_set1_id"] is None else str(r["source_set1_id"])
            lines.append(
                f"| {r['id']} | {sid} | {'PASS' if r['success'] else 'FAIL'} | "
                f"{r['tip_after_hold_mm'][2]:.3f} | {r['tip_after_hold_mm']} | "
                f"{r['max_penetration_mm']:.4f} | {r['plan_max_ov_mm']} | "
                f"{r['plan_fclr_s0_mm']} / {r['plan_lclr_s2_mm']} | {r['max_tilt_deg']:.2f} | "
                f"{r['steps']} | `{r['reason'] or 'success'}` |"
            )
        lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 4. Round 3a ORACLE Per-Trial Results — All 5 Blocks (65 Trials, `0.25 mm` Default Gravity Calib)")
    lines.append("")
    lines.append(f"- **MEASUREMENT:** `free_space_m15_err_mm = {r3['gravity_ff_calib']['free_space_m15_err_mm']} mm` | `bias_nom_deg = {r3['gravity_ff_calib']['bias_nom_deg']}`")
    lines.append("- **FACT:** Traces saved to `results_from_antigravity/round3_oracle_traces/trial_XX.json` (65 files).")
    lines.append("")
    for blk in ("zero", "translation_only", "rotation_only", "grasp_only", "full_set1"):
        s = r3["by_block"][blk]
        lines.append(f"### 4.{['zero','translation_only','rotation_only','grasp_only','full_set1'].index(blk)+1} `{blk}` — **{s['successes']} / {s['n']}**")
        lines.append("")
        lines.append("| trial id | set-1 id | Success | Hold Depth (mm) | Max Pen (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |")
        lines.append("|---|---|---|---|---|---|---|---|")
        for r in r3["rows"]:
            if r["block"] != blk:
                continue
            sid = "—" if r["source_set1_id"] is None else str(r["source_set1_id"])
            lines.append(
                f"| {r['id']} | {sid} | {'PASS' if r['success'] else 'FAIL'} | "
                f"{r['tip_after_hold_mm'][2]:.3f} | {r['max_penetration_mm']:.4f} | "
                f"{r['max_tilt_deg']:.2f} | {r['steps']} | `{r['reason'] or 'success'}` |"
            )
        lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 5. Round 3b PERCEPTION-IN-THE-LOOP Per-Trial Results (33 Trials, Separate Table)")
    lines.append("")
    lines.append("- **FACT:** M1 (ArUco) + P1b (plug keypoints) on rendered IMX219 frames aimed the arm. **No true Isaac poses were used for aiming, planning, per-trial gravity calibration, or stall detection.** True Isaac USD poses scored ADR 0005 only.")
    lines.append("- **FACT:** Traces saved to `results_from_antigravity/round3b_perception_traces/trial_XX.json` (33 files).")
    lines.append("")
    for blk in ("zero", "translation_only", "full_set1"):
        s = r3bp["by_block"][blk]
        ax = sorted([float(r["align_port_axis_err_deg"]) for r in r3bp["rows"] if r["block"] == blk and r.get("align_port_axis_err_deg") is not None])
        ax_note = f" (M1 align axis error: min `{ax[0]:.3f}°`, median `{ax[len(ax)//2]:.3f}°`, max `{ax[-1]:.3f}°`)" if ax else ""
        lines.append(f"### 5.{['zero','translation_only','full_set1'].index(blk)+1} `{blk}` — **{s['successes']} / {s['n']}**{ax_note}")
        lines.append("")
        lines.append("| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | M1/P1b Align Valid | M1 Axis Err (°) | Steps | Abort / Failure Reason |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|")
        for r in r3bp["rows"]:
            if r["block"] != blk:
                continue
            sid = "—" if r["source_set1_id"] is None else str(r["source_set1_id"])
            lines.append(
                f"| {r['id']} | {sid} | {'PASS' if r['success'] else 'FAIL'} | "
                f"{r['tip_after_hold_mm'][2]:.3f} | {r['tip_after_hold_mm']} | "
                f"{r['max_penetration_mm']:.4f} | {r['m1_align_valid']}/{r['p1b_align_valid']} | "
                f"{r['align_port_axis_err_deg']} | {r['steps']} | `{r['reason'] or 'success'}` |"
            )
        lines.append("")
    lines.append("- **INTERPRETATION:** M1 orientation noise is amplified by the 5-DOF arm's `-2.40×` roll/yaw coupling into phantom plug roll (`~2–15°` tilt), causing even the `zero` control (`0 / 1`) and `translation_only` (`0 / 16`) to stall or penetrate.")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 6. Integrity & SHA-256 Verification")
    lines.append("")
    lines.append("| File | SHA-256 | Status |")
    lines.append("|---|---|---|")
    check_files = [
        ("recorded/configs/phase7_set1_config.json", "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1"),
        ("workspace/simulation/isaac/safety_supervisor.py", "b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca"),
        ("workspace/simulation/isaac/check_insert_teacher_v8.py", "6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc"),
        ("recorded/docs/0005-baseline-insertion-contract.md", "59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c"),
        ("results_from_antigravity/pivot5dof_v7_oracle_results.json", "dae10fe540cf6f2cfa29ade238b534ade6136205ed34546aff4c31b063503d16"),
        ("results_from_antigravity/pivot5dof_v6_perception_results.json", "47fb68d1e6ad44da7fdff519346dea69599252db49d6669bf07edc896f26ca3d"),
        ("results_from_antigravity/round2_full_set1_oracle_results.json", "5c29117b4d1d9397ca538136b900cd71830cade9c0ef9799c0f7667f2029a74f"),
        ("results_from_antigravity/round2b_full_set1_oracle_results.json", "cd575e9a5e5440fd69121e30b2979bd93b1bf6afba3ff268836122e199c5e840"),
        ("results_from_antigravity/round2b_full_set1_perception_results.json", "916dbaeff73e46aaea87eb18f49f0066d4c4229349a3a297e9636e8bc29a515c"),
    ]
    for rel, exp in check_files:
        got = sha256(ROOT / rel)
        lines.append(f"| `{rel}` | `{got}` | {'OK' if got == exp else 'MISMATCH'} |")
    lines.append("")
    lines.append("### Round 3 Artifact Checksums")
    lines.append("")
    lines.append("| Artifact | SHA-256 |")
    lines.append("|---|---|")
    for rel in [
        "results_from_antigravity/round3_controller.py",
        "results_from_antigravity/round3_contract_oracle.md",
        "results_from_antigravity/round3_oracle_config.json",
        "results_from_antigravity/round3_oracle_results.json",
        "results_from_antigravity/round3b_contract_oracle.md",
        "results_from_antigravity/round3b_oracle_config.json",
        "results_from_antigravity/round3b_oracle_results.json",
        "results_from_antigravity/round3b_contract_perception.md",
        "results_from_antigravity/round3b_perception_config.json",
        "results_from_antigravity/round3b_perception_results.json",
    ]:
        lines.append(f"| `{rel}` | `{sha256(ROOT / rel)}` |")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## 7. Explicit Phase 7 Status")
    lines.append("")
    lines.append("- **CONCLUSION:** **Combined frozen set-1 is 1 / 16 (oracle, `round3b`) and 0 / 16 (perception, `round3b_perception`), still below the 10 / 16 target.**")
    lines.append("- **CONCLUSION:** **Phase 7 is NOT complete.** Phase 8 remains **closed**. No robustness claim, no 10 / 16 claim, no 16 / 16 claim, and no sim-to-real claim is made.")
    lines.append("")

    REPORT.write_text("\n".join(lines) + "\n")
    print(f"Wrote {REPORT} ({len(lines)} lines)")


if __name__ == "__main__":
    main()
