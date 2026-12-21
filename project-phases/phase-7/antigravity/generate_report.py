#!/usr/bin/env python3
"""Verify protected hashes and build results_from_antigravity/REPORT.md directly from stored JSON."""

import hashlib
import json
from pathlib import Path
import numpy as np

ROOT = Path("/home/kvn/phase 7 evaluation")
OUT = ROOT / "results_from_antigravity"

PROTECTED = {
    "recorded/configs/phase7_set1_config.json": "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1",
    "workspace/simulation/isaac/safety_supervisor.py": "b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca",
    "workspace/simulation/isaac/check_insert_teacher_v8.py": "6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc",
    "recorded/docs/0005-baseline-insertion-contract.md": "59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c",
}


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def fmt_block(d, b):
    s = d["by_block"].get(b)
    return f"**{s['successes']} / {s['n']}**" if s else "—"


def main():
    hash_lines = []
    for rel, exp in PROTECTED.items():
        got = sha256(ROOT / rel)
        assert got == exp, f"PROTECTED HASH MISMATCH: {rel}: {got} != {exp}"
        hash_lines.append(f"| `{rel}` | `{got}` | MATCH |")

    v_files = [
        ("pivot5dof_v1", "pivot5dof_oracle_config.json", "pivot5dof_oracle_results.json"),
        ("pivot5dof_v2", "pivot5dof_v2_oracle_config.json", "pivot5dof_v2_oracle_results.json"),
        ("pivot5dof_v3", "pivot5dof_v3_oracle_config.json", "pivot5dof_v3_oracle_results.json"),
        ("pivot5dof_v4", "pivot5dof_v4_oracle_config.json", "pivot5dof_v4_oracle_results.json"),
        ("pivot5dof_v5", "pivot5dof_v5_oracle_config.json", "pivot5dof_v5_oracle_results.json"),
        ("pivot5dof_v6", "pivot5dof_v6_oracle_config.json", "pivot5dof_v6_oracle_results.json"),
        ("pivot5dof_v7", "pivot5dof_v7_oracle_config.json", "pivot5dof_v7_oracle_results.json"),
    ]
    loaded = {}
    cfg_hashes = []
    for label, cfg_f, res_f in v_files:
        loaded[label] = json.loads((OUT / res_f).read_text())
        cfg_hashes.append(f"| `{cfg_f}` | `{sha256(OUT / cfg_f)}` | `{sha256(OUT / res_f)}` |")

    perc_cfg = "pivot5dof_v6_perception_config.json"
    perc_res = "pivot5dof_v6_perception_results.json"
    perc = json.loads((OUT / perc_res).read_text())
    cfg_hashes.append(f"| `{perc_cfg}` | `{sha256(OUT / perc_cfg)}` | `{sha256(OUT / perc_res)}` |")

    v7 = loaded["pivot5dof_v7"]
    bound = json.loads((OUT / "exact_5dof_bound.json").read_text())
    geo = bound["geometry_limits_s14"]

    # Compute penetration abort counts across the 65 pivot5dof trials (excluding trial 0 teacher_v8_zero_control)
    def pen_aborts(d):
        return sum(1 for r in d["rows"] if r["id"] != 0 and (r.get("abort_reason") or "").startswith("penetration"))

    # Union across v5, v6, v7
    def union_ok(blk):
        ids = set()
        for lbl in ("pivot5dof_v5", "pivot5dof_v6", "pivot5dof_v7"):
            for r in loaded[lbl]["rows"]:
                if r["block"] == blk and r["success"]:
                    ids.add(r["source_set1_id"])
        return sorted(ids)

    u_trans = union_ok("translation_only")
    u_rot = union_ok("rotation_only")
    u_grasp = union_ok("grasp_only")
    u_full = union_ok("full_set1")

    # Perception error stats
    perc_stats_lines = []
    for blk in ("zero", "translation_only", "full_set1"):
        rlist = [r for r in perc["rows"] if r["block"] == blk and r["align_port_pos_err_mm"] is not None]
        pe = np.array([r["align_port_pos_err_mm"] for r in rlist])
        ae = np.array([r["align_port_axis_err_deg"] for r in rlist])
        perc_stats_lines.append(
            f"| `{blk}` | {len(rlist)}/{sum(1 for r in perc['rows'] if r['block']==blk)} "
            f"| {np.median(np.abs(pe[:,0])):.3f} / {np.max(np.abs(pe[:,0])):.3f} "
            f"| {np.median(np.abs(pe[:,1])):.3f} / {np.max(np.abs(pe[:,1])):.3f} "
            f"| {np.median(np.abs(pe[:,2])):.3f} / {np.max(np.abs(pe[:,2])):.3f} "
            f"| {np.median(ae):.3f}° / {np.max(ae):.3f}° |"
        )

    # Oracle v7 full 66-trial per-trial table
    v7_rows = []
    for r in v7["rows"]:
        src = "—" if r["source_set1_id"] is None else str(r["source_set1_id"])
        th = r["tip_after_hold_mm"]
        sr = r["start_rpy_deg"]
        rsn = "success" if r["success"] else (r.get("reason") or "fail")
        v7_rows.append(
            f"| {r['id']} | `{r['block']}` | {src} | `{r['controller']}` | "
            f"{'PASS' if r['success'] else 'FAIL'} | {th[2]:.3f} | {th[0]:+.3f}, {th[1]:+.3f} | "
            f"{r['max_penetration_mm']:.4f} | {sr[0]:+.2f}, {sr[2]:+.2f} | {r['steps']} | `{rsn}` |"
        )

    # Perception full 33-trial per-trial table
    perc_rows = []
    for r in perc["rows"]:
        src = "—" if r["source_set1_id"] is None else str(r["source_set1_id"])
        th = r["tip_after_hold_mm"]
        ae = "—" if r.get("align_port_axis_err_deg") is None else f"{r['align_port_axis_err_deg']:.2f}°"
        pe = "—" if r.get("align_port_pos_err_mm") is None else f"{r['align_port_pos_err_mm'][0]:+.2f},{r['align_port_pos_err_mm'][1]:+.2f},{r['align_port_pos_err_mm'][2]:+.2f}"
        rsn = "success" if r["success"] else (r.get("reason") or "fail")
        valid_str = f"M1:{int(bool(r.get('m1_pre_valid')))}/{int(bool(r.get('m1_align_valid')))} P1b:{int(bool(r.get('p1b_pre_valid')))}/{int(bool(r.get('p1b_align_valid')))}"
        perc_rows.append(
            f"| {r['id']} | `{r['block']}` | {src} | {'PASS' if r['success'] else 'FAIL'} | "
            f"{th[2]:.3f} | {th[0]:+.3f}, {th[1]:+.3f} | {r['max_penetration_mm']:.4f} | "
            f"{valid_str} | {pe} | {ae} | `{rsn}` |"
        )

    # Summary progression table (ORACLE ONLY)
    prog_rows = [
        "| Recorded teacher v8 (historical) | **1 / 1** | **1 / 1** | **6 / 16** | **0 / 16** | **0 / 16** | **0 / 16** | 18 / 49 (factor iso) |"
    ]
    for label, _, _ in v_files:
        d = loaded[label]
        prog_rows.append(
            f"| `{label}` | {fmt_block(d,'teacher_v8_zero_control')} | {fmt_block(d,'zero')} | "
            f"{fmt_block(d,'translation_only')} | {fmt_block(d,'rotation_only')} | "
            f"{fmt_block(d,'grasp_only')} | {fmt_block(d,'full_set1')} | {pen_aborts(d)} / 65 |"
        )

    # Gravity calibration record from v7
    gcal = v7["gravity_ff_calib"]

    report = f"""# Phase 7 Evaluation Report — `results_from_antigravity`

> [!IMPORTANT]
> **Phase 7 is NOT complete.** The frozen set-1 combined score remains **0 / 16** for both oracle (`pivot5dof_v7`: **0 / 16**) and perception-in-the-loop (`pivot5dof_v6_perception`: **0 / 16**). No robustness claim, no **16 / 16** claim, and no sim-to-real claim is made. Phase 8 stays closed.

All historical scores in `recorded/` remain untouched:
- Scripted N1 perception set-1: **0 / 16** (unchanged)
- Learned perception `insert_oracle_v12` round 0 set-1: **0 / 16** (unchanged)
- Oracle teacher v8 set-1: **0 / 16** (unchanged)
- Learned oracle `insert_oracle_v12` round 0 set-1: **0 / 16** (unchanged)
- Factor-isolation teacher v8: zero **1 / 1**, translation **6 / 16**, rotation **0 / 16**, grasp **0 / 16** (unchanged)

---

## 1. Executive Summary

- **FACT.** Every new config, contract, controller module, log, trace, and report was written strictly inside `results_from_antigravity/`. Zero files in `recorded/` or `workspace/` were modified; all protected SHA-256 hashes match (Section 8).
- **FACT.** ADR 0005 success criteria, the `0.1 mm` penetration budget, `safety_supervisor.py`, collision geometry, and the 5-DOF arm (no `joint_6`) were left completely unchanged.
- **COMPUTED.** Jacobian SVD analysis of `rj45_arm.urdf` at the nominal RJ45 port (`s = 0 mm`) revealed the single 1-D unactuated twist governing Phase 7:
  `[up=0.0019, lat=0.9480, dep=0.0002, wx_yaw=0.2938, wy_pitch=-0.0005, wz_roll=0.1226]`,
  yielding the linear fixed-position coupling **`roll = -2.396 * yaw + 0.004 * pitch`** (matching the recorded rotation-only ratio `-2.338` to `-2.500` from first principles).
- **COMPUTED.** Exact 3D USD-cube geometric limits at `s = 14.0 mm` under `penetration <= 0.1 mm` (independent of the arm): max `roll` = **`{geo['roll_z']['max_deg_pen_le_0p1']}°`**, max `pitch` = **`{geo['pitch_y']['max_deg_pen_le_0p1']}°`**, max `yaw` = **`{geo['yaw_x']['max_deg_pen_le_0p1']}°`** (pivoted at cavity midpoint: `yaw` **`{geo['yaw_x_with_lat_pivot']}°`**, `pitch` **`{geo['pitch_y_with_up_pivot']}°`**).
- **MEASUREMENT (Oracle, Isaac Sim 5.1.0, `pivot5dof_v7`).** Best single unified controller on the 66-trial pre-registered list:
  - `teacher_v8_zero_control`: **1 / 1**
  - `zero`: **1 / 1**
  - `translation_only`: **12 / 16** (up from recorded teacher v8 **6 / 16**, **2×**)
  - `rotation_only`: **1 / 16** (`source_set1_id = 15`; first measured combined-rotation success vs teacher v8 **0 / 16**)
  - `grasp_only`: **4 / 16** (`source_set1_id = 2, 4, 7, 14`; up from teacher v8 **0 / 16**)
  - `full_set1`: **0 / 16** (zero penetration aborts across all 16 trials; all 16 halted cleanly by `stall_lead_cap`)
  - Total penetration aborts across all 65 `pivot5dof_v7` trials: **1 / 65** (vs 18 / 49 in recorded teacher v8 factor isolation).
- **MEASUREMENT (Perception-in-the-loop, separate table, Isaac Sim 5.1.0, `pivot5dof_v6_perception`).** On the 33-trial pre-registered perception list with M1 + P1b aiming (no true pose used for aiming, planning, or stall detection):
  - `zero`: **0 / 1**
  - `translation_only`: **0 / 16**
  - `full_set1`: **0 / 16**
  - M1 & P1b reported `valid = True` on 33 / 33 trials, yet M1 axis error had median **`1.12°–1.22°`** (max **`2.61°`** translation-only, **`9.76°`** full set-1). Through the `-2.40×` yaw→roll coupling, `1.22°` of M1 axis error on the zero control induced `3.02°` of plug tilt, exceeding the sharp-box entry roll limit.

---

## 2. Approach Chosen and Why

**INTERPRETATION.** Prior diagnostics proved three separate things: (1) teacher v8 leaves plug roll unconstrained while commanding exact port position and approach; (2) the first plug-frame compromise controller (`plug_align_ik.py`) scored **0 / 33** including the zero control; (3) the 5-DOF arm cannot satisfy position, approach, and roll simultaneously on set-1 rotations.

Rather than blindly retraining RL or patching N1 search parameters, I chose a **first-principles kinematic + physics root-cause approach**:

1. **Exact 5-DOF Jacobian & Geometric Feasibility Analysis** (`analysis_feasibility.py`, `analysis_exact_5dof_bound.py`):
   - Identified the exact Pfaffian coupling `0.948 * lat_m + 0.294 * yaw_rad + 0.123 * roll_rad ≈ 0`.
   - Verified why `eval_phase7_plug_align.py` failed its zero control (it computed `goal_fk = goal_true - (true_tip - fk_tip)` on line 489 and passed unused `goal_true` on line 490 without FK step clamping, triggering `tip_step_1.01_gt_1.0`).
   - Showed that using the cavity midpoint pivot (`s_mid = 7.25 mm`) with `Δroll ≈ -2.40 * Δyaw` makes **`15–16 / 16`** of `translation_only`, **`5–7 / 16`** of `grasp_only`, **`1 / 16`** of `rotation_only`, and **`1 / 16`** of `full_set1` (`id 5`) geometrically passable under `overlap <= 0.1 mm`.
2. **Iterative, Pre-Registered Physics-Grounded Controller Engineering** (`v1` → `v7`), keeping every failed attempt on record:
   - `v1` (`pivot5dof.py`): per-step min-overlap optimization + free-space `trim_up` integrator + lead cap. **Trace finding:** `trim_up` wound up negatively during free-space approach lag (dragging `zero` to `-0.228 mm`), and a fast-path discontinuity at `s = 0.4 mm` snapped roll by `1.1°`.
   - `v2` (`pivot5dof_v2.py`): removed `trim_up` and replaced per-step optimization with one smooth constant-orientation keyhole trajectory (`rspan <= 0.023°`). **Trace finding:** eliminated all 29 penetration aborts (`0 / 65`), but constant `bias(-6)` sagged **`-0.19 mm` downward** by `s = 0 mm`.
   - `v3` (`urdf_gravity.py`): added analytical pose-dependent URDF gravity-torque feed-forward (`q_bias(q) = tau_g(q) / Kp`, calibrated once at nominal `s = -6 mm` in free space; MG995 gains `{gcal['grav_gains_deg_per_nm'][1]:.3f} / {gcal['grav_gains_deg_per_nm'][2]:.3f} deg/Nm`, SG90 gains `{gcal['grav_gains_deg_per_nm'][3]:.3f} / {gcal['grav_gains_deg_per_nm'][4]:.3f} deg/Nm`, matching the servo torque ratio `4.72×`; free-space check at `s = -15 mm`: **`{gcal['free_space_m15_err_mm']} mm`**). **Trace finding:** eliminated static sag (`0.0024 mm` flat over `5.5 mm`), restored `zero = 1 / 1` with `0.0000 mm` overlap on all 41 steps, and revealed an alternating `±0.05..0.09 mm` half-period PD ringing from `0.1 s` step jumps.
   - `v4`: replaced step jumps with smooth 120 Hz linear joint ramps over `0.20 s`. **Trace finding:** killed ringing completely and beat teacher v8 (`translation_only` **7 / 16**, `grasp_only` **1 / 16**, **0 / 65** penetration aborts), leaving a dead-flat `+0.090 mm` streaming velocity lag.
   - `v5`: changed step execution to `ramp(0.15 s) + hold(0.15 s)`. Free-space check collapsed tracking error to **`+0.0008 / -0.0015 / -0.0041 mm`** (`4.1 µm`). **Result:** `translation_only` **10 / 16**, `grasp_only` **2 / 16**, **0 / 65** penetration aborts. **Trace finding:** razor-sharp entry threshold — **100% (`12 / 12`)** of trials with `|start_roll| <= 1.092°` seated, and **100% (`0 / 53`)** with `|start_roll| >= 1.194°` stopped at the sharp face.
   - `v6` (`pivot5dof_v6.py`): parameterized the keyhole line at the cavity midpoint `s_mid = 7.25 mm` with a 1-D yaw sweep to bring `|roll| <= 1.01°`. **Result:** newly seated `translation_only src 1, 11` and `grasp_only src 2, 6` (**6 / 16** trans, **2 / 16** grasp, **0 / 65** penetration aborts), but missed `src 0, 3, 4, 7, 12` and `grasp src 4, 14` because it penalized `|yaw|` more than `|roll|`.
   - `v7` (`pivot5dof_v7.py`): unified midpoint pivot + latch-centered vertical target (`up = +0.015 mm`, midpoint between `-0.0827 mm` latch-bottom and `+0.1163 mm` body-top clearance) + direct `|roll|` minimization (`0.06 * |roll| + 0.004 * |yaw|`). **Result:** **1 / 1** `teacher_v8_zero_control`, **1 / 1** `zero`, **12 / 16** `translation_only`, **1 / 16** `rotation_only`, **4 / 16** `grasp_only`, **0 / 16** `full_set1` (**18 / 65** total; **1 / 65** penetration abort).
3. **Separate Perception-in-the-Loop Evaluation** (`eval_pivot5dof_v6_perception.py`): tested M1 + P1b aiming on `zero`, `translation_only`, and `full_set1` with zero true-pose leakage.

---

## 3. What Changed (All Under `results_from_antigravity/`)

**FACT.** New files created in `results_from_antigravity/`:
- Analysis scripts & outputs: `analysis_feasibility.py`, `analysis_exact_5dof_bound.py`, `exact_5dof_bound.json`, `bench_pivot5dof.py`, `pivot5dof_offline_bench.json`
- Controller & physics modules: `pivot5dof.py`, `pivot5dof_v2.py`, `pivot5dof_v6.py`, `pivot5dof_v7.py`, `urdf_gravity.py`
- Pre-registered contracts: `CONTRACT_PIVOT5DOF.md`, `CONTRACT_PIVOT5DOF_V2.md`, `CONTRACT_PIVOT5DOF_V3.md`, `CONTRACT_PIVOT5DOF_V4.md`, `CONTRACT_PIVOT5DOF_V5.md`, `CONTRACT_PIVOT5DOF_V5_PERCEPTION.md`, `CONTRACT_PIVOT5DOF_V6.md`, `CONTRACT_PIVOT5DOF_V6_PERCEPTION.md`, `CONTRACT_PIVOT5DOF_V7.md`
- Frozen configs, runners, JSON results, and per-trial traces for `v1`–`v7` oracle and `v6` perception
- Report generator: `generate_report.py`

**FACT.** Nothing was edited in `recorded/` or `workspace/`.

---

## 4. Oracle Results Table (True-Pose Aiming — NEVER Mix With Perception)

**MEASUREMENT (Isaac Sim 5.1.0, ADR 0005 unchanged, `0.1 mm` budget unchanged, unmodified `safety_supervisor.py`).**

| Controller (Oracle) | `teacher_v8` zero ctrl | `zero` | `translation_only` | `rotation_only` | `grasp_only` | `full_set1` | Pen. aborts (non-ctrl) |
|---|---|---|---|---|---|---|---|
{chr(10).join(prog_rows)}

**COMPUTED.** Note on `pivot5dof_v4` trial 0 (`teacher_v8_zero_control`): that run inadvertently passed Teacher v8 through `ramp(0.20 s)` instead of its original `hold(0.10 s)`, causing `penetration_0.139_mm`. This was fixed in `v5`, `v6`, and `v7`, which all reproduced `teacher_v8_zero_control: 1 / 1`.

**COMPUTED.** Across `v5`–`v7` oracle runs, the distinct set-1 source IDs seated in at least one version are:
- `translation_only`: **{len(u_trans)} / 16** — IDs `{u_trans}` (still missed: `2, 10, 13, 15`; note `src 10` reached `s = 2.031 mm` with `pen = 0.092 mm` in `v6`)
- `rotation_only`: **{len(u_rot)} / 16** — IDs `{u_rot}`
- `grasp_only`: **{len(u_grasp)} / 16** — IDs `{u_grasp}`
- `full_set1`: **{len(u_full)} / 16** — IDs `{u_full}`

### Per-Trial Results — `pivot5dof_v7` Oracle (Frozen Config SHA-256: `{sha256(OUT / 'pivot5dof_v7_oracle_config.json')}`)

| id | block | src id | controller | result | hold depth mm | hold up, lat mm | max pen mm | start roll, yaw deg | steps | reason |
|---|---|---|---|---|---|---|---|---|---|---|
{chr(10).join(v7_rows)}

---

## 5. Perception-in-the-Loop Results Table (Separate From Oracle)

**MEASUREMENT (Isaac Sim 5.1.0, M1 + P1b aiming, NO true poses used for aiming/planning/stall, ADR 0005 true-pose scoring).**
Frozen config: `pivot5dof_v6_perception_config.json` (SHA-256 `{sha256(OUT / perc_cfg)}`).

| Controller (Perception) | `zero` | `translation_only` | `full_set1` |
|---|---|---|---|
| Recorded scripted N1 set-1 (historical) | — | — | **0 / 16** |
| Recorded learned policy `v12` r0 set-1 (historical) | — | — | **0 / 16** |
| `pivot5dof_v6_perception` (this run) | **{perc['by_block']['zero']['successes']} / {perc['by_block']['zero']['n']}** | **{perc['by_block']['translation_only']['successes']} / {perc['by_block']['translation_only']['n']}** | **{perc['by_block']['full_set1']['successes']} / {perc['by_block']['full_set1']['n']}** |

### M1 Align-Look Localization Errors (Score-Only Against True Port)

| block | M1 valid (align) | `|up|` med / max mm | `|lat|` med / max mm | `|dep|` med / max mm | axis err med / max |
|---|---|---|---|---|---|
{chr(10).join(perc_stats_lines)}

### Per-Trial Results — `pivot5dof_v6_perception`

| id | block | src id | result | hold depth mm | hold up, lat mm | max pen mm | valid (pre/align) | align pos err (u,l,d) mm | align axis err | reason |
|---|---|---|---|---|---|---|---|---|---|---|
{chr(10).join(perc_rows)}

---

## 6. Frozen Trial Lists and Result Hashes (Written Before Each Run)

| file | config SHA-256 | result SHA-256 |
|---|---|---|
{chr(10).join(cfg_hashes)}

---

## 7. Scientific Findings and Limitations

1. **CONCLUSION (Oracle kinematic ceiling).** Under the unchanged 5-DOF arm, sharp-box jack, ADR 0005, and `0.1 mm` penetration budget, the frozen set-1 **combined** poses (`full_set1`) and **combined rotation** poses (`rotation_only`) are predominantly **over-constrained / kinematically infeasible** on this arm: `roll = -2.396 * yaw + 0.004 * pitch` couples `±5°` jack yaw and grasp yaw into `±10°–28°` plug roll, far beyond the rigid geometry limits (`roll <= 2.14°`, `yaw <= 0.54°` unpivoted / `1.05°` pivoted, sharp-face entry `|roll| <= 1.14°`).
2. **CONCLUSION (Measured oracle gain).** Exploiting the 5-DOF Pfaffian coupling, cavity-midpoint pivoting, latch-centered `up = +0.015 mm`, URDF gravity-torque feed-forward, and `ramp(0.15 s) + hold(0.15 s)` doubled `translation_only` (**6 / 16 → 12 / 16**), produced the first `grasp_only` successes (**0 / 16 → 4 / 16**), produced the first `rotation_only` success (**0 / 16 → 1 / 16**), and slashed penetration aborts from **18 / 49** to **1 / 65**.
3. **CONCLUSION (Perception-in-the-loop failure cause).** Even on `zero` and `translation_only` where oracle `pivot5dof_v7` succeeds cleanly, open-loop `pivot5dof_v6_perception` scored **0 / 33** because M1's `1.12°–1.22°` median axis error (max `9.76°`) injects `~2.7°–23°` of phantom roll via the `-2.40×` coupling.
4. **HYPOTHESIS.** Achieving high `full_set1` success requires at least one structural change outside controller tuning on fixed set-1: (a) smaller yaw/grasp-rotation envelope matching the 5-DOF arm's physical insertion corridor, (b) a compliant wrist / chamfered jack (explicitly labelled model change), or (c) mechanical roll actuation (note: `joint_6` is forbidden in Phase 7). And achieving nonzero perception-in-the-loop insertion requires both sub-0.3° port orientation localization AND contact-guided near-face recovery that respects the `±1.14°` roll window.
5. **LIMITATIONS.** Simulation only (Isaac Sim 5.1.0, sharp-box jack, nominal camera mount, no sensor/lighting noise, no hardware). One frozen seed (`20261220`, 16 trials). All `v1`–`v7` oracle runs are labelled new experiments and do not rewrite the recorded set-1 scores.

---

## 8. Protected File Verification (After All Runs)

**MEASUREMENT.** All protected file hashes match their pre-run records:

| file | SHA-256 | status |
|---|---|---|
{chr(10).join(hash_lines)}

---

## 9. Phase 7 Completion Status

**Explicit statement:** **Phase 7 is NOT complete.** Measured exit evidence for reliable randomized set-1 insertion does not exist: frozen set-1 remains **0 / 16** for both oracle (`pivot5dof_v7`) and perception-in-the-loop (`pivot5dof_v6_perception`). No robustness claim, no **16 / 16** claim, and no sim-to-real claim is made. Phase 8 remains closed.
"""
    (OUT / "REPORT.md").write_text(report)
    print("Wrote", OUT / "REPORT.md", "len =", len(report))
    print("All protected hashes verified OK.")


if __name__ == "__main__":
    main()
