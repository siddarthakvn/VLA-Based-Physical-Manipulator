# Pre-Registered Contract: `pivot5dof_v1` Oracle Evaluation

**Written before any Isaac Sim run of `pivot5dof_v1`.**

## 1. Purpose and Scope
This contract defines a **new labelled simulation experiment** testing the `pivot5dof_v1` oracle controller (`results_from_antigravity/pivot5dof.py`) on the exact frozen Phase 7 set-1 pose values (`recorded/configs/phase7_set1_config.json`, SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`).

This experiment **does not** modify or rewrite any historical score:
- Scripted N1 perception set-1: **0 / 16** (unchanged)
- Learned perception `insert_oracle_v12` round 0 set-1: **0 / 16** (unchanged)
- Oracle teacher v8 set-1: **0 / 16** (unchanged)
- Learned oracle `insert_oracle_v12` round 0 set-1: **0 / 16** (unchanged)
- Factor-isolation teacher v8: zero **1 / 1**, translation **6 / 16**, rotation **0 / 16**, grasp **0 / 16** (unchanged)

This run is **ORACLE** (true Isaac port pose and true plug tip pose aim the controller). It must never be reported as a perception-in-the-loop score.

## 2. Success Definition and Safety (Unchanged)
- ADR 0005 success criteria, unchanged:
  - `tip_after_hold_mm[2] >= 14.0` mm
  - `|tip_after_hold_mm[0]| <= 0.5` mm and `|tip_after_hold_mm[1]| <= 0.5` mm
  - Gravity hold `1.0` s: `(tip_before_hold_mm[2] - tip_after_hold_mm[2]) <= 1.0` mm and still inside depth/centre bounds
  - `safety_supervisor` (`workspace/simulation/isaac/safety_supervisor.py`, SHA-256 `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca`) never aborted
  - `penetration_mm <= 0.1` mm (exact cube-frame overlap from `phase7_scene.penetration_mm`)
- Every trial is scored from true Isaac USD prim poses.
- Every joint command passes the unmodified `SafetySupervisor.check(...)`.
- No failed trial may be dropped after scoring.

## 3. Trial List (`pivot5dof_oracle_config.json`)
Total: **66** trials in fixed order:
1. Trial `0`: `teacher_v8_zero_control` — baseline reproduction control (zero shift, zero rot, zero grasp) with unmodified Teacher v8.
2. Trial `1`: `zero` — `pivot5dof_v1` zero control.
3. Trials `2–17`: `translation_only` — exact set-1 `jack_shift_mm` for source ids `0..15`; rotation and grasp zero.
4. Trials `18–33`: `rotation_only` — exact set-1 `jack_rot_deg` for source ids `0..15`; translation and grasp zero.
5. Trials `34–49`: `grasp_only` — exact set-1 `grasp_shift_mm` and `grasp_rot_deg` for source ids `0..15`; jack translation and rotation zero.
6. Trials `50–65`: `full_set1` — exact combined set-1 poses for source ids `0..15`.

## 4. Controller Summary (`pivot5dof_v1`)
- Uses the 5-DOF Pfaffian coupling (`Δroll_deg ≈ -2.396·Δyaw_deg - 0.443·Δlat_mm`) to choose `q*(s)` minimizing sharp-box corner overlap across body & latch while keeping tip within `|up| <= 0.45 mm`, `|lat| <= 0.45 mm`.
- Uses 0.5 mm axial steps inside `s ∈ [-1.5, +2.0]` mm, and 1.0 mm steps elsewhere, strictly clamping FK tip step to `<= 0.85 mm` and joint step to `<= 2.5°` before passing `SafetySupervisor.check`.
- Anti-jam lead cap: `(s_target - s_true) <= 1.2 mm` so `q_des` does not plow forward on a stalled plug.
- Max steps per trial: `120` (at `0.1 s` hold per step).
- Free-space gravity bias reused from nominal pose (identical to `eval_phase7_oracle.py`).

## 5. Forbidden
- No Phase 8, no voice/LLM/VLA, no hardware/PWM/serial, no `joint_6`.
- No edits to `recorded/` or `workspace/`.
- No weakening of ADR 0005 or the 0.1 mm penetration budget.
