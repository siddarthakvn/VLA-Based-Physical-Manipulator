# Pre-Registered Contract: `pivot5dof_v5` Perception-in-the-Loop Evaluation

**Written before any perception-in-the-loop run of `pivot5dof_v5`.**

## 1. Purpose and Separation Rule
This is a **PERCEPTION-IN-THE-LOOP** evaluation. Its scores are strictly separate from all oracle tables and do NOT rewrite historical records (`phase7_n1_perception`: **0 / 16**, `phase7_policy_perception`: **0 / 16**, Phase 5 N1: **1 / 8**).

## 2. Aiming vs. Scoring
- **Aiming (NO true Isaac poses):**
  1. Approach to perceived pre-insert (`s = -25 mm`) using nominal prior, capture camera image, run M1 (`MarkerLocalizer`) + P1b (`PlugKeypointLocalizer`).
  2. Move to perceived align (`s = -6 mm`), capture camera image, re-run M1 + P1b.
  3. Update `T_base_port_est = T_base_cam @ T_cam_port` and same-image `corr = tip_in_port_est - tip_fk_est` (matching ADR 0004 & `check_phase7_n1.py`). If M1 is invalid, abort `perception_m1_invalid`.
  4. Plan the `pivot5dof_v2` keyhole trajectory in the **estimated port frame** using `corr` for tip offset and nominal plug orientation (no oracle grasp rotation!).
  5. Execute with `urdf_gravity.py` pose-dependent gravity FF and `ramp(0.15 s) + hold(0.15 s)`.
  6. Stall check uses FK of measured joints in the estimated port frame (no true pose readback).
- **Scoring (true Isaac USD poses only, ADR 0005 unchanged):**
  - `depth >= 14.0 mm`, `|up| <= 0.5 mm`, `|lat| <= 0.5 mm`, held `1.0 s`, unmodified `safety_supervisor` never aborted, `penetration <= 0.1 mm`.
- No failed trial may be dropped.

## 3. Trial List (`pivot5dof_v5_perception_config.json`)
Total: **33** trials:
- `0`: `zero` control
- `1–16`: `translation_only` (exact set-1 `jack_shift_mm`, sources `0..15`)
- `17–32`: `full_set1` (exact frozen set-1 poses, sources `0..15`)
