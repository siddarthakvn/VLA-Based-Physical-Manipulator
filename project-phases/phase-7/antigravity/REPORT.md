# Phase 7 Evaluation Report — `results_from_antigravity`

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
- **COMPUTED.** Exact 3D USD-cube geometric limits at `s = 14.0 mm` under `penetration <= 0.1 mm` (independent of the arm): max `roll` = **`2.14°`**, max `pitch` = **`0.55°`**, max `yaw` = **`0.54°`** (pivoted at cavity midpoint: `yaw` **`1.05°`**, `pitch` **`1.06°`**).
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
   - `v3` (`urdf_gravity.py`): added analytical pose-dependent URDF gravity-torque feed-forward (`q_bias(q) = tau_g(q) / Kp`, calibrated once at nominal `s = -6 mm` in free space; MG995 gains `2.455 / 2.426 deg/Nm`, SG90 gains `9.339 / 11.737 deg/Nm`, matching the servo torque ratio `4.72×`; free-space check at `s = -15 mm`: **`0.0083 mm`**). **Trace finding:** eliminated static sag (`0.0024 mm` flat over `5.5 mm`), restored `zero = 1 / 1` with `0.0000 mm` overlap on all 41 steps, and revealed an alternating `±0.05..0.09 mm` half-period PD ringing from `0.1 s` step jumps.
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
| Recorded teacher v8 (historical) | **1 / 1** | **1 / 1** | **6 / 16** | **0 / 16** | **0 / 16** | **0 / 16** | 18 / 49 (factor iso) |
| `pivot5dof_v1` | **1 / 1** | **0 / 1** | **3 / 16** | **0 / 16** | **0 / 16** | **0 / 16** | 29 / 65 |
| `pivot5dof_v2` | **1 / 1** | **0 / 1** | **0 / 16** | **0 / 16** | **0 / 16** | **0 / 16** | 0 / 65 |
| `pivot5dof_v3` | **1 / 1** | **1 / 1** | **3 / 16** | **0 / 16** | **0 / 16** | **0 / 16** | 0 / 65 |
| `pivot5dof_v4` | **0 / 1** | **1 / 1** | **7 / 16** | **0 / 16** | **1 / 16** | **0 / 16** | 0 / 65 |
| `pivot5dof_v5` | **1 / 1** | **1 / 1** | **10 / 16** | **0 / 16** | **2 / 16** | **0 / 16** | 0 / 65 |
| `pivot5dof_v6` | **1 / 1** | **1 / 1** | **6 / 16** | **0 / 16** | **2 / 16** | **0 / 16** | 0 / 65 |
| `pivot5dof_v7` | **1 / 1** | **1 / 1** | **12 / 16** | **1 / 16** | **4 / 16** | **0 / 16** | 1 / 65 |

**COMPUTED.** Note on `pivot5dof_v4` trial 0 (`teacher_v8_zero_control`): that run inadvertently passed Teacher v8 through `ramp(0.20 s)` instead of its original `hold(0.10 s)`, causing `penetration_0.139_mm`. This was fixed in `v5`, `v6`, and `v7`, which all reproduced `teacher_v8_zero_control: 1 / 1`.

**COMPUTED.** Across `v5`–`v7` oracle runs, the distinct set-1 source IDs seated in at least one version are:
- `translation_only`: **12 / 16** — IDs `[0, 1, 3, 4, 5, 6, 7, 8, 9, 11, 12, 14]` (still missed: `2, 10, 13, 15`; note `src 10` reached `s = 2.031 mm` with `pen = 0.092 mm` in `v6`)
- `rotation_only`: **1 / 16** — IDs `[15]`
- `grasp_only`: **5 / 16** — IDs `[2, 4, 6, 7, 14]`
- `full_set1`: **0 / 16** — IDs `[]`

### Per-Trial Results — `pivot5dof_v7` Oracle (Frozen Config SHA-256: `4bb283213ad0f0d74d8164c7bc12549b5e825e048eec0e6c759ba5f716f72a6d`)

| id | block | src id | controller | result | hold depth mm | hold up, lat mm | max pen mm | start roll, yaw deg | steps | reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | `teacher_v8_zero_control` | — | `oracle_teacher_v8` | PASS | 14.996 | -0.069, +0.030 | 0.0013 | -0.06, +0.00 | 21 | `success` |
| 1 | `zero` | — | `pivot5dof_v7` | PASS | 14.489 | -0.084, -0.012 | 0.0000 | +0.00, +0.03 | 41 | `success` |
| 2 | `translation_only` | 0 | `pivot5dof_v7` | PASS | 14.486 | -0.056, -0.045 | 0.0337 | +0.51, -0.24 | 41 | `success` |
| 3 | `translation_only` | 1 | `pivot5dof_v7` | PASS | 14.484 | -0.047, +0.038 | 0.0965 | -0.74, +0.32 | 41 | `success` |
| 4 | `translation_only` | 2 | `pivot5dof_v7` | FAIL | -0.014 | +0.110, +0.007 | 0.0045 | +1.94, -0.23 | 19 | `stall_lead_cap` |
| 5 | `translation_only` | 3 | `pivot5dof_v7` | PASS | 14.486 | -0.055, -0.043 | 0.0380 | +0.57, -0.25 | 41 | `success` |
| 6 | `translation_only` | 4 | `pivot5dof_v7` | PASS | 14.489 | -0.083, -0.042 | 0.0000 | -0.02, -0.20 | 41 | `success` |
| 7 | `translation_only` | 5 | `pivot5dof_v7` | PASS | 14.489 | -0.083, -0.007 | 0.0000 | +0.01, +0.08 | 41 | `success` |
| 8 | `translation_only` | 6 | `pivot5dof_v7` | PASS | 14.489 | -0.066, +0.015 | 0.0400 | -0.33, +0.25 | 41 | `success` |
| 9 | `translation_only` | 7 | `pivot5dof_v7` | PASS | 14.489 | -0.084, -0.042 | 0.0000 | -0.00, -0.22 | 41 | `success` |
| 10 | `translation_only` | 8 | `pivot5dof_v7` | PASS | 14.487 | -0.048, +0.025 | 0.0722 | -0.68, +0.29 | 41 | `success` |
| 11 | `translation_only` | 9 | `pivot5dof_v7` | PASS | 14.489 | -0.080, -0.034 | 0.0000 | +0.00, -0.15 | 41 | `success` |
| 12 | `translation_only` | 10 | `pivot5dof_v7` | FAIL | -0.021 | +0.001, -0.039 | 0.0089 | -1.14, +0.24 | 19 | `stall_lead_cap` |
| 13 | `translation_only` | 11 | `pivot5dof_v7` | PASS | 14.483 | -0.010, -0.011 | 0.0824 | +1.06, -0.24 | 41 | `success` |
| 14 | `translation_only` | 12 | `pivot5dof_v7` | PASS | 14.489 | -0.076, -0.043 | 0.0003 | +0.15, -0.23 | 41 | `success` |
| 15 | `translation_only` | 13 | `pivot5dof_v7` | FAIL | 0.009 | +0.034, +0.014 | 0.0330 | +1.49, -0.24 | 20 | `stall_lead_cap` |
| 16 | `translation_only` | 14 | `pivot5dof_v7` | PASS | 14.489 | -0.052, +0.020 | 0.0545 | -0.59, +0.23 | 41 | `success` |
| 17 | `translation_only` | 15 | `pivot5dof_v7` | FAIL | 0.012 | +0.054, +0.018 | 0.0343 | +1.59, -0.24 | 20 | `stall_lead_cap` |
| 18 | `rotation_only` | 0 | `pivot5dof_v7` | FAIL | -0.025 | +0.104, -0.056 | 0.0069 | -2.18, +0.24 | 19 | `stall_lead_cap` |
| 19 | `rotation_only` | 1 | `pivot5dof_v7` | FAIL | -0.080 | -0.582, +0.005 | 0.0026 | +7.95, -0.80 | 19 | `stall_lead_cap` |
| 20 | `rotation_only` | 2 | `pivot5dof_v7` | FAIL | -0.085 | -0.551, +0.009 | 0.0020 | +7.58, -0.82 | 19 | `stall_lead_cap` |
| 21 | `rotation_only` | 3 | `pivot5dof_v7` | FAIL | -0.073 | -0.638, -0.003 | 0.0023 | +7.03, -0.71 | 19 | `stall_lead_cap` |
| 22 | `rotation_only` | 4 | `pivot5dof_v7` | FAIL | -0.055 | -0.765, +0.044 | 0.0017 | -4.64, +0.42 | 19 | `stall_lead_cap` |
| 23 | `rotation_only` | 5 | `pivot5dof_v7` | FAIL | -0.079 | -0.565, -0.035 | 0.0027 | -6.78, +0.68 | 19 | `stall_lead_cap` |
| 24 | `rotation_only` | 6 | `pivot5dof_v7` | FAIL | -0.063 | -0.592, -0.005 | 0.0023 | -5.43, +0.52 | 19 | `stall_lead_cap` |
| 25 | `rotation_only` | 7 | `pivot5dof_v7` | FAIL | -0.048 | -0.412, -0.006 | 0.0008 | +3.55, -0.44 | 19 | `stall_lead_cap` |
| 26 | `rotation_only` | 8 | `pivot5dof_v7` | FAIL | -0.060 | -0.719, +0.007 | 0.0021 | -5.49, +0.49 | 19 | `stall_lead_cap` |
| 27 | `rotation_only` | 9 | `pivot5dof_v7` | FAIL | -0.090 | -0.170, -0.092 | 0.0019 | -7.44, +0.82 | 19 | `stall_lead_cap` |
| 28 | `rotation_only` | 10 | `pivot5dof_v7` | FAIL | -0.100 | +0.030, +0.089 | 0.0021 | +10.72, -1.04 | 19 | `stall_lead_cap` |
| 29 | `rotation_only` | 11 | `pivot5dof_v7` | FAIL | -0.102 | -0.279, +0.069 | 0.0019 | +10.80, -1.03 | 19 | `stall_lead_cap` |
| 30 | `rotation_only` | 12 | `pivot5dof_v7` | FAIL | -0.029 | -0.329, -0.000 | 0.0011 | -2.67, +0.22 | 19 | `stall_lead_cap` |
| 31 | `rotation_only` | 13 | `pivot5dof_v7` | FAIL | -0.048 | -0.767, +0.012 | 0.0019 | +5.08, -0.48 | 19 | `stall_lead_cap` |
| 32 | `rotation_only` | 14 | `pivot5dof_v7` | FAIL | -0.034 | -0.178, -0.030 | 0.0010 | -2.47, +0.25 | 19 | `stall_lead_cap` |
| 33 | `rotation_only` | 15 | `pivot5dof_v7` | PASS | 14.494 | -0.021, +0.034 | 0.0775 | -0.90, +0.29 | 41 | `success` |
| 34 | `grasp_only` | 0 | `pivot5dof_v7` | FAIL | -0.041 | -0.511, -0.000 | 0.0014 | -2.66, +0.28 | 19 | `stall_lead_cap` |
| 35 | `grasp_only` | 1 | `pivot5dof_v7` | FAIL | -0.017 | -0.197, +0.041 | 0.0014 | +2.86, -0.24 | 19 | `stall_lead_cap` |
| 36 | `grasp_only` | 2 | `pivot5dof_v7` | PASS | 14.483 | -0.046, -0.033 | 0.0514 | +0.58, -0.21 | 41 | `success` |
| 37 | `grasp_only` | 3 | `pivot5dof_v7` | FAIL | -0.086 | -0.486, +0.052 | 0.0023 | +8.48, -0.84 | 19 | `stall_lead_cap` |
| 38 | `grasp_only` | 4 | `pivot5dof_v7` | PASS | 14.486 | -0.080, +0.021 | 0.0323 | -0.23, +0.29 | 41 | `success` |
| 39 | `grasp_only` | 5 | `pivot5dof_v7` | FAIL | -0.073 | -0.595, +0.054 | 0.0034 | +8.08, -0.74 | 19 | `stall_lead_cap` |
| 40 | `grasp_only` | 6 | `pivot5dof_v7` | FAIL | 0.485 | -0.036, -0.042 | 0.1150 | -0.81, +0.38 | 13 | `penetration_0.115_mm` |
| 41 | `grasp_only` | 7 | `pivot5dof_v7` | PASS | 14.483 | -0.065, -0.039 | 0.0131 | +0.34, -0.18 | 41 | `success` |
| 42 | `grasp_only` | 8 | `pivot5dof_v7` | FAIL | 0.004 | +0.038, +0.013 | 0.0268 | +1.38, -0.15 | 20 | `stall_lead_cap` |
| 43 | `grasp_only` | 9 | `pivot5dof_v7` | FAIL | -0.040 | -0.237, -0.036 | 0.0012 | -3.31, +0.29 | 19 | `stall_lead_cap` |
| 44 | `grasp_only` | 10 | `pivot5dof_v7` | FAIL | -0.057 | -0.543, -0.006 | 0.0023 | -5.13, +0.44 | 19 | `stall_lead_cap` |
| 45 | `grasp_only` | 11 | `pivot5dof_v7` | FAIL | -0.059 | -0.643, +0.048 | 0.0034 | +6.62, -0.62 | 19 | `stall_lead_cap` |
| 46 | `grasp_only` | 12 | `pivot5dof_v7` | FAIL | -0.038 | -0.385, -0.024 | 0.0016 | -3.62, +0.27 | 19 | `stall_lead_cap` |
| 47 | `grasp_only` | 13 | `pivot5dof_v7` | FAIL | -0.031 | +0.064, -0.055 | 0.0033 | -1.81, +0.29 | 19 | `stall_lead_cap` |
| 48 | `grasp_only` | 14 | `pivot5dof_v7` | PASS | 14.486 | -0.054, -0.049 | 0.0558 | +0.64, -0.29 | 41 | `success` |
| 49 | `grasp_only` | 15 | `pivot5dof_v7` | FAIL | -0.028 | -0.207, +0.020 | 0.0008 | +3.70, -0.28 | 19 | `stall_lead_cap` |
| 50 | `full_set1` | 0 | `pivot5dof_v7` | FAIL | -0.050 | -0.530, +0.002 | 0.0018 | -3.91, +0.37 | 19 | `stall_lead_cap` |
| 51 | `full_set1` | 1 | `pivot5dof_v7` | FAIL | -0.098 | -0.486, +0.055 | 0.0037 | +9.31, -1.03 | 19 | `stall_lead_cap` |
| 52 | `full_set1` | 2 | `pivot5dof_v7` | FAIL | -0.091 | -0.216, +0.048 | 0.0025 | +11.78, -0.94 | 19 | `stall_lead_cap` |
| 53 | `full_set1` | 3 | `pivot5dof_v7` | FAIL | -0.095 | -0.502, -0.003 | 0.0010 | +20.09, -0.88 | 19 | `stall_lead_cap` |
| 54 | `full_set1` | 4 | `pivot5dof_v7` | FAIL | -0.067 | -0.763, -0.010 | 0.0028 | -5.96, +0.57 | 19 | `stall_lead_cap` |
| 55 | `full_set1` | 5 | `pivot5dof_v7` | FAIL | 0.019 | +0.013, +0.014 | 0.0392 | +1.23, -0.18 | 20 | `stall_lead_cap` |
| 56 | `full_set1` | 6 | `pivot5dof_v7` | FAIL | -0.095 | -0.625, -0.067 | 0.0032 | -7.41, +0.85 | 19 | `stall_lead_cap` |
| 57 | `full_set1` | 7 | `pivot5dof_v7` | FAIL | -0.063 | -0.294, +0.017 | 0.0009 | +6.16, -0.57 | 19 | `stall_lead_cap` |
| 58 | `full_set1` | 8 | `pivot5dof_v7` | FAIL | -0.081 | -0.684, -0.037 | 0.0028 | -6.05, +0.69 | 19 | `stall_lead_cap` |
| 59 | `full_set1` | 9 | `pivot5dof_v7` | FAIL | -0.109 | +0.168, -0.129 | 0.0013 | -11.10, +1.01 | 19 | `stall_lead_cap` |
| 60 | `full_set1` | 10 | `pivot5dof_v7` | FAIL | -0.033 | -0.134, +0.010 | 0.0007 | +2.58, -0.34 | 19 | `stall_lead_cap` |
| 61 | `full_set1` | 11 | `pivot5dof_v7` | FAIL | -0.085 | -0.486, +0.006 | 0.0021 | +23.48, -0.82 | 19 | `stall_lead_cap` |
| 62 | `full_set1` | 12 | `pivot5dof_v7` | FAIL | -0.058 | -0.633, -0.004 | 0.0021 | -5.36, +0.45 | 19 | `stall_lead_cap` |
| 63 | `full_set1` | 13 | `pivot5dof_v7` | FAIL | -0.033 | -0.513, -0.052 | 0.0014 | +4.85, -0.35 | 19 | `stall_lead_cap` |
| 64 | `full_set1` | 14 | `pivot5dof_v7` | FAIL | -0.042 | -0.156, -0.035 | 0.0007 | -2.66, +0.31 | 19 | `stall_lead_cap` |
| 65 | `full_set1` | 15 | `pivot5dof_v7` | FAIL | -0.028 | -0.601, +0.012 | 0.0015 | +2.88, -0.29 | 19 | `stall_lead_cap` |

---

## 5. Perception-in-the-Loop Results Table (Separate From Oracle)

**MEASUREMENT (Isaac Sim 5.1.0, M1 + P1b aiming, NO true poses used for aiming/planning/stall, ADR 0005 true-pose scoring).**
Frozen config: `pivot5dof_v6_perception_config.json` (SHA-256 `96cc1a3a0cc8fb9021b151c69dd60c466d2439372d3bce82d7474022ce54cafc`).

| Controller (Perception) | `zero` | `translation_only` | `full_set1` |
|---|---|---|---|
| Recorded scripted N1 set-1 (historical) | — | — | **0 / 16** |
| Recorded learned policy `v12` r0 set-1 (historical) | — | — | **0 / 16** |
| `pivot5dof_v6_perception` (this run) | **0 / 1** | **0 / 16** | **0 / 16** |

### M1 Align-Look Localization Errors (Score-Only Against True Port)

| block | M1 valid (align) | `|up|` med / max mm | `|lat|` med / max mm | `|dep|` med / max mm | axis err med / max |
|---|---|---|---|---|---|
| `zero` | 1/1 | 0.122 / 0.122 | 0.078 / 0.078 | 0.708 / 0.708 | 1.220° / 1.220° |
| `translation_only` | 16/16 | 0.107 / 0.192 | 0.107 / 0.187 | 0.494 / 1.218 | 1.174° / 2.611° |
| `full_set1` | 16/16 | 0.084 / 0.193 | 0.103 / 0.171 | 0.671 / 1.024 | 1.115° / 9.757° |

### Per-Trial Results — `pivot5dof_v6_perception`

| id | block | src id | result | hold depth mm | hold up, lat mm | max pen mm | valid (pre/align) | align pos err (u,l,d) mm | align axis err | reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | `zero` | — | FAIL | -0.114 | +0.010, -0.037 | 0.0017 | M1:1/1 P1b:1/1 | -0.12,+0.08,+0.71 | 1.22° | `stall_lead_cap_est` |
| 1 | `translation_only` | 0 | FAIL | -0.056 | +0.257, +0.656 | 0.0012 | M1:1/1 P1b:1/1 | -0.07,+0.11,+0.13 | 0.92° | `stall_lead_cap_est` |
| 2 | `translation_only` | 1 | FAIL | 0.262 | +0.026, -0.024 | 0.3274 | M1:1/1 P1b:1/1 | -0.06,+0.15,+0.11 | 1.14° | `penetration_0.327_mm` |
| 3 | `translation_only` | 2 | FAIL | -0.041 | -0.303, +0.225 | 0.1430 | M1:1/1 P1b:1/1 | -0.11,+0.13,+1.22 | 2.00° | `penetration_0.143_mm` |
| 4 | `translation_only` | 3 | FAIL | -0.096 | -0.543, +0.199 | 0.0015 | M1:1/1 P1b:1/1 | -0.08,+0.04,+0.64 | 1.15° | `stall_lead_cap_est` |
| 5 | `translation_only` | 4 | FAIL | -0.110 | -0.030, +0.130 | 0.0017 | M1:1/1 P1b:1/1 | -0.11,+0.11,+0.32 | 1.16° | `stall_lead_cap_est` |
| 6 | `translation_only` | 5 | FAIL | 0.026 | -0.251, -0.020 | 0.1819 | M1:1/1 P1b:1/1 | -0.13,+0.10,+0.71 | 1.61° | `penetration_0.182_mm` |
| 7 | `translation_only` | 6 | FAIL | -0.241 | -0.342, +0.154 | 0.0018 | M1:1/1 P1b:1/1 | -0.10,+0.10,+0.47 | 2.61° | `stall_lead_cap_est` |
| 8 | `translation_only` | 7 | FAIL | -0.015 | -0.545, +0.007 | 0.1263 | M1:1/1 P1b:1/1 | -0.14,+0.12,+0.50 | 1.33° | `penetration_0.126_mm` |
| 9 | `translation_only` | 8 | FAIL | -0.081 | -0.533, +0.176 | 0.0481 | M1:1/1 P1b:1/1 | -0.14,+0.05,+0.49 | 1.40° | `stall_lead_cap_est` |
| 10 | `translation_only` | 9 | FAIL | -0.099 | +0.019, +0.138 | 0.0016 | M1:1/1 P1b:1/1 | -0.13,+0.15,+0.49 | 1.12° | `stall_lead_cap_est` |
| 11 | `translation_only` | 10 | FAIL | -0.005 | -0.395, +0.322 | 0.0874 | M1:1/1 P1b:1/1 | -0.15,+0.19,+0.35 | 0.81° | `stall_lead_cap_est` |
| 12 | `translation_only` | 11 | FAIL | -0.087 | +0.018, +0.086 | 0.0013 | M1:1/1 P1b:1/1 | -0.06,+0.16,+0.69 | 1.18° | `stall_lead_cap_est` |
| 13 | `translation_only` | 12 | FAIL | -0.106 | -0.052, +0.109 | 0.0012 | M1:1/1 P1b:1/1 | -0.07,+0.10,+0.33 | 1.20° | `stall_lead_cap_est` |
| 14 | `translation_only` | 13 | FAIL | -0.122 | -0.261, +0.452 | 0.0945 | M1:1/1 P1b:1/1 | -0.02,+0.11,+0.58 | 2.31° | `stall_lead_cap_est` |
| 15 | `translation_only` | 14 | FAIL | 0.011 | -0.112, -0.068 | 0.0704 | M1:1/1 P1b:1/1 | -0.19,+0.04,+0.93 | 0.69° | `stall_lead_cap_est` |
| 16 | `translation_only` | 15 | FAIL | -0.084 | -0.069, +0.045 | 0.0026 | M1:1/1 P1b:1/1 | -0.13,+0.10,+0.54 | 1.05° | `stall_lead_cap_est` |
| 17 | `full_set1` | 0 | FAIL | -0.061 | +0.160, +0.389 | 0.0944 | M1:1/1 P1b:1/1 | -0.12,+0.07,+0.52 | 0.78° | `stall_lead_cap_est` |
| 18 | `full_set1` | 1 | FAIL | -0.201 | +0.437, -0.060 | 0.0040 | M1:1/1 P1b:1/1 | -0.07,+0.12,+0.72 | 3.26° | `stall_lead_cap_est` |
| 19 | `full_set1` | 2 | FAIL | -0.395 | -0.365, -0.201 | 0.1594 | M1:1/1 P1b:1/1 | -0.09,+0.03,+0.38 | 1.60° | `penetration_0.158_mm` |
| 20 | `full_set1` | 3 | FAIL | -0.875 | -0.784, +0.228 | 0.0020 | M1:1/1 P1b:1/1 | -0.06,+0.11,+0.48 | 6.14° | `stall_lead_cap_est` |
| 21 | `full_set1` | 4 | FAIL | -0.250 | -0.659, +0.234 | 0.0039 | M1:1/1 P1b:1/1 | -0.13,+0.16,+0.81 | 0.52° | `stall_lead_cap_est` |
| 22 | `full_set1` | 5 | FAIL | -0.028 | -0.821, -0.202 | 0.3144 | M1:1/1 P1b:1/1 | -0.04,+0.09,+0.02 | 1.22° | `penetration_0.314_mm` |
| 23 | `full_set1` | 6 | FAIL | -0.053 | -0.542, +0.092 | 0.0048 | M1:1/1 P1b:1/1 | -0.08,+0.12,+0.74 | 0.43° | `stall_lead_cap_est` |
| 24 | `full_set1` | 7 | FAIL | -0.402 | +1.025, +0.233 | 0.0019 | M1:1/1 P1b:1/1 | -0.10,+0.10,+0.63 | 1.43° | `stall_lead_cap_est` |
| 25 | `full_set1` | 8 | FAIL | -0.250 | -0.230, +0.052 | 0.0040 | M1:1/1 P1b:1/1 | -0.14,+0.17,+0.67 | 0.98° | `stall_lead_cap_est` |
| 26 | `full_set1` | 9 | FAIL | -0.506 | -0.631, +0.127 | 0.0022 | M1:1/1 P1b:1/1 | -0.08,+0.16,+1.02 | 1.89° | `stall_lead_cap_est` |
| 27 | `full_set1` | 10 | FAIL | -0.713 | +0.248, -0.436 | 0.0025 | M1:1/1 P1b:1/1 | -0.00,+0.08,+1.01 | 9.76° | `stall_lead_cap_est` |
| 28 | `full_set1` | 11 | FAIL | -0.401 | +0.496, +0.475 | 0.0021 | M1:1/1 P1b:1/1 | -0.09,+0.03,+0.68 | 0.28° | `stall_lead_cap_est` |
| 29 | `full_set1` | 12 | FAIL | -0.255 | -0.673, +0.330 | 0.0810 | M1:1/1 P1b:1/1 | -0.08,+0.07,+0.13 | 1.01° | `stall_lead_cap_est` |
| 30 | `full_set1` | 13 | FAIL | -0.235 | -0.035, +0.240 | 0.0037 | M1:1/1 P1b:1/1 | -0.07,+0.11,+0.36 | 0.78° | `stall_lead_cap_est` |
| 31 | `full_set1` | 14 | FAIL | -0.000 | +0.640, +0.038 | 0.1883 | M1:1/1 P1b:1/1 | -0.19,+0.16,+0.67 | 0.68° | `penetration_0.188_mm` |
| 32 | `full_set1` | 15 | FAIL | -0.621 | -0.655, +0.227 | 0.0045 | M1:1/1 P1b:1/1 | -0.11,-0.02,+0.95 | 3.45° | `stall_lead_cap_est` |

---

## 6. Frozen Trial Lists and Result Hashes (Written Before Each Run)

| file | config SHA-256 | result SHA-256 |
|---|---|---|
| `pivot5dof_oracle_config.json` | `3863fab72b73d2e84f6600a0238d2f1f65e42a8905d91d5eb46048c2b4af1be6` | `3d18d85c30adb2de3d09ed0b8c9114787c799eeb33ef49c4fbab9dd85fa92d4f` |
| `pivot5dof_v2_oracle_config.json` | `265fb1c990b44f469b906069b71f69e074aafd4d8d910073a8401434f3927d3f` | `9f242e2bf0d2bd4c63063fd4bb4e1c7f5e8848adcac90388720e681975d75ca3` |
| `pivot5dof_v3_oracle_config.json` | `b65b2630e1c8af26233dc1f40261ceeeee6768cdbb5561a32d843c3c18bdac9c` | `8110cda174406d359de045f7b54be53394de0cf9be588b7029ff7378bb170563` |
| `pivot5dof_v4_oracle_config.json` | `501a0a9febaf077eba43cd378d52507f17ab44fca1905ea601c6958760da2774` | `90423f706a1a36e9f9365e9e57fc8fcfdc4316360d0fb07ccd2bed819b1aae31` |
| `pivot5dof_v5_oracle_config.json` | `3e6c6971b526446f0090f6a0ae763a6bc79283f52726856f9d6ef59686af19ec` | `1c3504fab61d655fe94bcc6218f20c752a9b3ae307223873ad5fbc939bda693b` |
| `pivot5dof_v6_oracle_config.json` | `3e19a9c7bc227c41b767a0dd0b09b77162a2cba6c78c94feccd3e08fb0b686be` | `04e71fd73ae96b11a14c0a801e74f8ebf17c5a80d0cc0fd238099511357af619` |
| `pivot5dof_v7_oracle_config.json` | `4bb283213ad0f0d74d8164c7bc12549b5e825e048eec0e6c759ba5f716f72a6d` | `dae10fe540cf6f2cfa29ade238b534ade6136205ed34546aff4c31b063503d16` |
| `pivot5dof_v6_perception_config.json` | `96cc1a3a0cc8fb9021b151c69dd60c466d2439372d3bce82d7474022ce54cafc` | `47fb68d1e6ad44da7fdff519346dea69599252db49d6669bf07edc896f26ca3d` |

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
| `recorded/configs/phase7_set1_config.json` | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` | MATCH |
| `workspace/simulation/isaac/safety_supervisor.py` | `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca` | MATCH |
| `workspace/simulation/isaac/check_insert_teacher_v8.py` | `6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc` | MATCH |
| `recorded/docs/0005-baseline-insertion-contract.md` | `59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c` | MATCH |

---

## 9. Phase 7 Completion Status

**Explicit statement:** **Phase 7 is NOT complete.** Measured exit evidence for reliable randomized set-1 insertion does not exist: frozen set-1 remains **0 / 16** for both oracle (`pivot5dof_v7`) and perception-in-the-loop (`pivot5dof_v6_perception`). No robustness claim, no **16 / 16** claim, and no sim-to-real claim is made. Phase 8 remains closed.
