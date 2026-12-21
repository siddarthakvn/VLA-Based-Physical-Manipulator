# Phase 7 Round 3 Evaluation Report

## Executive Summary

- **CONCLUSION:** Combined frozen set-1 reached **1 / 16 genuine oracle successes** (`round3b`, **`source_set1_id = 5`**) — the **first-ever non-zero genuine success** on the frozen combined set-1 poses under unchanged ADR 0005 (`penetration <= 0.1 mm`) — but remains **below the 10 / 16 target**. **Phase 7 is NOT complete.** Phase 8 remains **closed**.
- **MEASUREMENT (simulation, ORACLE, `round3a` — `round3_controller`, `0.25 mm` default gravity calib):** `zero` **1 / 1**, `translation_only` **11 / 16**, `rotation_only` **0 / 16**, `grasp_only` **3 / 16**, `full_set1` **0 / 16** (total pen aborts: 1 / 65).
- **MEASUREMENT (simulation, ORACLE, `round3b` — frozen `round3_controller` + `5 µm` nominal gravity calib):** `zero` **1 / 1**, `translation_only` **12 / 16**, `rotation_only` **0 / 16**, `grasp_only` **4 / 16**, **`full_set1` 1 / 16** (total pen aborts: 1 / 65).
- **MEASUREMENT (simulation, PERCEPTION-IN-THE-LOOP, separate table, `round3b_perception`):** `zero` **0 / 1**, `translation_only` **0 / 16**, `full_set1` **0 / 16** (33 / 33 traces stored under `round3b_perception_traces/`).
- **COMPUTED / FACT:** Why `full_set1` remains capped below 10 / 16: Round 2's global 5-DOF search (`round2_global_5dof_search.json`, untouched) verified to `0.000000 mm` against live Isaac Sim USD geometry proved only **2 / 16** combined set-1 poses (`id 5`: `0.0410 mm`, `id 10`: `0.0617 mm`) have any statically feasible seated pose (`pen <= 0.1 mm`); **14 / 16** exceed `0.1 mm` even ignoring the insertion path (`0.1316–1.8164 mm`). `round3b` genuinely seated **`id 5`**, leaving only `id 10` (path-infeasible on a constant-orientation line at `max_ov = 0.1951 mm`).
- **FACT:** No frozen set-1 pose was edited, no trial was dropped, ADR 0005 and the `0.1 mm` penetration budget were unchanged, `safety_supervisor.py` was unmodified, no `joint_6` was added, and all Round 1, Round 2 (`REPORT_ROUND2.md`, `round2_*`, `round2b_*`), `recorded/`, and `workspace/` files remain untouched.

---

## 1. Root-Cause Engineering Behind Round 3a → Round 3b

- **COMPUTED:** `round3_controller.py` (`plan_keyhole_r3`) removed `pivot5dof_v7`'s `lat(s_mid) = 0.0` restriction, added a full 2-D `(lat_mid, yaw_req)` sweep + 3-D `(up_mid, lat_mid, yaw_req)` polish with exact achieved-yaw sign correction, kept a single smooth constant-orientation keyhole line (`s = -6.0 .. 14.5 mm`), jointly optimized exact body-lip (`s = 0.0 mm`) and latch-front (`s = 2.0 mm`) clearance while keeping overlap below `0.084 mm` and minimizing `|roll|`, and used gentler entry stepping (`ramp(0.20 s) + hold(0.20 s)` in `s_cmd in [-0.5, 2.5] mm`).
- **FACT:** In `round3a` (`round3_oracle_results.json`), `translation_only src 10, 11`, `rotation_only src 15`, and `full_set1 id 5` all cleared the body lip and stalled at `s = 2.024–2.038 mm` right on the sharp latch front face. Even on `zero` (zero contact), actual `up` sagged `-0.023 mm` at `s = 0`, `-0.037 mm` at `s = 2`, and `-0.049 mm` at `s = 14`.
- **FACT:** Inspecting `workspace/simulation/isaac/gravity_ff.py:17` revealed `HOLD_TIP_TOL_MM = 0.25` mm (`250 µm`), causing the one-time nominal free-space gravity calibration to terminate far above the `±80 µm` latch window.
- **MEASUREMENT:** Tightening that **one-time nominal free-space** tolerance inside `round3b_eval_oracle.py` (`tol_mm = 0.005`, `max_it = 12`; `workspace/` and `round3_controller.py` untouched) immediately flipped:
  - `translation_only`: `11 / 16` → **`12 / 16`** (`src 10`: `2.038 mm` → **`14.492 mm`, PASS**)
  - `grasp_only`: `3 / 16` → **`4 / 16`** (`src 2`: `0.051 mm` → **`14.493 mm`, PASS**; plus `src 6` new pass vs `v7`'s `pen = 0.115 mm` abort)
  - **`full_set1`: `0 / 16` → `1 / 16` (`src 5`: `2.024 mm` → `14.411 mm`, `up = +0.018 mm`, `lat = -0.036 mm`, `max_pen = 0.0699 mm`, `tilt = 0.41°`, held `1.0 s`, `aborted = False`, PASS!)**
- **FACT:** Across Round 1 (`v7`) and Round 3b, distinct isolated source IDs seated are:
  - `translation_only` union: **13 / 16** (`[0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14]`; `r3b` gained `10`, missed `11` at `2.034 mm`)
  - `grasp_only` union: **5 / 16** (`[2, 4, 6, 7, 14]`; `r3b` gained `6`, missed `7` at `0.039 mm`)
  - `rotation_only` union: **1 / 16** (`[15]`; `r3b` reached `2.024 mm`, `pen = 0.0744 mm`)
  - `full_set1` union: **1 / 16** (`[5]`, seated by `round3b`)

---

## 2. Cross-Round Comparison Tables (Oracle and Perception Strictly Separate)

### 2.1 ORACLE Comparison (Simulation, ADR 0005 Unchanged, True-Pose Scoring)

| Experiment / Controller | `zero` | `translation_only` | `rotation_only` | `grasp_only` | Combined `full_set1` | Best `full_set1` Depth | Pen Aborts (total) |
|---|---|---|---|---|---|---|---|
| Recorded Teacher v8 (`recorded/`, untouched) | 1 / 1 | 6 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | — | 18 / 49 (factor iso) |
| Recorded learned oracle `v12` r0 (`recorded/`) | — | — | — | — | **0 / 16** | — | — |
| Run 1: `pivot5dof_v7` | 1 / 1 | 12 / 16 | 1 / 16 | 4 / 16 | **0 / 16** | 0.019 mm | 1 / 66 |
| Run 2: `pivot5dof_r2` (incomplete blocks) | 1 / 1 | — | — | — | **0 / 16** | 2.024 mm | 0 / 17 |
| Run 2: `pivot5dof_r2b` (incomplete blocks) | 1 / 1 | — | — | — | **0 / 16** | 0.495 mm | 3 / 17 |
| **Run 3a: `round3_controller` (`0.25 mm` calib)** | 1 / 1 | 11 / 16 | 0 / 16 | 3 / 16 | **0 / 16** | 2.024 mm | 1 / 65 |
| **Run 3b: `round3_controller` (`5 µm` calib)** | **1 / 1** | **12 / 16** | **0 / 16** | **4 / 16** | **1 / 16** | **14.411 mm** | **1 / 65** |

### 2.2 PERCEPTION-IN-THE-LOOP Comparison (Separate Table — M1+P1b Aiming, True-Pose Scoring)

| Experiment / Controller | `zero` | `translation_only` | Combined `full_set1` | Best `full_set1` Depth | Pen Aborts (total) | Stored Traces |
|---|---|---|---|---|---|---|
| Recorded scripted N1 (`recorded/`, untouched) | — | — | **0 / 16** | — | 7 / 16 | — |
| Recorded learned `v12` r0 (`recorded/`) | — | — | **0 / 16** | — | — | — |
| Run 1: `pivot5dof_v6_perception` | 0 / 1 | 0 / 16 | **0 / 16** | -0.000 mm | 7 / 33 | 0 |
| Run 2: `pivot5dof_r2b_perception` | 0 / 1 | — | **0 / 16** | -0.010 mm | 4 / 17 | 17 |
| **Run 3b: `round3b_perception` (`5 µm` calib)** | 0 / 1 | 0 / 16 | **0 / 16** | 0.007 mm | 8 / 33 | **33** |

---

## 3. Round 3b ORACLE Per-Trial Results — All 5 Blocks (65 Trials)

- **MEASUREMENT:** `free_space_m15_err_mm = 0.008 mm` | `bias_nom_deg = [-0.0007, -0.7521, -0.4206, 0.0684, -0.4086]` | `grav_gains_deg_per_nm = [0.0, 2.4435, 2.4554, 9.4256, 11.7476]`
- **FACT:** Traces saved to `results_from_antigravity/round3b_oracle_traces/trial_XX.json` (65 files).

### 3.1 `zero` — **1 / 1**

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `f0 / l2` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | — | PASS | 14.498 | [-0.084, -0.013, 14.498] | 0.0000 | 0.0 | 0.111 / 0.1119 | 0.03 | 41 | `success` |

### 3.2 `translation_only` — **12 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `f0 / l2` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 | PASS | 14.496 | [-0.077, -0.102, 14.496] | 0.0078 | 0.0276 | 0.0776 / 0.0636 | 0.40 | 41 | `success` |
| 2 | 1 | PASS | 14.497 | [-0.065, 0.099, 14.497] | 0.0903 | 0.079 | 0.0713 / 0.0521 | 0.56 | 41 | `success` |
| 3 | 2 | FAIL | -0.008 | [-0.44, 0.017, -0.008] | 0.0170 | 0.1014 | -0.0802 / -0.0799 | 0.26 | 19 | `stall_lead_cap` |
| 4 | 3 | PASS | 14.497 | [-0.08, -0.11, 14.497] | 0.0351 | 0.0469 | 0.0892 / 0.0732 | 0.46 | 41 | `success` |
| 5 | 4 | PASS | 14.497 | [-0.084, -0.082, 14.497] | 0.0000 | 0.0 | 0.0994 / 0.0925 | 0.20 | 41 | `success` |
| 6 | 5 | PASS | 14.498 | [-0.083, 0.012, 14.498] | 0.0000 | 0.0 | 0.1038 / 0.1011 | 0.08 | 41 | `success` |
| 7 | 6 | PASS | 14.498 | [-0.084, 0.113, 14.498] | 0.0228 | 0.0166 | 0.0846 / 0.0707 | 0.40 | 41 | `success` |
| 8 | 7 | PASS | 14.498 | [-0.084, -0.043, 14.498] | 0.0000 | 0.0 | 0.0866 / 0.0942 | 0.22 | 41 | `success` |
| 9 | 8 | PASS | 14.497 | [-0.06, 0.085, 14.497] | 0.0608 | 0.0494 | 0.0697 / 0.0543 | 0.44 | 41 | `success` |
| 10 | 9 | PASS | 14.498 | [-0.084, -0.014, 14.498] | 0.0000 | 0.0 | 0.0757 / 0.0808 | 0.15 | 41 | `success` |
| 11 | 10 | PASS | 14.492 | [-0.051, 0.063, 14.492] | 0.0850 | 0.0745 | 0.052 / 0.0409 | 0.46 | 41 | `success` |
| 12 | 11 | FAIL | 2.034 | [-0.06, -0.044, 2.034] | 0.0618 | 0.0808 | 0.0572 / 0.039 | 0.52 | 24 | `stall_lead_cap` |
| 13 | 12 | PASS | 14.497 | [-0.083, -0.109, 14.497] | 0.0000 | 0.0 | 0.0918 / 0.0813 | 0.30 | 41 | `success` |
| 14 | 13 | FAIL | 0.017 | [0.016, -0.019, 0.017] | 0.0489 | 0.0805 | -0.0187 / -0.0184 | 0.31 | 20 | `stall_lead_cap` |
| 15 | 14 | PASS | 14.497 | [-0.071, 0.095, 14.497] | 0.0410 | 0.0361 | 0.0739 / 0.0595 | 0.42 | 41 | `success` |
| 16 | 15 | FAIL | 0.020 | [0.038, -0.01, 0.02] | 0.0502 | 0.0872 | -0.032 / -0.0317 | 0.31 | 20 | `stall_lead_cap` |

### 3.3 `rotation_only` — **0 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `f0 / l2` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 17 | 0 | FAIL | -0.020 | [-0.725, 0.059, -0.02] | 0.0226 | 0.1203 | -0.1046 / -0.1042 | 0.36 | 19 | `stall_lead_cap` |
| 18 | 1 | FAIL | -0.101 | [-0.629, -0.075, -0.101] | 0.0027 | 0.6825 | -0.6241 / -0.624 | 1.04 | 19 | `stall_lead_cap` |
| 19 | 2 | FAIL | -0.111 | [-0.566, -0.03, -0.111] | 0.0021 | 0.6621 | -0.5607 / -0.5617 | 1.09 | 19 | `stall_lead_cap` |
| 20 | 3 | FAIL | -0.087 | [-0.607, -0.04, -0.087] | 0.0024 | 0.5896 | -0.5451 / -0.5488 | 0.88 | 19 | `stall_lead_cap` |
| 21 | 4 | FAIL | -0.063 | [-0.877, 0.074, -0.063] | 0.0016 | 0.3649 | -0.3496 / -0.3481 | 0.57 | 19 | `stall_lead_cap` |
| 22 | 5 | FAIL | -0.089 | [-0.683, 0.017, -0.089] | 0.0027 | 0.5642 | -0.5383 / -0.5415 | 0.81 | 19 | `stall_lead_cap` |
| 23 | 6 | FAIL | -0.077 | [-0.747, 0.061, -0.077] | 0.0019 | 0.4353 | -0.4117 / -0.4096 | 0.69 | 19 | `stall_lead_cap` |
| 24 | 7 | FAIL | -0.041 | [-0.727, -0.098, -0.041] | 0.0318 | 0.2823 | -0.1985 / -0.1973 | 0.62 | 19 | `stall_lead_cap` |
| 25 | 8 | FAIL | -0.075 | [-0.812, 0.095, -0.075] | 0.0016 | 0.4441 | -0.423 / -0.4251 | 0.68 | 19 | `stall_lead_cap` |
| 26 | 9 | FAIL | -0.103 | [0.131, -0.031, -0.103] | 0.0023 | 0.6378 | -0.5699 / -0.5731 | 1.00 | 19 | `stall_lead_cap` |
| 27 | 10 | FAIL | -0.131 | [0.098, 0.03, -0.131] | 0.0021 | 0.9135 | -0.8292 / -0.8375 | 1.36 | 19 | `stall_lead_cap` |
| 28 | 11 | FAIL | -0.131 | [-0.188, 0.007, -0.131] | 0.0020 | 0.9311 | -0.8472 / -0.8546 | 1.36 | 19 | `stall_lead_cap` |
| 29 | 12 | FAIL | -0.019 | [-0.668, 0.045, -0.019] | 0.0220 | 0.1582 | -0.1515 / -0.1511 | 0.35 | 19 | `stall_lead_cap` |
| 30 | 13 | FAIL | -0.054 | [-0.862, -0.017, -0.054] | 0.0018 | 0.4145 | -0.3956 / -0.3938 | 0.57 | 19 | `stall_lead_cap` |
| 31 | 14 | FAIL | -0.041 | [-0.434, -0.004, -0.041] | 0.0008 | 0.1392 | -0.1254 / -0.125 | 0.36 | 19 | `stall_lead_cap` |
| 32 | 15 | FAIL | 2.024 | [-0.033, 0.068, 2.024] | 0.0744 | 0.0732 | 0.0354 / 0.0356 | 0.52 | 24 | `stall_lead_cap` |

### 3.4 `grasp_only` — **4 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `f0 / l2` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 33 | 0 | FAIL | -0.034 | [-0.528, 0.018, -0.034] | 0.0013 | 0.1906 | -0.1788 / -0.1783 | 0.30 | 19 | `stall_lead_cap` |
| 34 | 1 | FAIL | -0.024 | [-0.652, 0.022, -0.024] | 0.0016 | 0.1719 | -0.1673 / -0.1669 | 0.29 | 19 | `stall_lead_cap` |
| 35 | 2 | PASS | 14.493 | [-0.08, -0.105, 14.493] | 0.0409 | 0.0544 | 0.0808 / 0.0615 | 0.57 | 41 | `success` |
| 36 | 3 | FAIL | -0.115 | [-0.584, -0.025, -0.115] | 0.0024 | 0.744 | -0.6656 / -0.6597 | 1.16 | 19 | `stall_lead_cap` |
| 37 | 4 | PASS | 14.494 | [-0.079, 0.091, 14.494] | 0.0045 | 0.0 | 0.0893 / 0.0797 | 0.34 | 41 | `success` |
| 38 | 5 | FAIL | -0.094 | [-0.617, -0.024, -0.094] | 0.0039 | 0.6944 | -0.6432 / -0.6423 | 1.00 | 19 | `stall_lead_cap` |
| 39 | 6 | PASS | 14.492 | [-0.06, 0.09, 14.492] | 0.0932 | 0.0845 | 0.0503 / 0.0417 | 0.56 | 41 | `success` |
| 40 | 7 | FAIL | 0.039 | [-0.026, -0.036, 0.039] | 0.0000 | 0.0175 | 0.0817 / 0.0678 | 0.37 | 20 | `stall_lead_cap` |
| 41 | 8 | FAIL | 0.015 | [0.018, -0.019, 0.015] | 0.0454 | 0.0691 | -0.0172 / -0.017 | 0.27 | 20 | `stall_lead_cap` |
| 42 | 9 | FAIL | -0.044 | [-0.537, 0.009, -0.044] | 0.0010 | 0.2385 | -0.2279 / -0.2272 | 0.39 | 19 | `stall_lead_cap` |
| 43 | 10 | FAIL | -0.071 | [-0.731, 0.022, -0.071] | 0.0022 | 0.4138 | -0.3891 / -0.3871 | 0.63 | 19 | `stall_lead_cap` |
| 44 | 11 | FAIL | -0.070 | [-0.699, -0.014, -0.07] | 0.0030 | 0.5614 | -0.5321 / -0.5352 | 0.76 | 19 | `stall_lead_cap` |
| 45 | 12 | FAIL | -0.053 | [-0.574, 0.025, -0.053] | 0.0013 | 0.2551 | -0.2333 / -0.2323 | 0.47 | 19 | `stall_lead_cap` |
| 46 | 13 | FAIL | -0.032 | [0.082, -0.026, -0.032] | 0.0024 | 0.1087 | -0.0619 / -0.0617 | 0.33 | 19 | `stall_lead_cap` |
| 47 | 14 | PASS | 14.496 | [-0.081, -0.11, 14.496] | 0.0506 | 0.0616 | 0.0768 / 0.0712 | 0.50 | 41 | `success` |
| 48 | 15 | FAIL | -0.043 | [-0.462, -0.014, -0.043] | 0.0008 | 0.2591 | -0.2381 / -0.2371 | 0.43 | 19 | `stall_lead_cap` |

### 3.5 `full_set1` — **1 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `f0 / l2` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 49 | 0 | FAIL | -0.055 | [-0.766, 0.067, -0.055] | 0.0015 | 0.3021 | -0.287 / -0.2859 | 0.49 | 19 | `stall_lead_cap` |
| 50 | 1 | FAIL | -0.113 | [-0.45, -0.014, -0.113] | 0.0027 | 0.8303 | -0.7668 / -0.7736 | 1.22 | 19 | `stall_lead_cap` |
| 51 | 2 | FAIL | -0.161 | [-0.081, -0.025, -0.161] | 0.0021 | 1.0152 | -0.8541 / -0.847 | 1.69 | 19 | `stall_lead_cap` |
| 52 | 3 | FAIL | -0.187 | [-0.212, 0.169, -0.187] | 0.0021 | 1.5535 | -1.5505 / -1.5294 | 1.94 | 19 | `stall_lead_cap` |
| 53 | 4 | FAIL | -0.076 | [-0.727, 0.011, -0.076] | 0.0029 | 0.4768 | -0.4593 / -0.4616 | 0.72 | 19 | `stall_lead_cap` |
| 54 | 5 | PASS | 14.411 | [0.018, -0.036, 14.411] | 0.0699 | 0.0697 | 0.0229 / 0.0231 | 0.41 | 41 | `success` |
| 55 | 6 | FAIL | -0.106 | [-0.678, -0.002, -0.106] | 0.0032 | 0.6471 | -0.5902 / -0.5941 | 0.99 | 19 | `stall_lead_cap` |
| 56 | 7 | FAIL | -0.076 | [-0.086, -0.054, -0.076] | 0.0009 | 0.4997 | -0.4578 / -0.4606 | 0.75 | 19 | `stall_lead_cap` |
| 57 | 8 | FAIL | -0.084 | [-0.729, 0.023, -0.084] | 0.0023 | 0.4962 | -0.4779 / -0.4804 | 0.75 | 19 | `stall_lead_cap` |
| 58 | 9 | FAIL | -0.148 | [0.033, -0.043, -0.148] | 0.0012 | 0.944 | -0.8591 / -0.8637 | 1.41 | 19 | `stall_lead_cap` |
| 59 | 10 | FAIL | 0.497 | [-0.012, -0.024, 0.497] | 0.2005 | 0.1951 | 0.0156 / 0.0016 | 0.77 | 13 | `penetration_0.200_mm` |
| 60 | 11 | FAIL | -0.179 | [-0.073, 0.426, -0.179] | 0.0005 | 1.8038 | -1.805 / -1.7807 | 1.87 | 19 | `stall_lead_cap` |
| 61 | 12 | FAIL | -0.070 | [-0.679, 0.036, -0.07] | 0.0019 | 0.4376 | -0.4128 / -0.4107 | 0.64 | 19 | `stall_lead_cap` |
| 62 | 13 | FAIL | -0.045 | [-0.821, -0.103, -0.045] | 0.0013 | 0.3985 | -0.3784 / -0.38 | 0.48 | 19 | `stall_lead_cap` |
| 63 | 14 | FAIL | -0.051 | [-0.319, 0.018, -0.051] | 0.0005 | 0.1803 | -0.1445 / -0.1438 | 0.44 | 19 | `stall_lead_cap` |
| 64 | 15 | FAIL | -0.029 | [-0.728, -0.017, -0.029] | 0.0016 | 0.1959 | -0.1861 / -0.1855 | 0.32 | 19 | `stall_lead_cap` |

---

## 4. Round 3a ORACLE Per-Trial Results — All 5 Blocks (65 Trials, `0.25 mm` Default Gravity Calib)

- **MEASUREMENT:** `free_space_m15_err_mm = 0.0083 mm` | `bias_nom_deg = [-0.0007, -0.7556, -0.4155, 0.0678, -0.4083]`
- **FACT:** Traces saved to `results_from_antigravity/round3_oracle_traces/trial_XX.json` (65 files).

### 4.1 `zero` — **1 / 1**

| trial id | set-1 id | Success | Hold Depth (mm) | Max Pen (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|
| 0 | — | PASS | 14.489 | 0.0000 | 0.03 | 41 | `success` |

### 4.2 `translation_only` — **11 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Max Pen (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|
| 1 | 0 | PASS | 14.487 | 0.0085 | 0.40 | 41 | `success` |
| 2 | 1 | PASS | 14.488 | 0.0903 | 0.55 | 41 | `success` |
| 3 | 2 | FAIL | 0.006 | 0.0288 | 0.25 | 20 | `stall_lead_cap` |
| 4 | 3 | PASS | 14.488 | 0.0361 | 0.46 | 41 | `success` |
| 5 | 4 | PASS | 14.488 | 0.0000 | 0.20 | 41 | `success` |
| 6 | 5 | PASS | 14.489 | 0.0000 | 0.08 | 41 | `success` |
| 7 | 6 | PASS | 14.489 | 0.0239 | 0.40 | 41 | `success` |
| 8 | 7 | PASS | 14.489 | 0.0000 | 0.22 | 41 | `success` |
| 9 | 8 | PASS | 14.487 | 0.0610 | 0.44 | 41 | `success` |
| 10 | 9 | PASS | 14.489 | 0.0000 | 0.15 | 41 | `success` |
| 11 | 10 | FAIL | 2.038 | 0.0820 | 0.57 | 24 | `stall_lead_cap` |
| 12 | 11 | FAIL | 2.035 | 0.0616 | 0.52 | 24 | `stall_lead_cap` |
| 13 | 12 | PASS | 14.488 | 0.0000 | 0.30 | 41 | `success` |
| 14 | 13 | FAIL | 0.018 | 0.0492 | 0.31 | 20 | `stall_lead_cap` |
| 15 | 14 | PASS | 14.488 | 0.0378 | 0.41 | 41 | `success` |
| 16 | 15 | FAIL | 0.020 | 0.0488 | 0.31 | 20 | `stall_lead_cap` |

### 4.3 `rotation_only` — **0 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Max Pen (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|
| 17 | 0 | FAIL | -0.019 | 0.0231 | 0.36 | 19 | `stall_lead_cap` |
| 18 | 1 | FAIL | -0.101 | 0.0027 | 1.04 | 19 | `stall_lead_cap` |
| 19 | 2 | FAIL | -0.112 | 0.0021 | 1.09 | 19 | `stall_lead_cap` |
| 20 | 3 | FAIL | -0.089 | 0.0023 | 0.90 | 19 | `stall_lead_cap` |
| 21 | 4 | FAIL | -0.062 | 0.0017 | 0.56 | 19 | `stall_lead_cap` |
| 22 | 5 | FAIL | -0.089 | 0.0027 | 0.81 | 19 | `stall_lead_cap` |
| 23 | 6 | FAIL | -0.077 | 0.0018 | 0.69 | 19 | `stall_lead_cap` |
| 24 | 7 | FAIL | -0.043 | 0.0254 | 0.61 | 19 | `stall_lead_cap` |
| 25 | 8 | FAIL | -0.074 | 0.0017 | 0.67 | 19 | `stall_lead_cap` |
| 26 | 9 | FAIL | -0.103 | 0.0026 | 1.00 | 19 | `stall_lead_cap` |
| 27 | 10 | FAIL | -0.131 | 0.0021 | 1.36 | 19 | `stall_lead_cap` |
| 28 | 11 | FAIL | -0.132 | 0.0020 | 1.36 | 19 | `stall_lead_cap` |
| 29 | 12 | FAIL | -0.037 | 0.0009 | 0.32 | 19 | `stall_lead_cap` |
| 30 | 13 | FAIL | -0.054 | 0.0018 | 0.56 | 19 | `stall_lead_cap` |
| 31 | 14 | FAIL | -0.039 | 0.0008 | 0.34 | 19 | `stall_lead_cap` |
| 32 | 15 | FAIL | 2.024 | 0.0746 | 0.52 | 24 | `stall_lead_cap` |

### 4.4 `grasp_only` — **3 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Max Pen (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|
| 33 | 0 | FAIL | -0.035 | 0.0011 | 0.31 | 19 | `stall_lead_cap` |
| 34 | 1 | FAIL | -0.022 | 0.0017 | 0.28 | 19 | `stall_lead_cap` |
| 35 | 2 | FAIL | 0.051 | 0.0422 | 0.51 | 20 | `stall_lead_cap` |
| 36 | 3 | FAIL | -0.115 | 0.0024 | 1.16 | 19 | `stall_lead_cap` |
| 37 | 4 | PASS | 14.485 | 0.0034 | 0.35 | 41 | `success` |
| 38 | 5 | FAIL | -0.095 | 0.0040 | 1.00 | 19 | `stall_lead_cap` |
| 39 | 6 | PASS | 14.482 | 0.0900 | 0.62 | 41 | `success` |
| 40 | 7 | FAIL | 0.042 | 0.0000 | 0.36 | 20 | `stall_lead_cap` |
| 41 | 8 | FAIL | 0.014 | 0.0445 | 0.27 | 20 | `stall_lead_cap` |
| 42 | 9 | FAIL | -0.044 | 0.0010 | 0.39 | 19 | `stall_lead_cap` |
| 43 | 10 | FAIL | -0.071 | 0.0020 | 0.63 | 19 | `stall_lead_cap` |
| 44 | 11 | FAIL | -0.069 | 0.0030 | 0.75 | 19 | `stall_lead_cap` |
| 45 | 12 | FAIL | -0.054 | 0.0013 | 0.48 | 19 | `stall_lead_cap` |
| 46 | 13 | FAIL | -0.031 | 0.0041 | 0.33 | 19 | `stall_lead_cap` |
| 47 | 14 | PASS | 14.487 | 0.0468 | 0.50 | 41 | `success` |
| 48 | 15 | FAIL | -0.045 | 0.0008 | 0.43 | 19 | `stall_lead_cap` |

### 4.5 `full_set1` — **0 / 16**

| trial id | set-1 id | Success | Hold Depth (mm) | Max Pen (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|
| 49 | 0 | FAIL | -0.055 | 0.0015 | 0.48 | 19 | `stall_lead_cap` |
| 50 | 1 | FAIL | -0.114 | 0.0029 | 1.22 | 19 | `stall_lead_cap` |
| 51 | 2 | FAIL | -0.161 | 0.0022 | 1.69 | 19 | `stall_lead_cap` |
| 52 | 3 | FAIL | -0.187 | 0.0021 | 1.94 | 19 | `stall_lead_cap` |
| 53 | 4 | FAIL | -0.079 | 0.0025 | 0.73 | 19 | `stall_lead_cap` |
| 54 | 5 | FAIL | 2.024 | 0.0789 | 0.38 | 24 | `stall_lead_cap` |
| 55 | 6 | FAIL | -0.106 | 0.0032 | 0.99 | 19 | `stall_lead_cap` |
| 56 | 7 | FAIL | -0.082 | 0.0008 | 0.77 | 19 | `stall_lead_cap` |
| 57 | 8 | FAIL | -0.085 | 0.0023 | 0.76 | 19 | `stall_lead_cap` |
| 58 | 9 | FAIL | -0.147 | 0.0012 | 1.41 | 19 | `stall_lead_cap` |
| 59 | 10 | FAIL | 0.488 | 0.2024 | 0.77 | 13 | `penetration_0.202_mm` |
| 60 | 11 | FAIL | -0.179 | 0.0003 | 1.87 | 19 | `stall_lead_cap` |
| 61 | 12 | FAIL | -0.072 | 0.0018 | 0.64 | 19 | `stall_lead_cap` |
| 62 | 13 | FAIL | -0.045 | 0.0012 | 0.49 | 19 | `stall_lead_cap` |
| 63 | 14 | FAIL | -0.051 | 0.0004 | 0.44 | 19 | `stall_lead_cap` |
| 64 | 15 | FAIL | -0.031 | 0.0014 | 0.34 | 19 | `stall_lead_cap` |

---

## 5. Round 3b PERCEPTION-IN-THE-LOOP Per-Trial Results (33 Trials, Separate Table)

- **FACT:** M1 (ArUco) + P1b (plug keypoints) on rendered IMX219 frames aimed the arm. **No true Isaac poses were used for aiming, planning, per-trial gravity calibration, or stall detection.** True Isaac USD poses scored ADR 0005 only.
- **FACT:** Traces saved to `results_from_antigravity/round3b_perception_traces/trial_XX.json` (33 files).

### 5.1 `zero` — **0 / 1** (M1 align axis error: min `1.904°`, median `1.904°`, max `1.904°`)

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | M1/P1b Align Valid | M1 Axis Err (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|
| 0 | — | FAIL | 0.269 | [-0.046, 0.113, 0.269] | 0.3862 | True/True | 1.904 | 16 | `penetration_0.386_mm` |

### 5.2 `translation_only` — **0 / 16** (M1 align axis error: min `0.361°`, median `1.318°`, max `2.554°`)

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | M1/P1b Align Valid | M1 Axis Err (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 | FAIL | -0.055 | [0.068, 0.491, -0.055] | 0.0020 | True/True | 0.59 | 37 | `stall_lead_cap_est` |
| 2 | 1 | FAIL | -0.179 | [-0.075, 0.103, -0.179] | 0.0010 | True/True | 1.707 | 28 | `stall_lead_cap_est` |
| 3 | 2 | FAIL | 0.030 | [-0.522, 0.094, 0.03] | 0.2779 | True/True | 2.554 | 14 | `penetration_0.278_mm` |
| 4 | 3 | FAIL | -0.058 | [-0.61, 0.197, -0.058] | 0.0707 | True/True | 1.614 | 28 | `stall_lead_cap_est` |
| 5 | 4 | FAIL | -0.173 | [-0.141, 0.059, -0.173] | 0.0018 | True/True | 1.693 | 24 | `stall_lead_cap_est` |
| 6 | 5 | FAIL | -0.155 | [-0.165, 0.062, -0.155] | 0.0011 | True/True | 1.512 | 22 | `stall_lead_cap_est` |
| 7 | 6 | FAIL | -0.046 | [-0.423, 0.16, -0.046] | 0.0328 | True/True | 1.305 | 22 | `stall_lead_cap_est` |
| 8 | 7 | FAIL | 0.027 | [-0.488, 0.116, 0.027] | 0.0739 | True/True | 0.655 | 23 | `stall_lead_cap_est` |
| 9 | 8 | FAIL | -0.063 | [-0.717, 0.25, -0.063] | 0.0337 | True/True | 1.281 | 26 | `stall_lead_cap_est` |
| 10 | 9 | FAIL | 0.348 | [0.037, 0.019, 0.348] | 0.4469 | True/True | 1.549 | 20 | `penetration_0.447_mm` |
| 11 | 10 | FAIL | -0.038 | [-0.939, 0.397, -0.038] | 0.0814 | True/True | 1.318 | 27 | `stall_lead_cap_est` |
| 12 | 11 | FAIL | -0.015 | [0.193, 0.052, -0.015] | 0.0014 | True/True | 0.361 | 23 | `stall_lead_cap_est` |
| 13 | 12 | FAIL | -0.161 | [-0.29, -0.018, -0.161] | 0.0010 | True/True | 1.971 | 29 | `stall_lead_cap_est` |
| 14 | 13 | FAIL | 0.048 | [0.014, -0.178, 0.048] | 0.1223 | True/True | 0.545 | 24 | `penetration_0.122_mm` |
| 15 | 14 | FAIL | 0.440 | [-0.098, 0.055, 0.44] | 0.2100 | True/True | 1.031 | 14 | `penetration_0.210_mm` |
| 16 | 15 | FAIL | 0.223 | [0.038, 0.04, 0.223] | 0.2803 | True/True | 0.98 | 18 | `penetration_0.280_mm` |

### 5.3 `full_set1` — **0 / 16** (M1 align axis error: min `0.401°`, median `1.640°`, max `3.654°`)

| trial id | set-1 id | Success | Hold Depth (mm) | Hold `[up, lat, s]` (mm) | Max Pen (mm) | M1/P1b Align Valid | M1 Axis Err (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|
| 17 | 0 | FAIL | -0.061 | [0.266, 0.307, -0.061] | 0.0555 | True/True | 1.771 | 22 | `stall_lead_cap_est` |
| 18 | 1 | FAIL | -0.287 | [0.476, -0.291, -0.287] | 0.1006 | True/True | 1.793 | 22 | `penetration_0.101_mm` |
| 19 | 2 | FAIL | -0.310 | [-0.732, -0.26, -0.31] | 0.0027 | True/True | 1.587 | 21 | `stall_lead_cap_est` |
| 20 | 3 | FAIL | -0.324 | [-0.566, -0.085, -0.324] | 0.0022 | True/True | 1.648 | 26 | `stall_lead_cap_est` |
| 21 | 4 | FAIL | -0.046 | [-0.649, 0.371, -0.046] | 0.0627 | True/True | 1.601 | 23 | `stall_lead_cap_est` |
| 22 | 5 | FAIL | 0.007 | [-0.608, -0.053, 0.007] | 0.2503 | True/True | 2.046 | 21 | `penetration_0.250_mm` |
| 23 | 6 | FAIL | -0.163 | [-0.532, 0.151, -0.163] | 0.0048 | True/True | 1.64 | 20 | `stall_lead_cap_est` |
| 24 | 7 | FAIL | -0.415 | [0.857, 0.211, -0.415] | 0.0015 | True/True | 1.399 | 28 | `stall_lead_cap_est` |
| 25 | 8 | FAIL | -0.214 | [-0.11, 0.097, -0.214] | 0.0054 | True/True | 1.088 | 22 | `stall_lead_cap_est` |
| 26 | 9 | FAIL | -0.439 | [-0.905, 0.246, -0.439] | 0.0014 | True/True | 1.144 | 19 | `stall_lead_cap_est` |
| 27 | 10 | FAIL | -0.502 | [-0.288, 0.067, -0.502] | 0.0028 | True/True | 3.654 | 21 | `stall_lead_cap_est` |
| 28 | 11 | FAIL | -0.604 | [0.422, 0.313, -0.604] | 0.0018 | True/True | 1.122 | 39 | `stall_lead_cap_est` |
| 29 | 12 | FAIL | -0.156 | [-0.811, 0.358, -0.156] | 0.0839 | True/True | 1.034 | 27 | `stall_lead_cap_est` |
| 30 | 13 | FAIL | -0.036 | [-0.242, 0.215, -0.036] | 0.0026 | True/True | 2.195 | 21 | `stall_lead_cap_est` |
| 31 | 14 | FAIL | -0.323 | [1.124, 0.019, -0.323] | 0.0018 | True/True | 1.767 | 25 | `stall_lead_cap_est` |
| 32 | 15 | FAIL | -0.319 | [-1.238, 0.392, -0.319] | 0.0040 | True/True | 0.401 | 19 | `stall_lead_cap_est` |

- **INTERPRETATION:** M1 orientation noise is amplified by the 5-DOF arm's `-2.40×` roll/yaw coupling into phantom plug roll (`~2–15°` tilt), causing even the `zero` control (`0 / 1`) and `translation_only` (`0 / 16`) to stall or penetrate.

---

## 6. Integrity & SHA-256 Verification

| File | SHA-256 | Status |
|---|---|---|
| `recorded/configs/phase7_set1_config.json` | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` | OK |
| `workspace/simulation/isaac/safety_supervisor.py` | `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca` | OK |
| `workspace/simulation/isaac/check_insert_teacher_v8.py` | `6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc` | OK |
| `recorded/docs/0005-baseline-insertion-contract.md` | `59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c` | OK |
| `results_from_antigravity/pivot5dof_v7_oracle_results.json` | `dae10fe540cf6f2cfa29ade238b534ade6136205ed34546aff4c31b063503d16` | OK |
| `results_from_antigravity/pivot5dof_v6_perception_results.json` | `47fb68d1e6ad44da7fdff519346dea69599252db49d6669bf07edc896f26ca3d` | OK |
| `results_from_antigravity/round2_full_set1_oracle_results.json` | `5c29117b4d1d9397ca538136b900cd71830cade9c0ef9799c0f7667f2029a74f` | OK |
| `results_from_antigravity/round2b_full_set1_oracle_results.json` | `cd575e9a5e5440fd69121e30b2979bd93b1bf6afba3ff268836122e199c5e840` | OK |
| `results_from_antigravity/round2b_full_set1_perception_results.json` | `916dbaeff73e46aaea87eb18f49f0066d4c4229349a3a297e9636e8bc29a515c` | OK |

### Round 3 Artifact Checksums

| Artifact | SHA-256 |
|---|---|
| `results_from_antigravity/round3_controller.py` | `7f5d260626bc45065d5dbb8250ca9929d03cbc05c643b5601db59d736468ee6a` |
| `results_from_antigravity/round3_contract_oracle.md` | `ea6fa3caf183d0fc249f8bb3b1e988cea111a2235a563c44d672ff3d7bb49642` |
| `results_from_antigravity/round3_oracle_config.json` | `f3573eb7ebe01ed140f01e0bc1cd168e7c7cbcb9c00f8bebf256c8d1702d2d14` |
| `results_from_antigravity/round3_oracle_results.json` | `95e1f143feabde51a704e20f5734f716a925fe70a63ab55b72e2a0dcff321d27` |
| `results_from_antigravity/round3b_contract_oracle.md` | `eaad2fef0212a151c684b4dec321c69299a5113089367add98e8a0a5c9324de0` |
| `results_from_antigravity/round3b_oracle_config.json` | `c953187309f7bc45e2d085a78d64ba558c3fc4c79dfc9c5642e33e12c8cf8264` |
| `results_from_antigravity/round3b_oracle_results.json` | `410a54f688b2826897306d144ab0bcf2951eeb45f3bdfcc638aa63fdfd8577b0` |
| `results_from_antigravity/round3b_contract_perception.md` | `1b26ddb02ba162977b5998e2abf9759f004ec768393b4b3768cfc52730e76f59` |
| `results_from_antigravity/round3b_perception_config.json` | `56fce218ba83cc960c5ec6bdeab69ef6c62eea72755660712f14410595bc0061` |
| `results_from_antigravity/round3b_perception_results.json` | `e4c10e63681172abf04133cba8b161c21ef1bd7a3d9157784c802f27429d0b09` |

---

## 7. Explicit Phase 7 Status

- **CONCLUSION:** **Combined frozen set-1 is 1 / 16 (oracle, `round3b`) and 0 / 16 (perception, `round3b_perception`), still below the 10 / 16 target.**
- **CONCLUSION:** **Phase 7 is NOT complete.** Phase 8 remains **closed**. No robustness claim, no 10 / 16 claim, no 16 / 16 claim, and no sim-to-real claim is made.

