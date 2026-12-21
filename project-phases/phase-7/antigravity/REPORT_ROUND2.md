# Phase 7 Round 2 Evaluation Report

## Executive Summary

- **CONCLUSION:** The Round 2 target of **≥ 10 / 16 genuine successes** on the frozen combined set-1 poses under ADR 0005 (`penetration <= 0.1 mm`) was **NOT reached**. **Phase 7 is NOT complete.**
- **MEASUREMENT (simulation, ORACLE):** `pivot5dof_r2` (full 2-D midpoint keyhole): `zero` **1 / 1**, combined `full_set1` **0 / 16** (0 / 16 penetration aborts; `id 5` reached depth `2.024 mm`, `pen = 0.089 mm`, `tilt = 0.37°`).
- **MEASUREMENT (simulation, ORACLE):** `pivot5dof_r2b` (general 5-DOF DP corridor planner): `zero` **1 / 1**, combined `full_set1` **0 / 16** (3 / 16 penetration aborts).
- **MEASUREMENT (simulation, PERCEPTION-IN-THE-LOOP, separate table):** `pivot5dof_r2b_perception` (M1+P1b aiming, true-pose ADR 0005 scoring, 17 stored traces): `zero` **0 / 1**, combined `full_set1` **0 / 16**.
- **COMPUTED:** Global 5-DOF IK & geometry search (`round2_global_5dof_search.json`) proves why **10 / 16 is mathematically impossible** on the unmodified 5-DOF arm + sharp-box fixture + ADR 0005 (`0.1 mm` budget): **only 2 / 16** combined set-1 poses (`id 5`: `0.0410 mm`, `id 10`: `0.0617 mm`) even have a **statically feasible seated pose** (`depth >= 14.0 mm, |up| <= 0.5 mm, |lat| <= 0.5 mm, pen <= 0.1 mm`), while **14 / 16** exceed `0.1 mm` even ignoring the insertion path (`0.1316–1.8164 mm` minimum overlap).
- **COMPUTED:** Explicit elbow-down hemisphere probe (`q3 < -3°, q5 > +3°`, 1000 starts) found **0** alternative IK branches (`round2_impossibility_proof.json`). Every pose collapses to **1 unique IK branch**.
- **MEASUREMENT (simulation, live USD check):** Direct verification against Isaac Sim 5.1.0 USD stage (`round2_usd_verification.json`) confirmed authored port transform error `0.000000 mm / 0.000000°`, authored tip-in-tool error `0.000012 mm / 0.000008°`, free-space FK error `0.005853 mm / 0.000091°`, and **`0.000000 mm` exact penetration discrepancy** across all 6 verified poses (`zero`, `id 0, 5, 10, 14, 15`).
- **FACT:** No frozen set-1 pose was edited, no trial was dropped, ADR 0005 and the `0.1 mm` penetration budget were unchanged, `safety_supervisor.py` was unmodified, no `joint_6` was added, Phase 8 remains closed, and all historical `0 / 16` scores and Round 1 reports remain untouched.

---

## 1. Constraints & Integrity Verification

- **FACT:** All new files were written strictly under `/home/kvn/phase 7 evaluation/results_from_antigravity/`.
- **FACT:** Every scored run used a pre-registered contract and frozen trial list written before execution:
  - `CONTRACT_ROUND2_FULL_SET1.md` + `round2_full_set1_oracle_config.json`
  - `CONTRACT_ROUND2B_FULL_SET1.md` + `round2b_full_set1_oracle_config.json`
  - `CONTRACT_ROUND2B_FULL_SET1_PERCEPTION.md` + `round2b_full_set1_perception_config.json`
- **FACT:** Protected file SHA-256 verification:

| File | SHA-256 | Status |
|---|---|---|
| `recorded/configs/phase7_set1_config.json` | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` | OK |
| `workspace/simulation/isaac/safety_supervisor.py` | `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca` | OK |
| `workspace/simulation/isaac/check_insert_teacher_v8.py` | `6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc` | OK |
| `recorded/docs/0005-baseline-insertion-contract.md` | `59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c` | OK |

---

## 2. Historical Recorded Baseline (Untouched, `recorded/`)

- **FACT:** Historical recorded set-1 scores remain untouched and are NOT rewritten by Round 1 or Round 2 experiments:

| Recorded Experiment | Aiming | Combined Set-1 Score |
|---|---|---|
| scripted N1 perception | Perception | 0 / 16 |
| learned perception `insert_oracle_v12` round 0 | Perception | 0 / 16 |
| oracle teacher v8 | Oracle | 0 / 16 |
| learned oracle `insert_oracle_v12` round 0 | Oracle | 0 / 16 |

---

## 3. Global 5-DOF Kinematic Impossibility Proof & Live USD Verification

- **COMPUTED:** On the 5-DOF arm (`joint_1..joint_5`, no `joint_6`), `joint_4` (`+X` roll) sits *before* `joint_5` (`-Y` pitch ≈ `-34°` to `-39°`). The resulting 1-D unactuated Pfaffian twist couples port lateral offset, yaw, and roll (`roll ≈ -2.40 * yaw` at `s = 0`; `-2.60 * yaw` at `s = 14.5 mm`).
- **COMPUTED:** Global multi-start 5-DOF search at `s = 14.5 mm` (`round2_global_5dof_search.json`, 1000 starts nominal + 250 starts/pose) found **1 unique IK branch** on every pose. Explicit elbow-down probe (`round2_impossibility_proof.json`, `q3 < -3°, q5 > +3°`, 1000 starts) found **0** alternative solutions.
- **COMPUTED:** Exact analytical Pfaffian lower bound (simplified unrotated half-width box, optimistic relaxation) marks 3 / 16 feasible (`id 5`, `id 10`, `id 14`), but exact 3-D rotated cube overlap (`port_cube_overlap_mm`, matching Isaac Sim USD to `0.000000 mm`) proves `id 14` is **strictly infeasible** (`0.1316 mm` minimum overlap) because `14 mm * sin(yaw)` shifts the back corner of the plug body laterally against the cavity walls.

### 3.1 Live Isaac Sim USD Verification (`round2_usd_verification.json`)

- **MEASUREMENT:** Authored `rj45_port` transform error: `0.000000 mm`, `0.000000°`.
- **MEASUREMENT:** Authored `plug_tip` in `tool0` error: `0.000012 mm`, `0.000008°`.
- **MEASUREMENT:** Free-space FK check at read PhysX joints (`s = -15 mm`): `0.005853 mm`, `0.000091°`.

| Case | Python `port_cube_overlap_mm` | Live USD Exact Pen (mm) | Diff (mm) | Contact Pair | Min Joint Margin (°) |
|---|---|---|---|---|---|
| `zero` | 0.000000 | 0.000000 | +0.000000 | None | 40.16 |
| `set1_id0` | 0.261709 | 0.261709 | -0.000000 | latch vs ledge_left | 39.01 |
| `set1_id5` | 0.040487 | 0.040487 | -0.000000 | latch vs ledge_right | 39.83 |
| `set1_id10` | 0.069921 | 0.069921 | -0.000000 | body vs right | 43.12 |
| `set1_id14` | 0.140008 | 0.140008 | -0.000000 | body vs left | 42.14 |
| `set1_id15` | 0.174965 | 0.174965 | -0.000000 | body vs left | 36.23 |

### 3.2 Per-Pose Static 5-DOF Feasibility Bound (All 16 Combined Frozen Set-1 Poses)

| set-1 id | Branches | Plug-Align `|roll|` (°) | Global Min Seated Pen (mm) | Best Tip `[up, lat, s]` (mm) | Best `[roll, pitch, yaw]` (°) | Pfaffian Relaxed Ov (mm) | Statically Feasible (`<= 0.1 mm`) |
|---|---|---|---|---|---|---|---|
| 0 | 1 | 5.26 | 0.2794 | [-0.151, 0.274, 14.437] | [-1.831, 0.079, 1.445] | 0.1435 | NO |
| 1 | 1 | 12.21 | 0.9232 | [-0.491, -0.455, 14.354] | [4.315, 0.05, -3.239] | 0.4733 | NO |
| 2 | 1 | 15.83 | 1.0734 | [0.016, -0.497, 15.032] | [4.233, 0.716, -3.748] | 0.5507 | NO |
| 3 | 1 | 24.36 | 1.6018 | [-0.492, 0.413, 14.427] | [24.831, -0.158, 0.202] | 0.9922 | NO |
| 4 | 1 | 6.91 | 0.4743 | [0.224, 0.352, 14.455] | [-3.28, 0.044, 1.949] | 0.2873 | NO |
| 5 | 1 | 2.11 | 0.0410 | [-0.017, -0.111, 14.548] | [0.604, -0.066, -0.559] | 0.0000 | YES |
| 6 | 1 | 9.37 | 0.5969 | [-0.184, 0.492, 14.172] | [-3.353, 0.147, 2.617] | 0.3541 | NO |
| 7 | 1 | 8.90 | 0.3762 | [-0.194, -0.413, 14.522] | [1.431, 0.211, -2.108] | 0.1807 | NO |
| 8 | 1 | 7.35 | 0.4639 | [-0.282, 0.42, 14.487] | [-2.706, -0.173, 2.103] | 0.2736 | NO |
| 9 | 1 | 14.97 | 0.9872 | [0.498, 0.499, 14.244] | [-3.186, 0.421, 3.668] | 0.4924 | NO |
| 10 | 1 | 3.27 | 0.0617 | [0.082, -0.144, 14.527] | [0.463, 0.008, -0.748] | 0.0000 | YES |
| 11 | 1 | 28.41 | 1.8164 | [-0.499, 0.128, 14.39] | [28.484, -0.115, 0.045] | 1.2685 | NO |
| 12 | 1 | 7.00 | 0.4134 | [-0.056, 0.375, 14.526] | [-2.568, 0.205, 1.931] | 0.2405 | NO |
| 13 | 1 | 6.41 | 0.3733 | [0.214, -0.328, 14.497] | [2.51, 0.36, -1.733] | 0.2204 | NO |
| 14 | 1 | 3.93 | 0.1316 | [-0.024, 0.195, 14.48] | [-0.835, 0.109, 1.005] | 0.0409 | NO |
| 15 | 1 | 3.75 | 0.2099 | [-0.063, -0.187, 14.525] | [1.75, 0.054, -1.056] | 0.1047 | NO |

---

## 4. ORACLE Runs Summary & Full Combined Frozen Set-1 Tables (Strictly Separate from Perception)

### 4.1 Aggregate Oracle Comparison (Simulation, ADR 0005 Unchanged)

| Controller | `zero` | `translation_only` | `rotation_only` | `grasp_only` | Combined `full_set1` | Pen Aborts (full_set1) |
|---|---|---|---|---|---|---|
| `pivot5dof_v7` (Round 1 baseline) | 1 / 1 | 12 / 16 | 1 / 16 | 4 / 16 | **0 / 16** | 0 / 16 |
| `pivot5dof_r2` (2-D midpoint keyhole) | 1 / 1 | — | — | — | **0 / 16** | 0 / 16 |
| `pivot5dof_r2b` (DP corridor planner) | 1 / 1 | — | — | — | **0 / 16** | 3 / 16 |

### 4.2 Per-Trial Table: `pivot5dof_r2` ORACLE (`round2_full_set1_oracle_results.json`)

- **MEASUREMENT:** `zero` control: **1 / 1** | combined `full_set1`: **0 / 16** | `free_space_m15_err_mm = 0.0083 mm`

| set-1 id | Success | Post-Hold Depth (mm) | Tip `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `fclr(s=0)` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 | -0.043 | [-0.458, 0.001, -0.043] | 0.0018 | 0.3182 | -0.3018 | 0.39 | 19 | `stall_lead_cap` |
| 1 | 0 | -0.109 | [-0.486, -0.013, -0.109] | 0.0028 | 0.8459 | -0.7756 | 1.17 | 19 | `stall_lead_cap` |
| 2 | 0 | -0.163 | [0.036, 0.01, -0.163] | 0.0007 | 1.0148 | -0.8507 | 1.71 | 19 | `stall_lead_cap` |
| 3 | 0 | -0.162 | [0.053, 0.312, -0.162] | 0.0017 | 1.6122 | -1.5688 | 1.70 | 19 | `stall_lead_cap` |
| 4 | 0 | -0.072 | [-0.764, 0.034, -0.072] | 0.0025 | 0.4833 | -0.4714 | 0.67 | 19 | `stall_lead_cap` |
| 5 | 0 | 2.024 | [-0.022, 0.017, 2.024] | 0.0891 | 0.0743 | 0.0113 | 0.37 | 24 | `stall_lead_cap` |
| 6 | 0 | -0.111 | [-0.671, 0.006, -0.111] | 0.0032 | 0.6487 | -0.5817 | 1.03 | 19 | `stall_lead_cap` |
| 7 | 0 | -0.082 | [-0.435, -0.136, -0.082] | 0.0007 | 0.5215 | -0.4556 | 0.78 | 19 | `stall_lead_cap` |
| 8 | 0 | -0.075 | [-0.674, -0.039, -0.075] | 0.0028 | 0.5185 | -0.4945 | 0.68 | 19 | `stall_lead_cap` |
| 9 | 0 | -0.162 | [0.15, 0.003, -0.162] | 0.0013 | 0.9826 | -0.8307 | 1.56 | 19 | `stall_lead_cap` |
| 10 | 0 | 0.020 | [0.014, -0.031, 0.02] | 0.0936 | 0.1887 | -0.0286 | 0.69 | 20 | `stall_lead_cap` |
| 11 | 0 | -0.160 | [0.033, 0.409, -0.16] | 0.0002 | 1.8614 | -1.8173 | 1.67 | 19 | `stall_lead_cap` |
| 12 | 0 | -0.063 | [-0.568, 0.04, -0.063] | 0.0019 | 0.4454 | -0.4204 | 0.57 | 19 | `stall_lead_cap` |
| 13 | 0 | -0.048 | [-0.655, -0.091, -0.048] | 0.0012 | 0.3846 | -0.3593 | 0.55 | 19 | `stall_lead_cap` |
| 14 | 0 | -0.049 | [-0.219, 0.018, -0.049] | 0.0005 | 0.1913 | -0.1536 | 0.42 | 19 | `stall_lead_cap` |
| 15 | 0 | -0.035 | [-0.667, -0.048, -0.035] | 0.0013 | 0.2178 | -0.1818 | 0.37 | 19 | `stall_lead_cap` |

### 4.3 Per-Trial Table: `pivot5dof_r2b` DP Corridor ORACLE (`round2b_full_set1_oracle_results.json`)

- **MEASUREMENT:** `zero` control: **1 / 1** | combined `full_set1`: **0 / 16** | `free_space_m15_err_mm = 0.0083 mm`

| set-1 id | Success | Post-Hold Depth (mm) | Tip `[up, lat, s]` (mm) | Max Pen (mm) | Plan Max Ov (mm) | Plan `fclr(s=0)` (mm) | Max Tilt (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 | -0.025 | [0.178, 0.097, -0.025] | 0.0918 | 0.2753 | -0.1468 | 1.11 | 19 | `stall_lead_cap` |
| 1 | 0 | -0.143 | [-0.55, 0.058, -0.143] | 0.0035 | 0.7664 | -0.7974 | 1.40 | 20 | `stall_lead_cap` |
| 2 | 0 | -0.141 | [-0.345, 0.148, -0.141] | 0.0030 | 1.0197 | -1.0026 | 1.37 | 19 | `stall_lead_cap` |
| 3 | 0 | -0.013 | [-0.197, 0.11, -0.013] | 0.0014 | 1.6343 | -1.6954 | 1.02 | 20 | `stall_lead_cap` |
| 4 | 0 | -0.122 | [-0.737, 0.24, -0.122] | 0.0192 | 0.4503 | -0.4041 | 1.28 | 19 | `stall_lead_cap` |
| 5 | 0 | 0.056 | [0.041, -0.087, 0.056] | 0.0389 | 0.0597 | 0.0296 | 0.56 | 20 | `stall_lead_cap` |
| 6 | 0 | -0.158 | [-0.766, 0.124, -0.158] | 0.0026 | 0.5575 | -0.5832 | 1.48 | 19 | `stall_lead_cap` |
| 7 | 0 | -0.121 | [-0.191, -0.112, -0.121] | 0.0003 | 0.4123 | -0.3531 | 1.15 | 19 | `stall_lead_cap` |
| 8 | 0 | -0.115 | [-0.714, 0.26, -0.115] | 0.0277 | 0.4584 | -0.416 | 1.28 | 19 | `stall_lead_cap` |
| 9 | 0 | -0.157 | [0.059, -0.237, -0.157] | 0.0025 | 0.9245 | -0.949 | 1.49 | 19 | `stall_lead_cap` |
| 10 | 0 | 0.495 | [-0.078, -0.094, 0.495] | 0.1694 | 0.1007 | 0.0218 | 0.93 | 13 | `penetration_0.169_mm` |
| 11 | 0 | -0.012 | [-0.213, 0.127, -0.012] | 0.0015 | 1.9021 | -1.9428 | 1.00 | 20 | `stall_lead_cap` |
| 12 | 0 | -0.097 | [-0.728, 0.157, -0.097] | 0.0252 | 0.3954 | -0.3142 | 1.11 | 19 | `stall_lead_cap` |
| 13 | 0 | -0.087 | [-0.787, -0.213, -0.087] | 0.0214 | 0.3584 | -0.2519 | 1.12 | 19 | `stall_lead_cap` |
| 14 | 0 | 0.112 | [-0.03, 0.081, 0.112] | 0.2235 | 0.1438 | 0.0095 | 1.07 | 13 | `penetration_0.223_mm` |
| 15 | 0 | -0.000 | [0.059, -0.085, -0.0] | 0.1025 | 0.2126 | -0.074 | 1.01 | 12 | `penetration_0.101_mm` |

### 4.4 Interpretation of `id 5` and `id 10` (The Only 2 Statically Feasible Poses)

- **INTERPRETATION:** On `id 5`, `pivot5dof_r2` held a constant orientation (`roll = +0.90°`, `yaw = -0.37°`), passed the sharp body lip cleanly, scraped `jack/left` (`pen = 0.0796 mm`), got deflected vertically downward by `-0.039 mm`, and stalled at `s = 2.024 mm` (`pen = 0.089 mm`, `tilt = 0.37°`) right at the sharp latch front face.
- **INTERPRETATION:** On `id 5`, `pivot5dof_r2b`'s DP corridor reduced static max overlap to `0.0597 mm` (`fclr = +0.0296 mm`), but rotating `yaw` from `-0.45° -> -0.56°` between `s = 0.0` and `0.5 mm` shifted `lat` from `-0.043 -> -0.092 mm` and hooked the sharp `jack/left` edge at `s = 0.058 mm` (`pen = 0.039 mm`).
- **CONCLUSION:** Even the 2 statically feasible combined set-1 poses leave only `~19–41 µm` of sharp-edge margin, smaller than the `~40 µm` contact deflection experienced during rigid-body entry in PhysX.

---

## 5. PERCEPTION-IN-THE-LOOP Runs (Strictly Separate from Oracle Tables)

- **FACT:** M1 (ArUco) + P1b (plug keypoints) on rendered IMX219 frames aimed the arm. **No true Isaac poses were used for aiming, planning, per-trial gravity calibration, or stall detection.** True Isaac USD poses scored ADR 0005 only.
- **FACT:** Per-trial perception traces for `pivot5dof_r2b_perception` are stored under `results_from_antigravity/round2b_full_set1_perception_traces/` (17 files).

### 5.1 Aggregate Perception-in-the-Loop Summary

| Controller | `zero` | `translation_only` | Combined `full_set1` |
|---|---|---|---|
| `pivot5dof_v6_perception` (Round 1) | 0 / 1 | 0 / 16 | **0 / 16** |
| `pivot5dof_r2b_perception` (Round 2, with traces) | 0 / 1 | — | **0 / 16** |

### 5.2 Per-Trial Table: `pivot5dof_r2b_perception` (`round2b_full_set1_perception_results.json`)

| set-1 id | Success | Post-Hold Depth (mm) | Tip `[up, lat, s]` (mm) | Max Pen (mm) | M1/P1b Align Valid | M1 Align Axis Err (°) | Steps | Abort / Failure Reason |
|---|---|---|---|---|---|---|---|---|
| 0 | 0 | -0.239 | [0.382, 0.503, -0.239] | 0.0030 | True/True | 1.522 | 24 | `stall_lead_cap_est` |
| 1 | 0 | -0.281 | [0.775, -0.59, -0.281] | 0.0381 | True/True | 0.882 | 29 | `stall_lead_cap_est` |
| 2 | 0 | -0.290 | [0.201, -0.058, -0.29] | 0.0008 | True/True | 2.483 | 23 | `stall_lead_cap_est` |
| 3 | 0 | -0.413 | [-0.18, -0.084, -0.413] | 0.0011 | True/True | 3.777 | 29 | `stall_lead_cap_est` |
| 4 | 0 | -0.010 | [-0.574, 0.391, -0.01] | 0.2274 | True/True | 3.158 | 16 | `penetration_0.197_mm` |
| 5 | 0 | -0.084 | [-0.387, -0.031, -0.084] | 0.2890 | True/True | 1.847 | 20 | `penetration_0.288_mm` |
| 6 | 0 | -0.016 | [-1.082, 0.439, -0.016] | 0.0020 | True/True | 0.492 | 21 | `stall_lead_cap_est` |
| 7 | 0 | -0.394 | [0.792, 0.219, -0.394] | 0.0012 | True/True | 3.54 | 33 | `stall_lead_cap_est` |
| 8 | 0 | -0.103 | [0.721, 0.29, -0.103] | 0.0251 | True/True | 1.629 | 23 | `stall_lead_cap_est` |
| 9 | 0 | -0.416 | [-0.461, 0.306, -0.416] | 0.0023 | True/True | 0.302 | 19 | `stall_lead_cap_est` |
| 10 | 0 | -0.503 | [0.571, 0.33, -0.503] | 0.0016 | True/True | 2.669 | 23 | `stall_lead_cap_est` |
| 11 | 0 | -0.487 | [0.078, 0.407, -0.487] | 0.0020 | True/True | 0.468 | 43 | `stall_lead_cap_est` |
| 12 | 0 | -0.205 | [-0.61, 0.593, -0.205] | 0.0034 | True/True | 1.229 | 26 | `stall_lead_cap_est` |
| 13 | 0 | -0.259 | [-0.121, -0.02, -0.259] | 0.0009 | True/True | 0.927 | 22 | `stall_lead_cap_est` |
| 14 | 0 | -0.183 | [0.577, 0.336, -0.183] | 0.1199 | True/True | 1.326 | 21 | `penetration_0.115_mm` |
| 15 | 0 | -0.257 | [-1.207, 0.296, -0.257] | 0.0034 | True/True | 1.127 | 20 | `stall_lead_cap_est` |

- **MEASUREMENT / INTERPRETATION:** On `pivot5dof_r2b_perception` combined `full_set1`, M1 align axis error spanned `0.302°`–`3.777°` (median `1.522°`), which the 5-DOF arm's `-2.40×` roll/yaw coupling amplifies into phantom roll before entry (up to `~9°` in this run).

---

## 6. Key Findings & Exit Status

- **CONCLUSION:** Reaching **≥ 10 / 16** on the frozen combined set-1 poses is **mathematically impossible** on the unmodified 5-DOF arm + sharp-box fixture + ADR 0005 (`0.1 mm` penetration budget), regardless of controller or search algorithm, because **14 / 16** poses have **zero** collision-free seated configurations (`min_ov = 0.1316–1.8164 mm > 0.1 mm`).
- **CONCLUSION:** **Phase 7 is NOT complete.** Phase 8 remains **closed**. No `joint_6`, hardware, voice/LLM/VLA, or ADR 0005 relaxation was used.
- **INTERPRETATION:** To reach `>= 10 / 16` in a future explicitly approved contract change (outside current Phase 7 rules), at least one of the following structural changes would be required:
  1. Independent wrist roll actuation (e.g. adding `joint_6`, currently forbidden) to break the `-2.40×` Pfaffian roll/yaw coupling.
  2. Reducing the combined roll/grasp-rotation randomization envelope inside the rigid-box insertion window (`|roll| <= ~1.0°` sharp-edge entry limit).
  3. Adding a realistic chamfered RJ45 jack entry or passive wrist compliance.
  4. For perception-in-the-loop: achieving sub-`0.3°` port & plug orientation estimation.

---

## 7. Round 2 Artifact SHA-256 Checksums

| Artifact | SHA-256 |
|---|---|
| `results_from_antigravity/round2_global_5dof_search.json` | `b1f0cfd40728c640b1e2627c74066d99b2d1b31bbe735d2da55e291c80b84a75` |
| `results_from_antigravity/round2_impossibility_proof.json` | `515e2ff315f6b2ee43a78b903d6b8690a4497cf9dc7ec85fae95daf22eb6b7ad` |
| `results_from_antigravity/round2_usd_verification.json` | `a9e4d7b737864f7b476036b7064437b8cf8e9f96be42c8965efa49a9ae614beb` |
| `results_from_antigravity/round2_full_set1_oracle_config.json` | `783725e6eac8c494c85ad901b62b0e21d72c7176864e074259c4dfa8c54088c0` |
| `results_from_antigravity/round2_full_set1_oracle_results.json` | `5c29117b4d1d9397ca538136b900cd71830cade9c0ef9799c0f7667f2029a74f` |
| `results_from_antigravity/round2b_full_set1_oracle_config.json` | `5381aa4a84be957dcdb48a04d104286686c0533e4d476e30d3d26e3a3c6a3c52` |
| `results_from_antigravity/round2b_full_set1_oracle_results.json` | `cd575e9a5e5440fd69121e30b2979bd93b1bf6afba3ff268836122e199c5e840` |
| `results_from_antigravity/round2b_full_set1_perception_config.json` | `09835ac2b52fc3f2eb108afc049694073d50731ed6bb4ac35cd3a9d12f724337` |
| `results_from_antigravity/round2b_full_set1_perception_results.json` | `916dbaeff73e46aaea87eb18f49f0066d4c4229349a3a297e9636e8bc29a515c` |

