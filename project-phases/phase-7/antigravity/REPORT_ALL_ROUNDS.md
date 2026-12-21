# Phase 7 Consolidated Master Report — All Rounds (Round 1, Round 2, Round 3)

> [!IMPORTANT]
> **Phase 7 is NOT complete.** Phase 8 remains **closed**. Target **≥ 10 / 16** on frozen combined set-1 was **NOT reached**, and Round 2 proved why it is mathematically impossible on the unmodified 5-DOF arm + sharp-box jack + ADR 0005 (`0.1 mm` penetration budget). No robustness, `10 / 16`, `16 / 16`, or sim-to-real claim is made.

## 1. Executive Summary

- **FACT:** All three evaluation rounds (`REPORT.md`, `REPORT_ROUND2.md`, `REPORT_ROUND3.md`) are complete and preserved untouched inside `/home/kvn/phase 7 evaluation/results_from_antigravity/`.
- **MEASUREMENT (best single oracle controller, `round3b`):** `zero` **1 / 1**, `translation_only` **12 / 16**, `rotation_only` **0 / 16**, `grasp_only` **4 / 16**, **`full_set1` 1 / 16** (`source_set1_id = 5`, tip `[0.018, -0.036, 14.411] mm`, max pen `0.0699 mm`, max tilt `0.41°`, held `1.0 s`, `aborted = False`). This is the **first-ever genuine non-zero success** on the frozen combined set-1 poses under unchanged ADR 0005.
- **MEASUREMENT (best perception-in-the-loop, separate table, `round3b_perception`):** `zero` **0 / 1**, `translation_only` **0 / 16**, `full_set1` **0 / 16** (33 / 33 perception traces stored).
- **COMPUTED:** On the unmodified 5-DOF arm (`joint_1..joint_5`, no `joint_6`), global multi-start IK (`round2_global_5dof_search.json`, `round2_impossibility_proof.json`) found **1 unique IK branch** (elbow-down probe: **0 / 1000** alternatives) and only **2 / 16** combined set-1 poses (`id 5`: `0.0410 mm`, `id 10`: `0.0617 mm`) with any statically feasible seated configuration (`pen <= 0.1 mm`). The other **14 / 16** exceed `0.1 mm` even ignoring the insertion path (`0.1316–1.8164 mm`).
- **MEASUREMENT (live Isaac Sim 5.1.0 USD verification):** Authored `rj45_port` error `0.000000 mm / 0.000000°`, `plug_tip` error `0.000012 mm / 0.000008°`, free-space FK error `0.005853 mm / 0.000091°`, and **`0.000000 mm` exact penetration discrepancy** across all 6 verified poses (`round2_usd_verification.json`).
- **FACT:** Note on two superseded draft configs (no results intentionally run on them): `pivot5dof_v5_perception_config.json` (superseded by `pivot5dof_v6_perception_config.json`) and `round3_perception_config.json` (superseded by `round3b_perception_config.json`, which runs perception on the winning `5 µm` calibration).

---

## 2. All-Rounds ORACLE Table (True-Pose Aiming — Strictly Separate From Perception)

**MEASUREMENT (Isaac Sim 5.1.0, ADR 0005 unchanged, `0.1 mm` penetration budget unchanged, unmodified `safety_supervisor.py`).**

| Round / Controller | `zero` | `translation_only` | `rotation_only` | `grasp_only` | Combined `full_set1` | Best `full_set1` Depth | Pen Aborts (all rows) | Traces |
|---|---|---|---|---|---|---|---|---|
| Historical Teacher v8 (`recorded/`, untouched) | 1 / 1 | 6 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | — | 18 / 49 (factor iso) | — |
| Historical learned oracle `v12` r0 (`recorded/`) | — | — | — | — | **0 / 16** | — | — | — |
| Run 1: `pivot5dof_v1` | 0 / 1 | 3 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | 0.418 mm | 29 / 66 | 66 |
| Run 1: `pivot5dof_v2` | 0 / 1 | 0 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | 0.011 mm | 0 / 66 | 66 |
| Run 1: `pivot5dof_v3` | 1 / 1 | 3 / 16 | 0 / 16 | 0 / 16 | **0 / 16** | 0.006 mm | 0 / 66 | 66 |
| Run 1: `pivot5dof_v4` | 1 / 1 | 7 / 16 | 0 / 16 | 1 / 16 | **0 / 16** | 0.008 mm | 1 / 66 | 66 |
| Run 1: `pivot5dof_v5` | 1 / 1 | 10 / 16 | 0 / 16 | 2 / 16 | **0 / 16** | 0.009 mm | 0 / 66 | 66 |
| Run 1: `pivot5dof_v6` | 1 / 1 | 6 / 16 | 0 / 16 | 2 / 16 | **0 / 16** | 0.009 mm | 0 / 66 | 66 |
| Run 1: `pivot5dof_v7` | 1 / 1 | 12 / 16 | 1 / 16 | 4 / 16 | **0 / 16** | 0.019 mm | 1 / 66 | 66 |
| Run 2: `pivot5dof_r2` (2-D midpoint) | 1 / 1 | — | — | — | **0 / 16** | 2.024 mm | 0 / 17 | 17 |
| Run 2: `pivot5dof_r2b` (DP corridor) | 1 / 1 | — | — | — | **0 / 16** | 0.495 mm | 3 / 17 | 17 |
| Run 3a: `round3_controller` (0.25 mm calib) | 1 / 1 | 11 / 16 | 0 / 16 | 3 / 16 | **0 / 16** | 2.024 mm | 1 / 65 | 65 |
| **Run 3b: `round3_controller` (5 µm calib)** | 1 / 1 | 12 / 16 | 0 / 16 | 4 / 16 | **1 / 16** | 14.411 mm | 1 / 65 | 65 |

### Diagnostic Union Across Completed Oracle Runs (NOT a single-controller score)

- **COMPUTED:** Distinct frozen set-1 `source_set1_id`s seated in *at least one* oracle run (`v1`–`v7`, `r2`, `r2b`, `r3a`, `r3b`):
  - `translation_only`: **13 / 16** — `[0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14]`
  - `rotation_only`: **1 / 16** — `[15]`
  - `grasp_only`: **5 / 16** — `[2, 4, 6, 7, 14]`
  - `full_set1`: **1 / 16** — `[5]`

### Winning Combined `full_set1` Trial (`round3b`, Trial `54`, `source_set1_id = 5`)

- **MEASUREMENT:** `success = True` | `tip_before_hold_mm = [0.0, -0.035, 14.401]` | `tip_after_hold_mm = [0.018, -0.036, 14.411]` | `max_penetration_mm = 0.0699` | `hold_penetration_mm = 0.0671` | `max_tilt_deg = 0.413` | `aborted = False` | `steps = 41`.

---

## 3. All-Rounds PERCEPTION-IN-THE-LOOP Table (Strictly Separate From Oracle)

**MEASUREMENT (M1 ArUco + P1b plug keypoints on rendered IMX219 frames; NO true poses used for aiming, planning, per-trial gravity calibration, or stall detection; true Isaac USD poses score ADR 0005 only).**

| Round / Controller | `zero` | `translation_only` | Combined `full_set1` | Best `full_set1` Depth | `full_set1` M1 Axis Err | Pen Aborts (all rows) | Traces |
|---|---|---|---|---|---|---|---|
| Historical scripted N1 (`recorded/`, untouched) | — | — | **0 / 16** | — | — | 7 / 16 | — |
| Historical learned `v12` r0 (`recorded/`) | — | — | **0 / 16** | — | — | — | — |
| Run 1: `pivot5dof_v6_perception` | 0 / 1 | 0 / 16 | **0 / 16** | -0.000 mm | 0.277°–9.757° (med 1.219°) | 7 / 33 | 0 |
| Run 2: `pivot5dof_r2b_perception` | 0 / 1 | — | **0 / 16** | -0.010 mm | 0.302°–3.777° (med 1.522°) | 4 / 17 | 17 |
| **Run 3b: `round3b_perception` (5 µm calib)** | 0 / 1 | 0 / 16 | **0 / 16** | 0.007 mm | 0.401°–3.654° (med 1.640°) | 8 / 33 | 33 |

- **INTERPRETATION:** M1 orientation noise (`~0.3°–9.8°`) is amplified by the 5-DOF arm's `-2.40×` roll/yaw coupling into phantom plug roll before entry, preventing even the `zero` control from clearing the sharp-box opening under perception aiming.

---

## 4. Key Technical Breakthroughs & Root Causes Found

1. **5-DOF Pfaffian constraint (`roll ≈ -2.40 * yaw`):** `joint_4` roll sits before `joint_5` pitch (`-34°` to `-39°`), creating a 1-D unactuated twist that couples lateral shift, yaw, and roll with only **1 unique IK branch**.
2. **URDF gravity-torque feed-forward (`urdf_gravity.py`) + smooth ramping (`ramp + hold`):** Eliminated `-0.19 mm` gravity sag and `5 Hz` PD ringing (`free_space_m15_err_mm = 0.0080 mm`).
3. **`gravity_ff.py:17` tolerance bottleneck (`HOLD_TIP_TOL_MM = 0.25 mm`):** Tightening the one-time nominal free-space calibration from `250 µm` to `5 µm` in `round3b` cleared the sharp latch front face at `s = 2.0 mm` and unlocked the first-ever genuine combined `full_set1` success (`id 5`, `1 / 16`).
4. **Verified mathematical ceiling (Round 2):** Exact USD-verified 3-D overlap proves **14 / 16** combined set-1 poses cannot sit inside the jack at `s >= 14.0 mm` with `pen <= 0.1 mm` on the unmodified 5-DOF arm regardless of controller.

## 5. Options to Reach ≥ 10 / 16 (Require Explicit Contract Change Outside Phase 7)

- Add independent wrist roll actuation (`joint_6`, currently forbidden) to break the `-2.40×` Pfaffian coupling, **or**
- Shrink combined roll / grasp-rotation randomization into the sharp-edge window (`|roll| <= ~1.0°`), **or**
- Introduce a chamfered RJ45 jack entry or passive wrist compliance.
- For perception-in-the-loop: achieve sub-`0.3°` port and plug orientation estimation.

---

## 6. Reports & Key Artifacts Index (`results_from_antigravity/`)

| Report / Artifact | Purpose | SHA-256 |
|---|---|---|
| `results_from_antigravity/REPORT.md` | Round 1 report (`v1`–`v7` oracle + `v6_perception`) | `9dc9fd123b0baad48558e0cf068e069a47f523740683095eeaaa9f33b1404f2d` |
| `results_from_antigravity/REPORT_ROUND2.md` | Round 2 report (5-DOF impossibility proof + USD check + `r2`/`r2b`) | `8580ee081be5756f8b82c666ae0daaea69e51659e7d70b1640a7c840484b28c3` |
| `results_from_antigravity/REPORT_ROUND3.md` | Round 3 report (all 5 blocks `r3a`/`r3b` + `r3b_perception` + traces) | `59f5ce99c39a711f12de3c337a5e9c1267baa64c6812cbb8b1d869d6113b9069` |
| `results_from_antigravity/round2_global_5dof_search.json` | Global multi-start 5-DOF static feasibility proof (2/16) | `b1f0cfd40728c640b1e2627c74066d99b2d1b31bbe735d2da55e291c80b84a75` |
| `results_from_antigravity/round2_usd_verification.json` | Live Isaac Sim 5.1.0 USD check (0.000000 mm pen diff) | `a9e4d7b737864f7b476036b7064437b8cf8e9f96be42c8965efa49a9ae614beb` |
| `results_from_antigravity/round3_controller.py` | Best frozen 5-DOF controller (`round3_controller`) | `7f5d260626bc45065d5dbb8250ca9929d03cbc05c643b5601db59d736468ee6a` |
| `results_from_antigravity/round3b_oracle_results.json` | Best oracle run (`1/1, 12/16, 0/16, 4/16, 1/16`) | `410a54f688b2826897306d144ab0bcf2951eeb45f3bdfcc638aa63fdfd8577b0` |
| `results_from_antigravity/round3b_perception_results.json` | Latest perception run (`0/1, 0/16, 0/16`, 33 traces) | `e4c10e63681172abf04133cba8b161c21ef1bd7a3d9157784c802f27429d0b09` |
| `recorded/configs/phase7_set1_config.json` | Frozen set-1 list (protected, untouched) | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` |
| `workspace/simulation/isaac/safety_supervisor.py` | Safety supervisor (protected, untouched) | `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca` |
| `workspace/simulation/isaac/check_insert_teacher_v8.py` | Teacher v8 baseline (protected, untouched) | `6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc` |
| `recorded/docs/0005-baseline-insertion-contract.md` | ADR 0005 contract (protected, untouched) | `59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c` |

