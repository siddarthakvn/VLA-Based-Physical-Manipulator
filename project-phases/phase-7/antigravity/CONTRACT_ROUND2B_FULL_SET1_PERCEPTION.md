# Pre-Registered Contract: `pivot5dof_r2b` DP Corridor Planner, Full Frozen Set-1 (Perception-in-the-Loop)

- **Label:** DEFINITION (written BEFORE running any scored `pivot5dof_r2b_perception` trial)
- **Controller:** Frozen `results_from_antigravity/pivot5dof_r2b.py` (`plan_corridor_r2b`), identical to the oracle run.
- **Aiming mode:** **PERCEPTION-IN-THE-LOOP** (strictly separated from oracle tables):
  - M1 (ArUco) + P1b (plug keypoints) on rendered IMX219 frames aim the arm.
  - NO true Isaac poses are used for aiming, planning, per-trial gravity calibration, or stall detection.
  - True Isaac USD poses are used ONLY for ADR 0005 scoring and score-only perception-error logging.
- **Scoring:** ADR 0005 unchanged (`depth >= 14.0 mm`, `|up| <= 0.5 mm`, `|lat| <= 0.5 mm`, held `1.0 s`, unmodified `safety_supervisor.py` never aborted, `penetration <= 0.1 mm`).
- **Frozen trial list:** `results_from_antigravity/round2b_full_set1_perception_config.json`
  - Trial `0`: `zero` control (nominal pose, reported separately)
  - Trials `1..16`: all 16 frozen combined set-1 poses copied verbatim from `recorded/configs/phase7_set1_config.json` (SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`).
- **Traces:** Every trial writes its step-by-step perception & execution trace to `results_from_antigravity/round2b_full_set1_perception_traces/trial_XX.json`.
- **Expected outcome:** `0 / 16` (both because `14 / 16` poses are kinematically infeasible on the 5-DOF arm under ADR 0005, and because M1 axis error of `1.1–9.8°` injects `2.7–23°` of phantom roll via the `-2.40×` coupling).
- **Outputs:**
  - `results_from_antigravity/round2b_full_set1_perception_results.json`
  - `results_from_antigravity/round2b_full_set1_perception_traces/trial_XX.json`
