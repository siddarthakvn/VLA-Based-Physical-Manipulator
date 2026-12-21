# Pre-Registered Contract: Round 3b Perception-in-the-Loop (`round3b_perception`)

- **Label:** DEFINITION (written BEFORE any scored Round 3b perception trial runs)
- **Controller:** Frozen `results_from_antigravity/round3_controller.py` (`plan_keyhole_r3`), **identical** to `round3b_oracle_results.json`, paired with the **exact same** one-time nominal free-space `5 µm` gravity calibration (`tol_mm = 0.005`, `max_it = 12`).
- **Aiming mode:** **PERCEPTION-IN-THE-LOOP** (strictly separated from oracle tables):
  - M1 (ArUco) + P1b (plug keypoints) on rendered IMX219 frames aim the arm.
  - NO true Isaac poses are used for aiming, planning, per-trial gravity calibration, or stall detection.
  - True Isaac USD poses are used ONLY for ADR 0005 scoring and score-only perception-error logging.
- **Scoring:** ADR 0005 unchanged (`depth >= 14.0 mm`, `|up| <= 0.5 mm`, `|lat| <= 0.5 mm`, held `1.0 s`, unmodified `safety_supervisor.py` never aborted, `penetration <= 0.1 mm`).
- **Frozen trial list:** `results_from_antigravity/round3b_perception_config.json` (33 trials: `zero` 1, `translation_only` 16, `full_set1` 16; copied verbatim from `recorded/configs/phase7_set1_config.json`, SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`).
- **Traces:** Every trial writes its perception metadata & step-by-step execution trace to `results_from_antigravity/round3b_perception_traces/trial_XX.json`.
- **No-cheating commitment:** No pose edited, no trial dropped, no true pose used to aim/plan/detect stalls, no `joint_6`, no ADR 0005 relaxation, no Round 1 / Round 2 / Round 3a / historical files overwritten.
- **Outputs:**
  - `results_from_antigravity/round3b_perception_results.json`
  - `results_from_antigravity/round3b_perception_traces/trial_XX.json`
