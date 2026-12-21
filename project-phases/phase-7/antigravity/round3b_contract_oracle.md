# Pre-Registered Contract: Round 3b Oracle (`round3_controller` + 5 µm Gravity Calibration)

- **Label:** DEFINITION (written BEFORE any scored Round 3b trial runs)
- **Single-variable root-cause fix vs Round 3a (`round3_oracle_results.json`):**
  - Round 3a traces showed `-0.023` to `-0.070 mm` steady vertical sag even on `zero` (zero contact), causing `translation_only src 10, 11`, `rotation_only src 15`, and `full_set1 id 5` to stop at `s = 2.02–2.04 mm` right on the sharp latch front face, and `grasp_only src 2, 7` to stop at `s = 0.04–0.05 mm`.
  - Root cause found in `workspace/simulation/isaac/gravity_ff.py:17`: `HOLD_TIP_TOL_MM = 0.25` mm (`250 µm`), causing the one-time nominal free-space gravity calibration to stop far above the `±80 µm` latch clearance window.
  - Round 3b keeps `results_from_antigravity/round3_controller.py` (`plan_keyhole_r3`, `up_center_mm = 0.015 mm`) **frozen and unchanged**, and tightens the **one-time nominal free-space** `measure_bias` tolerance from `0.25 mm` to `0.005 mm` (`max_it = 12`, strictly inside `round3b_eval_oracle.py`; `workspace/` untouched). Also fits `grav_gains` via a single free-space `s = -6 mm` calibration (zero trial poses used).
- **Aiming mode:** ORACLE (true Isaac Sim `port_prim` and `tip_in_tool` poses used for planning). Strictly separated from perception-in-the-loop tables.
- **Scoring:** ADR 0005 unchanged (`depth >= 14.0 mm`, `|up| <= 0.5 mm`, `|lat| <= 0.5 mm`, held `1.0 s`, unmodified `safety_supervisor.py` never aborted, `penetration <= 0.1 mm`).
- **Frozen trial list:** `results_from_antigravity/round3b_oracle_config.json` (65 trials: `zero` 1, `translation_only` 16, `rotation_only` 16, `grasp_only` 16, `full_set1` 16; copied verbatim from `recorded/configs/phase7_set1_config.json`, SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`).
- **No-cheating commitment:** No pose edited, no trial dropped, no `joint_6`, no ADR 0005 relaxation, no rescoring, no Round 1 / Round 2 / Round 3a / historical files overwritten.
- **Outputs:**
  - `results_from_antigravity/round3b_oracle_results.json`
  - `results_from_antigravity/round3b_oracle_traces/trial_XX.json`
