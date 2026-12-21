# Pre-Registered Contract: `pivot5dof_r2b` DP Corridor Planner, Full Frozen Set-1 (Oracle)

- **Label:** DEFINITION (written BEFORE running any scored `pivot5dof_r2b` trial)
- **Controller:** `results_from_antigravity/pivot5dof_r2b.py` (`plan_corridor_r2b`)
  - General 5-DOF dynamic-programming corridor planner searching smooth per-depth `(lat(s), yaw(s))` over `s_nodes = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0, 7.5, 10.0, 12.5, 14.5] mm` (zero trial-specific logic or hardcoding).
  - Analytical URDF gravity feed-forward (`urdf_gravity.py`) calibrated once at nominal free-space `s = -6 mm`.
  - Smooth 120 Hz ramp (`0.15 s`) + settle hold (`0.15 s`) per waypoint.
  - Unmodified `workspace/simulation/isaac/safety_supervisor.py` on every command.
- **Aiming mode:** ORACLE (true Isaac Sim `port_prim` and `tip_in_tool` poses used for planning). Strictly separated from perception-in-the-loop tables.
- **Scoring:** ADR 0005 unchanged, scored on true Isaac Sim poses (`depth >= 14.0 mm`, `|up| <= 0.5 mm`, `|lat| <= 0.5 mm`, held `1.0 s`, `safety_supervisor` never aborted, `penetration <= 0.1 mm`).
- **Frozen trial list:** `results_from_antigravity/round2b_full_set1_oracle_config.json`
  - Trial `0`: `zero` control (nominal pose, reported separately)
  - Trials `1..16`: all 16 frozen combined set-1 poses copied verbatim from `recorded/configs/phase7_set1_config.json` (SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`).
- **No-cheating commitment:** No pose edited, no trial dropped, no `joint_6`, no ADR 0005 relaxation, no rescoring. Earlier Round 1, Round 2 `pivot5dof_r2`, and historical `0 / 16` results stay untouched.
- **Expected outcome:** Offline `pivot5dof_r2b` achieves `max_ov = 0.0597 mm, fclr = +0.0296 mm` on `id 5` and `max_ov = 0.1007 mm, fclr = +0.0218 mm` on `id 10`; `14 / 16` poses remain statically infeasible (`0.132–1.816 mm` minimum overlap even ignoring path). Expected measured `full_set1` score: `0 / 16`, `1 / 16`, or `2 / 16`.
- **Outputs:**
  - `results_from_antigravity/round2b_full_set1_oracle_results.json`
  - `results_from_antigravity/round2b_full_set1_oracle_traces/trial_XX.json`
