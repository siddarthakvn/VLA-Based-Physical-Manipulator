# Experiment: Phase 7 oracle zero-randomization control

## Metadata

- **Experiment ID:** phase7-zero-control
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

On the Phase 7 oracle runner, with jack and grasp randomization set to zero, does scripted teacher v8 seat under ADR 0005? After pose apply, `world.reset()`, and physics, do the commanded jack and grasp poses remain?

## Hypothesis

Label: HYPOTHESIS

The Phase 6 Lab teacher is **6 / 6** on translation offsets. The Phase 7 teacher was **0 / 16** on set 1. A zero-randomization control on the Phase 7 runner may still fail if the runner itself differs from `InsertEnv`. Pose may be lost at `world.reset()`. Both are untested in this experiment.

## Baseline

- Phase 6 Lab teacher: **6 / 6** (`insert_teacher_v8.json`), reproduced identically
- Phase 7 set-1 teacher: **0 / 16** (`phase7_oracle.json`)
- These baselines are not this control's result

## Variables

- **Independent:** randomization off; Phase 7 oracle runner and pose path
- **Dependent:** ADR 0005 success; port and grasp residuals after reset and physics
- **Controlled:** teacher v8, true tip, ADR 0005, 0.1 mm budget, cube-frame penetration, supervisor

## Experiment Configuration

- Software: Isaac Sim 5.1.0, existing `~/isaacsim-511-env`
- Simulation
- Config: `robot/reports/data/phase7_zero_control_config.json`, written before the run
- Commands:
  - `~/isaacsim-511-env/bin/python simulation/isaac/check_phase7_pose_after_reset.py`
  - `~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_oracle_zero_control.py simulation/isaac/output/rj45_arm.urdf`

## Metrics

- Teacher zero-control success, true tip, penetration, abort reason
- Port origin and axis residual after reset and physics
- Grasp tip and rotation residual in `tool0` after reset and physics
- Pass/fail against the written ASSUMPTION pose bounds

## Results

Label: MEASUREMENT

Pose after apply, `world.reset()`, and 6 physics steps (`robot/reports/data/phase7_pose_after_reset.json`):

| Pose | Port origin err | Port axis err | Grasp tip err | Grasp rot err | Plug-port tilt | Pass |
|------|-----------------|---------------|---------------|---------------|----------------|------|
| zero | 0.0 mm | 0.0° | ~0 mm | 0.0° | 1.375° | yes |
| set-1 trial 0 | 0.0 mm | 0.0° | ~0 mm | 0.0° | 4.100° | yes |

Both poses stayed inside the written ASSUMPTION bounds. Trial 0 port origin after physics was `[-312.723, -7.629, 104.9]` mm, matching the frozen jack shift from the authored face.

Teacher zero control (`robot/reports/data/phase7_oracle_zero_control.json`): **success**. Start tip `[-0.002, 0.000, -6.000]` mm. First action `[0, 0, 1]`. 21 steps. Tip after hold `[-0.069, 0.030, 14.996]` mm. Penetration `0.001` mm. Supervisor did not abort.

This is one nominal episode on the Phase 7 oracle runner. It is not a Phase 7 set-1 score.

## Interpretation

Label: INTERPRETATION

The Phase 7 oracle runner can seat teacher v8 on the nominal pose. The set-1 teacher **0 / 16** is therefore not explained by a runner that fails with randomization off. Commanded jack and grasp poses survived reset and physics on the two measured poses. Plug-port tilt on set-1 trial 0 was 4.1° after physics; that tilt was not isolated as the insertion failure cause in this control.

## Limitations

Simulation only. One zero trial. Not a Phase 7 set-1 score. Not a robustness claim. No hardware.

## Next Experiment

Depends on the measured pose and teacher control. Do not resume cancelled N1 trials 8–15 as scored.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
