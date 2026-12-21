# Phase 7 frozen set-1 evaluation readiness audit

**Date:** 2026-12-20  
**Scope:** audit only. No trial was executed. The frozen set-1 definitions, teacher v8, the safety supervisor, and previous result files were left unchanged. Policies were not retrained.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / CONCLUSION.

This audit prepares a resume of the original frozen set-1 evaluation. It does not resume that evaluation. Missing trials are not scored as failures. No robustness claim is made.

`PROJECT_STATUS.md` and `ENGINEERING_LOG.md` are unchanged.

## 1. Frozen contract and trial list

**FACT.** ADR 0007 freezes set 1: seed `20261220`, 16 trials, jack translation in the Phase 5 box, jack roll ±2°, jack yaw and pitch ±5°, grasp shift and grasp rotation within the Phase 4 bounds, ADR 0005, and the 0.1 mm penetration budget. Oracle scores and perception-in-the-loop scores stay in separate tables.

**FACT.** The frozen list is `robot/reports/data/phase7_set1_config.json`. The evaluation definition is `robot/reports/data/phase7_set1_eval_config.json`.

**MEASUREMENT.** SHA-256 of the live frozen list is `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`. That hash matches the stopped-run snapshot `experiments/2026-12-19-phase7-stopped-234434/configs/phase7_set1_config.json` and the snapshot hash record. The live eval config, ADR 0007, freeze script, `phase7_scene.py`, teacher v8 source, and safety supervisor also match the snapshot byte for byte.

**COMPUTED.** Redrawing seed `20261220` with `numpy.random.default_rng` and the freeze-script ranges reproduces all 16 stored trial rows exactly.

| id | jack shift mm | jack rot deg `[roll, yaw, pitch]` | grasp shift mm | grasp rot deg |
|----|---------------|-----------------------------------|----------------|---------------|
| 0 | -2.723, -2.555, 4.9 | -1.51, 0.544, 2.129 | 0.752, 0.135, -0.07 | -1.836, 0.187, 0.937 |
| 1 | -0.343, 3.314, 1.17 | 1.622, -3.575, 0.49 | 0.785, -0.138, -0.98 | 0.328, -2.158, 2.81 |
| 2 | -2.035, -5.984, -2.334 | 0.508, -3.38, -2.501 | -0.873, 0.043, 0.615 | 1.881, -1.846, -3.118 |
| 3 | -0.339, -2.731, 3.391 | 1.04, -3.11, -1.026 | -0.642, 0.14, -1.708 | 2.619, 1.047, 4.225 |
| 4 | -0.87, -1.197, 0.573 | 0.317, 3.172, 4.875 | 0.015, 0.179, -0.442 | 1.688, -1.111, -4.817 |
| 5 | -2.329, 0.266, 1.566 | -0.846, 3.051, -1.063 | -0.779, -0.291, 1.366 | 2.646, -1.707, 4.075 |
| 6 | -2.478, 1.998, -0.564 | -1.386, 2.367, 1.332 | 0.011, -0.035, 0.752 | 0.818, 0.246, -3.6 |
| 7 | 1.449, -1.338, -1.794 | -0.929, -1.887, -4.098 | 0.874, 0.23, -0.659 | 1.648, 2.003, -3.312 |
| 8 | -2.641, 3.038, -1.208 | 1.619, 4.02, 2.566 | 0.297, 0.039, -0.416 | 2.513, 2.961, -4.628 |
| 9 | 1.146, -0.963, -3.407 | 1.409, 3.715, -4.158 | -0.722, 0.025, 0.184 | -1.638, 2.285, 0.075 |
| 10 | -2.954, 3.657, 4.3 | -1.571, -4.981, -4.211 | 0.969, -0.144, 1.92 | -2.946, 0.652, 0.835 |
| 11 | -2.003, -3.791, 2.85 | -0.112, -4.943, -2.682 | 0.127, 0.242, -1.812 | 2.204, -2.033, 3.137 |
| 12 | 1.717, -1.706, 1.687 | 1.398, 2.091, 1.512 | -0.451, 0.217, 0.004 | -2.029, 0.225, 0.444 |
| 13 | -2.915, -4.601, 4.739 | -1.56, -3.964, 3.853 | 0.145, 0.293, 0.985 | 0.801, -0.609, -4.421 |
| 14 | 2.016, 2.582, -4.47 | -1.346, 0.599, -3.701 | 0.935, -0.01, -1.727 | -0.973, 2.205, 3.834 |
| 15 | -2.531, -5.286, -4.061 | 1.594, 1.657, 4.993 | -0.716, 0.198, -1.18 | 1.754, 2.359, -0.025 |

**CONCLUSION.** The original frozen trial definitions have not changed.

## 2. Valid completed scores

A completed score requires a stored trial row whose pose matches the frozen list, a success flag, and a recorded reason or ADR 0005 fields. A log fragment without a stored trial row is not a score.

### 2.1 Scripted oracle teacher

**MEASUREMENT.** `robot/reports/data/phase7_oracle.json` is `complete: true`, `smoke: false`. Teacher block: `oracle_teacher_v8`, `n: 16`, `successes: 0`. All 16 ids are present. Every stored pose matches the frozen list. File hash matches the snapshot: `690d0ec9ea2e6e0a65f3b37eb614d0bc84553ffa12014cc217f778e4c57de46d`.

| id | success | reason |
|----|---------|--------|
| 0 | false | `penetration_0.147_mm` |
| 1 | false | `success_definition` |
| 2 | false | `success_definition` |
| 3 | false | `success_definition` |
| 4 | false | `success_definition` |
| 5 | false | `penetration_1.504_mm` |
| 6 | false | `success_definition` |
| 7 | false | `penetration_0.274_mm` |
| 8 | false | `success_definition` |
| 9 | false | `penetration_0.537_mm` |
| 10 | false | `success_definition` |
| 11 | false | `success_definition` |
| 12 | false | `penetration_0.108_mm` |
| 13 | false | `success_definition` |
| 14 | false | `penetration_0.230_mm` |
| 15 | false | `penetration_0.387_mm` |

**CONCLUSION.** Scripted oracle teacher has 16 valid completed scores. Measured count: **0 / 16**. Remaining trials: **0**.

### 2.2 Learned oracle policy

**MEASUREMENT.** The same oracle file stores the learned block separately: `insert_oracle_v12_round_0_oracle`, checkpoint `simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt`, `n: 16`, `successes: 0`. Poses match the frozen list. Checkpoint hash `38fba8a0d3a20dec0f83ed5c6b9c4a8c246b3db626c49dd9a3be3a96c1bf5316` matches the snapshot copy.

| id | success | reason |
|----|---------|--------|
| 0 | false | `penetration_0.117_mm` |
| 1 | false | `success_definition` |
| 2 | false | `success_definition` |
| 3 | false | `success_definition` |
| 4 | false | `success_definition` |
| 5 | false | `penetration_0.791_mm` |
| 6 | false | `success_definition` |
| 7 | false | `success_definition` |
| 8 | false | `success_definition` |
| 9 | false | `success_definition` |
| 10 | false | `success_definition` |
| 11 | false | `success_definition` |
| 12 | false | `penetration_0.156_mm` |
| 13 | false | `tip_step_1.00_gt_1.0` |
| 14 | false | `penetration_0.278_mm` |
| 15 | false | `success_definition` |

**CONCLUSION.** Learned oracle policy has 16 valid completed scores. Measured count: **0 / 16**. Remaining trials: **0**. This is an oracle score, not a perception-in-the-loop score.

### 2.3 Learned perception-in-the-loop policy

**MEASUREMENT.** `robot/reports/data/phase7_policy_perception.json` is `complete: true`, `smoke: false`, `n: 16`, `successes: 0`. All 16 ids are present. Poses match the frozen list. File hash matches the snapshot: `f245e4d63c7882bcfa2803a7652d4a3afb33ee23bc72d01640f9bdb5d680a39b`. Each row records M1/P1b look fields, true-tip hold poses, penetration, and ADR 0005 flags.

| id | success | reason |
|----|---------|--------|
| 0 | false | `step_budget` |
| 1 | false | `tracking` |
| 2 | false | `step_budget` |
| 3 | false | `step_budget` |
| 4 | false | `step_budget` |
| 5 | false | `penetration_0.102_mm` |
| 6 | false | `step_budget` |
| 7 | false | `step_budget` |
| 8 | false | `step_budget` |
| 9 | false | `penetration_0.757_mm` |
| 10 | false | `step_budget` |
| 11 | false | `step_budget` |
| 12 | false | `step_budget` |
| 13 | false | `step_budget` |
| 14 | false | `penetration_0.232_mm` |
| 15 | false | `step_budget` |

**CONCLUSION.** Learned perception-in-the-loop policy has 16 valid completed scores. Measured count: **0 / 16**. Remaining trials: **0**.

### 2.4 Scripted perception-in-the-loop baseline

**MEASUREMENT.** `robot/reports/data/phase7_n1_perception.json` is `complete: false`, `smoke: false`, `n: 8`, `successes: 0`. File hash matches the snapshot: `1208eb665d16ca8623a2fb5e92ba1b0d7fc965e0f1660134f0201df230f5c5bf`. Stored ids are 0–7. Poses match the frozen list.

| id | completed | success | reason | notes |
|----|-----------|---------|--------|-------|
| 0 | yes | false | `penetration_0.100_mm` | stored penetration 0.100424 mm |
| 1 | yes | false | `tracking` | approach abort |
| 2 | yes | false | `penetration_0.112_mm` | abort |
| 3 | yes | false | `tracking` | probes 2 |
| 4 | yes | false | `penetration_0.103_mm` | probes 328 |
| 5 | yes | false | `success_definition` | probes 856 |
| 6 | yes | false | `success_definition` | probes 856 |
| 7 | yes | false | `success_definition` | probes 856 |
| 8 | no | — | cancelled | log ends at probe 50; no stored trial row |
| 9–15 | no | — | not run | no stored trial row |

**FACT.** The cancelled N1 log is `simulation/isaac/output/phase7_n1_perception.log`. Its SHA-256 matches the snapshot log. The last lines are trial 8 probe 50. Trial 7 completed and failed `success_definition`.

**CONCLUSION.** Scripted N1 has 8 valid completed scores, all failures. The partial count **0 / 8** is not a 16-trial score. Trial 8 is cancelled and unscored. Trials 9–15 were never run. Remaining N1 trials: **8** (ids 8–15). Those eight trials are not failures.

## 3. Cancelled or never-run trials

| mode | valid completed ids | cancelled | never run | remaining |
|------|---------------------|-----------|-----------|-----------|
| scripted oracle teacher | 0–15 | none | none | 0 |
| learned oracle policy | 0–15 | none | none | 0 |
| learned perception-in-the-loop | 0–15 | none | none | 0 |
| scripted N1 perception | 0–7 | 8 | 9–15 | 8 |

**FACT.** Smoke reports exist and are not scored-set results: `phase7_oracle_smoke.json`, `phase7_policy_perception_smoke.json`, `phase7_n1_perception_smoke.json`, `phase7_pose_smoke.json`.

## 4. Pose application, reset, and scoring

**FACT.** The three original set-1 runners are unchanged from the stopped snapshot:
- `simulation/isaac/eval_phase7_oracle.py`
- `simulation/isaac/eval_phase7_policy_perception.py`
- `simulation/isaac/check_phase7_n1.py`

**FACT.** Each runner applies `phase7_scene.fixture_transform` and `grasp_transform`, then `world.reset()` and re-initializes the articulation. After reset, each scored trial steps physics 6 times before motion. Oracle aiming uses the settled true port. N1 and learned perception aiming use M1 and same-image P1b. True Isaac poses score.

**FACT.** All three runners use the same ADR 0005 test: post-hold depth ≥ 14 mm, `|up|` and `|lateral|` ≤ 0.5 mm, hold backup ≤ 1.0 mm, supervisor never aborted, penetration ≤ 0.1 mm. Penetration is cube-frame overlap from `phase7_scene.penetration_mm`. The supervisor abort budget remains 0.1 mm.

**FACT.** Teacher v8 source and the v12 round-0 checkpoint are unchanged. Perception weights are present and match the stopped-run inventory:
- `simulation/isaac/output/models/p1_keypoints.pt` `442cef1d775d08a2ec892d0060992bf5c44342316df96f84b3058e3f65c1da54`
- `simulation/isaac/output/models/m3_keypoints.pt` `5d45fe708bc0c2160f51dca10fd6acbed0f236ef4c042626323bb085e7d6f482`

**CONCLUSION.** Pose application, reset behaviour, and scoring criteria in the original set-1 runners are unchanged from the frozen evaluation.

## 5. Required evaluation modes and separate reporting

ADR 0007 and the frozen eval config name four modes:

| mode | controller id | runner | aiming | report file | remaining |
|------|---------------|--------|--------|-------------|-----------|
| scripted oracle teacher | `oracle_teacher_v8` | `simulation/isaac/eval_phase7_oracle.py` | true port and true tip | `robot/reports/data/phase7_oracle.json`, teacher block | 0 |
| learned oracle policy | `insert_oracle_v12_round_0_oracle` | `simulation/isaac/eval_phase7_oracle.py` | true port and true tip | `robot/reports/data/phase7_oracle.json`, policy block | 0 |
| scripted perception baseline | `phase5_n1_perception` | `simulation/isaac/check_phase7_n1.py` | M1 and same-image P1b, N1 search | `robot/reports/data/phase7_n1_perception.json` | 8 |
| learned perception policy | `insert_oracle_v12_round_0_perception` | `simulation/isaac/eval_phase7_policy_perception.py` | perceived approach, then policy on perceived tip | `robot/reports/data/phase7_policy_perception.json` | 0 |

**FACT.** The oracle file labels the teacher block as a scripted controller, not a learned policy and not a perception score. The learned oracle block is labelled as true-tip scoring, not perception-in-the-loop. The two perception files are separate from the oracle file.

**CONCLUSION.** The stored records already keep oracle and perception-in-the-loop results separate. A resumed evaluation must keep that separation.

## 6. Diagnostic records are not set-1 scores

Later Phase 7 diagnostics used teacher v8 on subsets that are not the frozen set-1 list. They do not add or replace set-1 scores.

| record | measured count | why it is not a set-1 score |
|--------|----------------|-----------------------------|
| translation-only | 0 / 4 | first four set-1 translations only; rotation and grasp zero |
| translation sweep | 10 / 20 | scaled translations; rotation and grasp zero |
| axis isolation | 17 / 25 | single-axis translations; rotation and grasp zero |
| Y-axis clearance | no insertion score | measurement of existing traces |
| roll validation | 9 / 17 | grasp-roll diagnostic, not set 1 |
| stop-on-stall | 4 insertion successes / 26 | paired diagnostic modes, not set 1 |
| rotation-only | 22 / 49 | isolated set-1 rotation components; translation and grasp zero |

**FACT.** The rotation-only report states that its 22 / 49 tally is not a Phase 7 set-1 score. Combined set-1 poses, with translation, all three rotations, and grasp together, were not re-scored by that diagnostic.

**FACT.** Phase 5 and Phase 6 baselines remain comparison records only: scripted perception N1 **1 / 8** (`insertion_trials.json`), learned perception **0 / 8** (`insert_policy_perception.json`), learned oracle offsets **5 / 6** (`insert_eval_v12_offsets.json`), scripted teacher **6 / 6** (`insert_teacher_v8.json`). Those files match the stopped-run copies. They are not Phase 7 set-1 results.

## 7. Runner compatibility and blockers

The original runners still match the frozen contract for trial source, pose application, ADR 0005, the 0.1 mm budget, cube-frame penetration, and separate oracle versus perception reports.

They are not ready to resume the unfinished N1 trials as written.

**Blocker 1. The N1 runner cannot resume.** `check_phase7_n1.py` always starts at the first frozen trial and writes `robot/reports/data/phase7_n1_perception.json` from an empty result list. The original command would re-run ids 0–7 and overwrite the partial record. That conflicts with preserving previous results. There is no start-id or append path.

**Blocker 2. Trial 8 has no resumable state.** The cancelled log ends at probe 50. The runner has no probe-resume path. A remaining-trial run must start trial 8 from the beginning. The probe-50 log is not a score.

**Blocker 3. The completed runners also overwrite fixed report paths.** Re-running `eval_phase7_oracle.py` or `eval_phase7_policy_perception.py` would overwrite the completed 16-trial records. Those modes have no remaining unscored trials. They should not be re-run unless a separate written decision asks for a repeat, and any repeat must use new output paths.

**Blocker 4. A resume procedure is not yet written.** Before any N1 run, a written plan must preserve the current partial JSON and log, score only ids 8–15, and keep the completed ids 0–7 as the existing measured failures. This audit does not create that runner and does not execute trials.

No missing asset blocks the audit. The URDF, scene, teacher config, v12 checkpoint, and perception weights are present.

Recorded runner properties that were already part of the original Phase 7 path, and are not new contract changes:
- Oracle `command_delta` does not retry a supervisor reject at half step. One learned-oracle trial aborted `tip_step_1.00_gt_1.0`.
- Some N1 abort rows store `success`, `reason`, tip, and penetration without the four ADR 0005 boolean fields. Those rows are still completed failures.

## 8. Required commands

Do not run these commands until the blockers above are resolved and a resume is explicitly requested. The original commands overwrite the live report files.

Original scored commands, recorded from the stopped run:

```bash
~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_oracle.py simulation/isaac/output/rj45_arm.urdf
~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_policy_perception.py simulation/isaac/output/rj45_arm.urdf
~/isaacsim-511-env/bin/python -u simulation/isaac/check_phase7_n1.py simulation/isaac/output/rj45_arm.urdf
```

Readiness status of those commands:

| command | remaining scored trials | safe to run now |
|---------|-------------------------|-----------------|
| oracle teacher and learned oracle | 0 | no; would overwrite `phase7_oracle.json` |
| learned perception policy | 0 | no; would overwrite `phase7_policy_perception.json` |
| scripted N1 | 8 | no; would restart at trial 0 and overwrite the partial N1 record |

A later N1 resume, if approved, needs a written command that preserves the existing partial record and scores only ids 8–15. That command does not exist yet.

## 9. Readiness conclusion

**CONCLUSION.** The frozen set-1 list, pose application, reset, and ADR 0005 scoring are unchanged.

**CONCLUSION.** Valid completed scores exist for all 16 trials of the scripted oracle teacher (**0 / 16**), the learned oracle policy (**0 / 16**), and the learned perception-in-the-loop policy (**0 / 16**). Those three modes have **0** remaining trials.

**CONCLUSION.** Scripted N1 has valid completed scores only for ids 0–7, all failures. Trial 8 was cancelled. Trials 9–15 were never run. Remaining N1 trials: **8**. The unfinished trials are not failures.

**CONCLUSION.** The evaluation is not ready to resume. The existing N1 runner would overwrite the partial record and cannot score only the remaining trials. No trial was executed for this audit.
