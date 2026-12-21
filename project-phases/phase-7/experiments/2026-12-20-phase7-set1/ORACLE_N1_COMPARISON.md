# Phase 7 set-1 oracle teacher versus N1 comparison

**Date:** 2026-12-20  
**Scope:** offline comparison of already stored set-1 records. No Isaac Sim run, no training, and no change to ADR 0005, the frozen trial list, teacher v8, or historical result files.

Labels: FACT / MEASUREMENT / COMPUTED / INTERPRETATION / HYPOTHESIS / CONCLUSION.

This is not a new score. Phase 7 is not complete.

Sources:
- N1: `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json`
- Oracle: `robot/reports/data/phase7_oracle.json`
- Learned perception: `robot/reports/data/phase7_policy_perception.json`
- Frozen poses: `robot/reports/data/phase7_set1_config.json`

## 1. What was compared

**FACT.** All four controllers were scored on the same 16 frozen set-1 poses. Oracle aiming used the true port and true tip. N1 aiming used M1 and same-image P1b, then the Phase 5 N1 search. Scoring used true poses and ADR 0005.

**FACT.** The oracle runner starts each teacher trial from a true-pose align near depth −6 mm. The N1 runner approaches with perception, then searches near the face. The stored final tips are therefore not the same stage. Teacher `success_definition` rows usually stop near the face. N1 search-budget rows retract and hold near the align stand-off.

## 2. Set-level result

| controller | aiming | measured rate |
|------------|--------|---------------|
| scripted oracle teacher v8 | true pose | **0 / 16** |
| learned oracle `insert_oracle_v12` round 0 | true pose | **0 / 16** |
| scripted N1 | perception | **0 / 16** |
| learned perception `insert_oracle_v12` round 0 | perception | **0 / 16** |

**MEASUREMENT.** No teacher hold reached depth 14 mm. Teacher hold depths ranged from −1.922 mm to +0.473 mm.

## 3. Trial-by-trial comparison

Final tip is the stored true-port tip after the trial: N1 abort tip or post-hold tip, teacher post-hold tip. Depth is the third coordinate, millimetres, negative outside the jack.

| id | jack rot `[roll, yaw, pitch]` deg | N1 reason | N1 final tip mm | teacher reason | teacher start tip mm | teacher hold tip mm | teacher steps | same failure family |
|----|-----------------------------------|-----------|-----------------|----------------|----------------------|---------------------|---------------|---------------------|
| 0 | −1.51, 0.544, 2.129 | `penetration_0.100_mm` | −0.628, 0.012, −0.092 | `penetration_0.147_mm` | −0.102, −0.001, −6.016 | 0.210, −0.005, −0.114 | 14 | yes, penetration |
| 1 | 1.622, −3.575, 0.490 | `tracking` | 3.904, 5.652, −25.531 | `success_definition` | −0.087, 0.076, −6.003 | −0.543, −0.327, −1.027 | 80 | no |
| 2 | 0.508, −3.380, −2.501 | `penetration_0.112_mm` | −0.521, −0.214, −0.398 | `success_definition` | −0.149, −0.085, −6.060 | −0.616, −0.597, −1.466 | 80 | no |
| 3 | 1.040, −3.110, −1.026 | `tracking` | −0.150, −0.320, −0.197 | `success_definition` | −0.115, −0.151, −6.047 | 0.953, −0.488, −0.755 | 80 | no |
| 4 | 0.317, 3.172, 4.875 | `penetration_0.103_mm` | −0.955, −0.476, −0.185 | `success_definition` | −0.059, −0.041, −5.933 | −0.208, 0.091, −1.619 | 80 | no |
| 5 | −0.846, 3.051, −1.063 | `success_definition` | 1.620, −0.253, −6.599 | `penetration_1.504_mm` | −0.061, −0.010, −6.034 | 0.831, 0.070, 0.473 | 50 | no |
| 6 | −1.386, 2.367, 1.332 | `success_definition` | 1.399, 0.119, −5.559 | `success_definition` | −0.025, −0.079, −5.978 | −0.556, 0.210, −1.002 | 80 | yes, no seat |
| 7 | −0.929, −1.887, −4.098 | `success_definition` | 2.307, 0.322, −7.090 | `penetration_0.274_mm` | −0.013, 0.116, −5.985 | 0.133, −0.020, 0.032 | 7 | no |
| 8 | 1.619, 4.020, 2.566 | `success_definition` | 2.303, −0.154, −6.270 | `success_definition` | −0.093, −0.108, −5.962 | −0.277, 0.239, −1.703 | 80 | yes, no seat |
| 9 | 1.409, 3.715, −4.158 | `success_definition` | 1.221, −0.209, −6.224 | `penetration_0.537_mm` | 0.069, 0.064, −6.075 | 0.208, 1.656, −1.240 | 71 | no |
| 10 | −1.571, −4.981, −4.211 | `penetration_0.108_mm` | 0.246, 0.586, −0.376 | `success_definition` | −0.241, 0.494, −5.952 | −5.460, −8.786, −1.922 | 80 | no |
| 11 | −0.112, −4.943, −2.682 | `tracking` | 0.579, 0.100, −0.011 | `success_definition` | −0.226, −0.041, −6.047 | 0.658, −0.917, −1.012 | 80 | no |
| 12 | 1.398, 2.091, 1.512 | `penetration_0.101_mm` | 0.393, 1.000, −0.109 | `penetration_0.108_mm` | 0.094, 0.000, −5.969 | 0.318, 0.011, −0.159 | 14 | yes, penetration |
| 13 | −1.560, −3.964, 3.853 | `penetration_0.112_mm` | −0.135, −0.105, −0.041 | `success_definition` | −0.129, 0.167, −6.013 | −0.664, −0.264, −1.014 | 80 | no |
| 14 | −1.346, 0.599, −3.701 | `tracking` | 0.654, 0.065, −0.209 | `penetration_0.230_mm` | 0.112, −0.047, −5.961 | −0.047, 0.000, 0.054 | 8 | no |
| 15 | 1.594, 1.657, 4.993 | `penetration_0.104_mm` | 0.050, −0.191, −0.293 | `penetration_0.387_mm` | −0.252, 0.011, −5.882 | −0.065, 0.006, 0.107 | 7 | yes, penetration |

**COMPUTED.** N1 and the teacher share a failure family on **5 / 16** trials: ids 0, 6, 8, 12, and 15. They differ on the other 11.

Failure-family counts:

| family | N1 | teacher |
|--------|----|---------|
| penetration abort | 7 | 7 |
| tracking abort | 4 | 0 |
| no seat, `success_definition` | 5 | 9 |

**MEASUREMENT.** Teacher start tips were already near the true align pose: every start depth was between −6.075 and −5.882 mm, and the largest start `|up|` or `|lateral|` was 0.494 mm on trial 10. The teacher therefore began closer to the true opening than a perception approach is guaranteed to be.

## 4. What the comparison shows

**MEASUREMENT.** The teacher reached the face region on every trial. On 7 trials it then aborted on penetration, with hold depths from −0.159 mm to +0.473 mm. On 9 trials it used all 80 steps and held at depths from −1.922 mm to −0.755 mm. None of those holds met the 14 mm seat depth.

**MEASUREMENT.** N1 did not always fail at the same stage as the teacher.

- Trial 1: N1 aborted `tracking` at pre-insert depth −25.531 mm. The teacher reached the face and failed `success_definition` at depth −1.027 mm. The learned perception policy also aborted `tracking` on trial 1, final tip 3.873, 5.722, −25.575 mm.
- Trials 5, 7, and 9: N1 exhausted the search and held outside, near depth −6 mm. The teacher reached the face and aborted on penetration.
- Trials 3, 11, and 14: N1 aborted `tracking` near the face after an FK-declared entry. The teacher did not use a tracking abort. On trial 14 the teacher instead aborted `penetration_0.230_mm` at depth +0.054 mm.
- Trial 10: N1 aborted `penetration_0.108_mm` at depth −0.376 mm. The teacher finished `success_definition` with hold tip `−5.460, −8.786, −1.922` mm, far off the opening, after starting at `−0.241, 0.494, −5.952` mm.

**INTERPRETATION.** Two layers are visible.

1. **True-pose seating already fails.** Even after a true-pose align within about 0.5 mm, the teacher never seated. Several teacher trials pressed to the face and exceeded the 0.1 mm budget. Others spent 80 steps without advancing to 14 mm.
2. **N1 adds its own failures on some poses.** Tracking aborts, including one at pre-insert, and full-budget searches that never enter, are N1 outcomes the teacher did not record on those same ids.

**CONCLUSION.** The set-1 zero is not explained by perception alone. A true-pose controller also failed every trial. N1 still has separate failure modes, especially tracking, that the teacher comparison does not erase.

**HYPOTHESIS.** The shared face-level failures may come from combined set-1 rotation, translation, and grasp offset against the sharp-box jack. This comparison does not isolate which factor. Earlier non-set-1 diagnostics remain separate records: rotation-only teacher **22 / 49**, yaw-only **1 / 16**.

## 5. Learned controllers, kept separate

**MEASUREMENT.** Learned oracle: **0 / 16**. Most rows ended `success_definition` near depth −1 mm, or aborted on penetration. Trial 13 aborted `tip_step_1.00_gt_1.0`.

**MEASUREMENT.** Learned perception: **0 / 16**. Twelve rows ended `step_budget` with hold depths still outside or shallow. Trial 1 aborted `tracking` at pre-insert. Trials 5, 9, and 14 aborted on penetration.

These scores stay out of the N1 table. They agree with the same conclusion: neither the oracle policy nor the perception policy seated a set-1 trial.

## 6. Missing evidence

- Teacher and N1 logs do not store the same contact point or nose clearance.
- N1 final tips on search-budget trials are post-retract hold poses, not the deepest probe pose.
- This comparison does not measure which single set-1 factor stops the teacher.

## 7. Next step

The stored comparison is complete. The next approved experiment, if requested, is a factor isolation on the frozen set-1 values: rotation, translation, and grasp, one group at a time, with teacher v8 unchanged. That run has not been started.

**CONCLUSION.** Phase 7 remains open. Set-1 is measured at **0 / 16** for both the oracle teacher and scripted N1. The next unresolved question is which set-1 factor stops true-pose seating.
