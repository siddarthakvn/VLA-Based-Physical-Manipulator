# Phase 7 plug-align diagnostic

**Date:** 2026-12-20  
**Scope:** simulation diagnostic of a new plug-frame compromise controller. Teacher v8, the safety supervisor, ADR 0005, the 0.1 mm penetration budget, collision geometry, and the frozen set-1 list were left unchanged. This is not a set-1 score and not a robustness claim.

Labels: FACT / MEASUREMENT / COMPUTED / INTERPRETATION / CONCLUSION.

Records:
- Definition: `experiments/2026-12-20-phase7-plug-align/EXPERIMENT.md`
- Config: `robot/reports/data/phase7_plug_align_config.json`
- Result: `experiments/2026-12-20-phase7-plug-align/results/phase7_plug_align.json`
- Log: `experiments/2026-12-20-phase7-plug-align/results/phase7_plug_align.log`
- Traces: `experiments/2026-12-20-phase7-plug-align/traces/`

Run started 2026-12-20T18:15:27+05:30 and finished 2026-12-20T18:19:57+05:30. Exit code 0. All 33 trials completed.

## 1. Controller and list

**DEFINITION.** The new controller keeps the teacher v8 translation law. Inverse kinematics aims the live plug tip and the port orientation, and it may trade approach error for roll error. Jack translation stays zero.

| block | ids | count |
|-------|-----|-------|
| zero control | 0 | 1 |
| set-1 combined rotation | 1–16 | 16 |
| set-1 grasp | 17–32 | 16 |

**MEASUREMENT.** Pose application passed on all 33 trials. GPU use was 1581 MiB.

## 2. Result

| block | measured rate |
|-------|---------------|
| zero control | **0 / 1** |
| rotation | **0 / 16** |
| grasp | **0 / 16** |
| all trials | **0 / 33** |

**MEASUREMENT.** No trial reached hold depth 14 mm. Hold depths ranged from −10.264 mm to −0.286 mm.

**MEASUREMENT.** Teacher v8, on the earlier factor-isolation run, seated the zero control and failed the same isolated rotation and grasp values **0 / 16** and **0 / 16**.

## 3. Aligned start

**MEASUREMENT.** Zero-control start tip was `−0.004, −0.012, −6.009` mm. Start roll was −0.008°.

**MEASUREMENT.** Rotation start-roll magnitude was 0.294° to 1.569°. The earlier teacher isolation start roll on those values was 1.420° to 14.434°. Rotation start `|lateral|` reached 0.607 mm. Start yaw magnitude reached 4.244°.

**MEASUREMENT.** Grasp start-roll magnitude was 0.121° to 1.552°. Grasp start `|lateral|` reached 0.501 mm. Start yaw magnitude reached 3.662°.

**INTERPRETATION.** The new aim reduced start roll relative to teacher v8. It also left yaw and lateral offsets that the earlier teacher starts did not show at the same size.

## 4. Failure behaviour

**MEASUREMENT.** The zero control advanced to depth −1.188 mm, then the supervisor rejected `tip_step_1.01_gt_1.0`. On that rejected step the stored true tip stayed `−0.163, −0.015, −1.191` mm.

**MEASUREMENT.** Five trials ended on step 1 with a tip-step reject: rotation sources 0 and 15, and grasp sources 0, 1, and 2. Their hold tips stayed near the align depth.

**MEASUREMENT.** Several `success_definition` trials finished farther outside than the align depth. Rotation source 7 held at depth −10.264 mm. Grasp sources 9 and 15 held at −9.089 mm and −9.012 mm.

**INTERPRETATION.** This controller version did not complete an insertion even on the zero pose that teacher v8 seats. The rotation and grasp zeros therefore do not show that those poses are unreachable. They show that this controller failed the diagnostic, including the control.

## 5. Protected files

**MEASUREMENT.** After the run, set-1 config, set-1 oracle report, teacher v8, the safety supervisor, and ADR 0005 hashes were unchanged.

## 6. Conclusions

**CONCLUSION.** The plug-frame compromise controller scored **0 / 33** on this diagnostic list.

**CONCLUSION.** Set-1 N1 remains **0 / 16**. No **16 / 16** result exists. N1 was not rescored.

**CONCLUSION.** The next controller change, if continued, has to keep the zero-control insertion that teacher v8 already completes. This run does not justify a set-1 or N1 rerun.
