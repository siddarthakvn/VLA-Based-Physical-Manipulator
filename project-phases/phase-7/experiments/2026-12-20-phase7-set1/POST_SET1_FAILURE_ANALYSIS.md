# Phase 7 post set-1 failure analysis

**Date:** 2026-12-20  
**Scope:** evidence-only forensic analysis of existing Phase 5, Phase 6, and Phase 7 records. No training, no policy change, no Isaac Sim launch, and no new experiment. Frozen set-1 files, ADR 0005, historical results, `PROJECT_STATUS.md`, and `ENGINEERING_LOG.md` were left unchanged.

Labels: FACT / MEASUREMENT / COMPUTED / INTERPRETATION / HYPOTHESIS / UNKNOWN / CONCLUSION.

This report does not mark Phase 7 complete. Oracle scores and perception-in-the-loop scores stay separate. A valid M1 or P1b flag is not treated as an accurate pose.

## 1. Executive summary

**MEASUREMENT.** Scripted N1 on the frozen set-1 list completed 16 trials and succeeded **0 / 16**. The completed failures are 7 penetration aborts, 4 tracking aborts, and 5 search-budget exhaustions. No trial is incomplete.

**MEASUREMENT.** On the same 16 frozen poses, the scripted oracle teacher scored **0 / 16** and the learned oracle policy scored **0 / 16**. Both used true port and true tip for aiming. The learned perception-in-the-loop policy also scored **0 / 16**.

**CONCLUSION.** Perception error is not established as the root cause of the set-1 N1 result. The true-pose teacher also failed every set-1 trial, and no teacher trial reached the ADR 0005 seated depth of 14 mm. The N1 failures are still real, but they sit on top of a set-1 insertion condition that the oracle teacher did not solve.

**MEASUREMENT.** N1 detection did not drop out. Every stored pre-insert look had M1 and P1b valid. Trial 1 never stored an align look because it aborted first. Valid detection still coexisted with port-position errors up to 1.306 mm at align, axis errors up to 3.236°, and near-face differences between the true tip and the estimated-frame FK tip of up to 2.020 mm.

**CONCLUSION.** The single highest-priority unresolved issue is why true-pose set-1 insertion fails. Until that is separated from perception error, a perception or N1 change cannot be judged against a known insertion ceiling.

## 2. Sources inspected

| record | path | role |
|--------|------|------|
| combined N1 | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json` | set-1 N1, ids 0–15 |
| N1 resume log | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.log` | trials 8–15 |
| N1 per-trial logs | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_trial_08.log` … `_15.log` | trials 8–15 |
| historical N1 log | `simulation/isaac/output/phase7_n1_perception.log` | trials 0–7; cancelled trial-8 fragment is not a score |
| oracle set-1 | `robot/reports/data/phase7_oracle.json` | teacher and learned oracle |
| learned perception set-1 | `robot/reports/data/phase7_policy_perception.json` | perception-in-the-loop policy |
| Phase 5 N1 | `robot/reports/data/insertion_trials.json` | translation-only, nominal grasp, **1 / 8** |
| Phase 6 learned perception | `robot/reports/data/insert_policy_perception.json` | same Phase 5 shifts, **0 / 8** |
| Phase 5 failure modes | `robot/reports/PHASE5_FAILURE_MODES.md` | prior measured interpretation |
| ADR 0004 / 0005 / 0007 | `docs/decisions/` | perception, scoring, set-1 contract |
| N1 runner | `simulation/isaac/check_phase7_n1.py` | tracking test, entry test, frames |

Phase 7 diagnostics such as rotation-only **22 / 49** are cited only as non-set-1 context. They are not set-1 scores.

## 3. Comparison of evaluation conditions

| condition | Phase 5 N1 | Phase 6 learned perception | Phase 7 N1 | Phase 7 learned perception | Phase 7 oracle teacher | Phase 7 learned oracle |
|-----------|------------|----------------------------|------------|----------------------------|------------------------|------------------------|
| trial list | 8 shifts, seed 20261219 | same 8 Phase 5 shifts | 16 set-1 poses, seed 20261220 | same 16 | same 16 | same 16 |
| jack rotation | zero | zero | roll ±2°, yaw/pitch ±5° | same | same | same |
| grasp | nominal | nominal | shift and rotation | same | same | same |
| aiming | M1 + same-image P1b, N1 search | perceived approach, policy on perceived tip | same as Phase 5 N1 | same as Phase 6 | true port and true tip | true port and true tip |
| scoring | true pose, ADR 0005 | true pose, ADR 0005 | true pose, ADR 0005 | true pose, ADR 0005 | true pose, ADR 0005 | true pose, ADR 0005 |
| measured rate | **1 / 8** | **0 / 8** | **0 / 16** | **0 / 16** | **0 / 16** | **0 / 16** |

**FACT.** Phase 5 and Phase 7 N1 are not the same trial list. Phase 5 has translation only and a nominal grasp. Set 1 adds jack rotation and grasp offset on every trial. The Phase 5 success cannot be compared as a drop on identical poses.

**FACT.** Oracle and perception-in-the-loop set-1 scores use the same frozen poses, reset, and ADR 0005 test. They differ in the pose used for aiming. Oracle aiming does not use M1 or P1b.

**MEASUREMENT.** Oracle teacher start tips, after the true-pose align, were all near depth −6 mm and within about 0.5 mm laterally. Hold tips never reached 14 mm. Teacher failures: 7 penetration aborts and 9 `success_definition` rows. Several teacher holds stayed near depth −1 mm. Teacher trial 10 hold tip was `[−5.460, −8.786, −1.922]` mm.

**MEASUREMENT.** Learned oracle hold tips also stayed shallow. Most rows used the 80-step budget and ended near depth −0.3 to −1.9 mm, or aborted on penetration.

**INTERPRETATION.** The set-1 pose is already unsolved when perception is removed. That does not clear N1 of error. It does block a claim that N1 failed only because M1 or P1b was wrong.

## 4. Failure-group analysis

N1 groups below are the stored reasons. Logged probe counts after probe 45 are subsampled: every 25th probe, plus abort lines. Logged stall or contact lines are therefore not the full probe count.

### 4.1 Search exhaustion: trials 5, 6, 7, 8, 9

**MEASUREMENT.** All five used 856 probes, `entered: false`, `stalls: 1711`, penetration 0.0 mm, and no supervisor abort. ADR flags: depth, centre, and hold failed; `safe_ok` true.

| id | near true tip mm | near FK-est tip mm | true−FK mm | axis err deg | tilt deg | post-hold tip mm |
|----|------------------|--------------------|------------|--------------|----------|------------------|
| 5 | −0.006, −0.190, −1.600 | 0.906, −0.115, −3.401 | −0.912, −0.075, 1.801 | 0.483 | 3.644 | 1.620, −0.253, −6.599 |
| 6 | −0.226, 0.047, −0.563 | −0.179, −0.057, −1.996 | −0.047, 0.104, 1.433 | 1.947 | 2.818 | 1.399, 0.119, −5.559 |
| 7 | 0.496, 0.352, −2.158 | −0.338, −0.071, −1.896 | 0.834, 0.423, −0.262 | 2.732 | 2.276 | 2.307, 0.322, −7.090 |
| 8 | 0.679, −0.126, −1.274 | 0.459, −0.232, −1.449 | 0.220, 0.106, 0.175 | 0.825 | 4.395 | 2.303, −0.154, −6.270 |
| 9 | −0.508, −0.021, −1.265 | 0.230, −0.178, −1.552 | −0.738, 0.157, 0.287 | 1.952 | 2.584 | 1.221, −0.209, −6.224 |

**OBSERVED.** Logged pushes were almost all `probe_stall`. Some logged pushes recorded `probe_contact_*` below the 0.1 mm abort budget. Trial 5 had the most logged contact lines in this group. No search-exhaustion trial logged `push ok entered`.

**MEASUREMENT.** After the 1 s hold, every tip in this group remained outside the jack, depth about −5.56 to −7.09 mm, and `|up|` was 1.22 to 2.31 mm. That fails both depth and the 0.5 mm centre band.

**MEASUREMENT.** Near-face residual between true tip and estimated-frame FK tip was 0.300 mm on trial 8 and 2.020 mm on trial 5. Trial 5 and trial 6 also show a depth disagreement above 1.4 mm: the estimated frame placed the FK tip farther out than the true tip.

**INTERPRETATION.** The search reached the face and stalled there for the full budget. The plug did not enter. The post-hold retract left the tip near the align stand-off, not seated.

**UNKNOWN.** The logs do not store nose-corner clearance or the jack cube that produced each stall. Whether each stall was plate contact, opening-edge contact, or a depth-lag stall is not fully identified. The runner labels a push `probe_stall` when estimated depth lags commanded depth by more than 0.45 mm for 24 steps.

**HYPOTHESIS.** Combined set-1 rotation and grasp tilt can keep the plug nose outside the opening while the search spirals. This is not confirmed: oracle teacher also failed these ids, but the N1 logs do not store the same contact geometry as the rotation-only diagnostic.

### 4.2 Penetration: trials 0, 2, 4, 10, 12, 13, 15

**MEASUREMENT.** Each row aborted because stored cube-frame penetration exceeded 0.1 mm. Stored values: 0.1004, 0.1124, 0.1026, 0.1080, 0.1012, 0.1120, 0.1039 mm.

| id | probes | near true tip mm | abort tip mm | penetration mm | when abort appears in the log |
|----|--------|------------------|--------------|----------------|-------------------------------|
| 0 | 84 | 0.109, 0.270, −1.291 | −0.628, 0.012, −0.092 | 0.1004 | `goto abort` at estimated depth −0.212 mm, after search had started |
| 2 | none stored | no near line | −0.521, −0.214, −0.398 | 0.1124 | after align look; no near line and no `goto abort` line |
| 4 | 328 | 0.057, 0.282, −1.121 | −0.955, −0.476, −0.185 | 0.1026 | `goto abort` at estimated depth −0.82 mm |
| 10 | none stored | no near line | 0.246, 0.586, −0.376 | 0.1080 | after align look; no near line and no `goto abort` line |
| 12 | 291 | −0.418, 0.373, −0.991 | 0.393, 1.000, −0.109 | 0.1012 | `goto abort` at estimated depth −0.57 mm |
| 13 | 18 | −0.093, 0.289, −0.599 | −0.135, −0.105, −0.041 | 0.1120 | probe 18 `probe_contact_0.112`, then `goto abort` |
| 15 | 411 | −0.756, 0.344, −0.743 | 0.050, −0.191, −0.293 | 0.1039 | `goto abort` at estimated depth +0.378 mm |

**OBSERVED.** Abort tips were still near the face. None of these rows shows a seated depth. Trials 2 and 10 aborted before a near-face diagnostic was printed, so the abort occurred on the move toward the near pose or an earlier unlogged step after the align look.

**FACT.** The supervisor aborts when `penetration_mm() > 0.1`. Penetration is cube-frame overlap of the plug against fixture cubes, from `phase7_scene.penetration_mm`. The N1 push also stops a probe early when penetration exceeds 0.08 mm, which is why some searches log `probe_contact_0.08x` without aborting.

**MEASUREMENT.** Align port-position error on these trials ranged from 0.252 mm on trial 0 to 1.306 mm on trial 10. Trial 10 had the largest align depth error in the set, 1.304 mm, and aborted before probing. Trial 0 had the smallest align error in the set and still aborted at 0.1004 mm after 84 probes.

**INTERPRETATION.** These aborts are safety-supervisor interventions on measured overlap. They are not invalid-detection aborts. A small perception error is not required by the records: trial 0 aborted with a 0.252 mm align port error.

**UNKNOWN.** Contact pair, contact point, and which plug corner overlapped which cube are not stored in the N1 logs. The exact interpolation sample for trials 2 and 10 is not stored. For trials 12 and 15, probes between the last printed probe and the stored probe count are not printed.

**HYPOTHESIS.** Sharp-box jack geometry and the 0.1 mm budget can abort a plug that is pressing the face or an opening edge before entry. Phase 5 already recorded this pattern on translation-only trials. Set 1 does not add a stored contact label that would confirm the same geometry on every penetration row.

### 4.3 Tracking: trials 1, 3, 11, 14

**FACT.** In `check_phase7_n1.py`, tracking abort is raised when the FK tip of the measured joints differs from the FK tip of the commanded joints by more than 8.0 mm. The test uses world-frame FK tips, not the true Isaac plug-tip prim. The residual that crossed 8 mm is not written to the log or JSON.

| id | stage in log | entered | probes | abort true tip mm | penetration mm |
|----|--------------|---------|--------|-------------------|----------------|
| 1 | after pre-insert look and corr1; no align look | not stored | none | 3.904, 5.652, −25.531 | 0.0 |
| 3 | probe 2 `push ok entered`, then seat abort | true | 2 | −0.150, −0.320, −0.197 | 0.0038 |
| 11 | probe 1 `push ok entered`, then seat abort | true | 1 | 0.579, 0.100, −0.011 | 0.0007 |
| 14 | probe 1 `push ok entered`, then seat abort | true | 1 | 0.654, 0.065, −0.209 | 0.0026 |

**OBSERVED.** Trial 1 aborted while the true tip was still near the pre-insert stand-off, about −25.5 mm depth, with true lateral offset 5.652 mm. The next planned motion after corr1 is the corrected pre-insert move. The log does not print `goto abort tracking`, only the trial failure line.

**OBSERVED.** Trials 3, 11, and 14 entered according to the runner, then seating aborted `tracking`. Entry is declared when the push returns ok and the estimated-frame FK depth exceeds 0.6 mm. On trials 11 and 14 the logged `fk_s` was 0.602, while the true tip depth at that push was −0.614 mm and −0.473 mm. After the seat abort, true depth was still about −0.01 to −0.21 mm.

**MEASUREMENT.** Near-face true tips on trials 3, 11, and 14 were outside the face: depths −1.315, −2.556, and −2.886 mm. Trial 14 true up error at near was 1.027 mm. Estimated-frame FK depth disagreed with true depth by 0.796, 1.220, and 1.076 mm on those three trials.

**INTERPRETATION.** Seating was interrupted by the 8 mm FK tracking check after a shallow FK-declared entry. The true tip had not reached the cavity. The records do not show a completed seat that later slipped out.

**UNKNOWN.** Commanded joint trajectory, measured joint trajectory, and the tracking residual in millimetres are not stored. Whether the 8 mm residual came from contact jam, drive lag, or a large commanded step is not identified. Trial 1 does not store which `goto` raised tracking.

**HYPOTHESIS.** A plug that is commanded into the jack while the true nose is still outside or only at the lip can stall the drives until FK tracking exceeds 8 mm. This matches the shallow true depths, but the missing residual and contact trace leave it unconfirmed.

## 5. Perception accuracy evidence

**FACT.** `valid` means the localizer returned a pose. It does not mean the pose meets the ADR 0004 accuracy targets. P1b is documented in the Phase 5 failure-mode record as returning valid without a quality gate.

**MEASUREMENT.** Set-1 N1 detection:

- Pre-insert: 16 / 16 trials had M1 valid and P1b valid.
- Align: 15 / 16 had both valid. Trial 1 has no align look because the trial aborted first.
- M1 quality at align, when stored, ranged from 0.0087 to 0.275. P1b quality ranged from 0.103 to 0.518. These quality numbers are reprojection-style scores stored by the runner. They are not millimetre errors.

**MEASUREMENT.** Score-only M1 port-origin error, expressed in the true port frame:

| look | n | abs up max / median mm | abs lateral max / median mm | abs depth max / median mm | magnitude max / median mm |
|------|---|------------------------|-----------------------------|---------------------------|---------------------------|
| pre-insert | 16 | 0.275 / 0.111 | 0.272 / 0.111 | 2.437 / 0.940 | 2.441 / 0.934 |
| align | 15 | 0.150 / 0.094 | 0.296 / 0.089 | 1.304 / 0.585 | 1.306 / 0.603 |

**MEASUREMENT.** ADR 0004 Phase 4 test-set targets were socket up/lateral ≤ 1.0 mm and depth ≤ 2.0 mm at the 95th percentile, in the camera frame, plus rotation ≤ 2°. Those targets were already missed for rotation: M1 tilt error was 7.0° at the 95th percentile. The set-1 runner stores axis error only at the near-face diagnostic, and only when that diagnostic ran. Stored set-1 axis errors range from 0.420° to 3.236°. Trial 0, a penetration abort, had the largest stored axis error, 3.236°. Trial 5, a search exhaustion, had 0.483°.

**MEASUREMENT.** Same-image perceived tip at align, `tip_in_port_est_mm`, was not equal to the later true near-face tip. Example: trial 9 align estimate `[−0.163, 0.221, −3.615]` mm, later true near tip `[−0.508, −0.021, −1.265]` mm. These are different stages, so the difference is not a single-frame error. It does show that a valid align estimate did not place the later true tip on the commanded near depth of −1 mm.

**MEASUREMENT.** Phase 5 already recorded that all eight trials had valid M1 and P1b, while only one trial succeeded. Phase 4 near-contact same-image tip error was about 1.07 / 0.75 mm at the 95th percentile, against about ±0.11 mm jack clearance.

**CONCLUSION.** Valid detection occurred on every completed N1 approach that reached a look. Valid detection coexisted with millimetre-scale port errors, degree-scale axis errors, and near-face FK-versus-true disagreements. Detection validity is not evidence of insertion-grade localization.

**CONCLUSION.** Those residuals are also not sufficient to name perception as the root cause. Oracle teacher trials with true poses and small start offsets still scored 0 / 16.

## 6. Coordinate-frame analysis

**FACT.** Frames used by the N1 runner:

- Camera optical frame: M1 returns `T_cam_port`; P1b returns `T_cam_plug_tip`.
- Robot frame: `T_base_cam = FK(link_5) @ T_link5_cam`, then `T_base_port = T_base_cam @ T_cam_port`.
- Estimated port frame: aiming and `tip_est` use the estimated port rotation and origin. `corr = tip_in_port_est − tip_fk`, both in the estimated port.
- True port frame: scoring uses `inv(T_true_port) @ tip_world`. `port_pos_err_mm` rotates the estimated-minus-true origin into the true port axes. It is score-only.
- Fixture application: `T_fix = trans(face + shift) @ rot(world z, yaw) @ rot(world y, pitch) @ rot(−port_z, roll) @ trans(−face)`.

**MEASUREMENT.** No stored transform shows a swapped axis or a missing reset. Align port-origin errors stayed within 1.306 mm. A frame swap would be expected to produce errors of many millimetres or a depth sign reversal. That pattern is not in the stored align errors.

**MEASUREMENT.** The estimated port and the true port are not the same frame during aiming. Near-face logs store both `tip_true` and `fk_est`. Their difference reached 2.020 mm on trial 5. On trial 15, `fk_est` depth was −0.042 mm while true depth was −0.743 mm. Later, trial 15 aborted with logged estimated depth +0.378 mm and true depth −0.293 mm.

**MEASUREMENT.** Entry uses estimated-frame FK depth greater than 0.6 mm. On trials 11 and 14 that test passed while the true tip depth was still negative. The entry flag is therefore not a true-frame insertion measurement.

**INTERPRETATION.** The records show a residual mismatch between the estimated aiming frame and the true scoring frame. They do not show a confirmed axis permutation or a camera-to-robot transform inversion. The mismatch is consistent with known M1 rotation error and grasp offset, but the set-1 logs do not separate those contributions.

**UNKNOWN.** Full `T_base_port_est`, true port rotation, and camera extrinsics at each look are not stored in the N1 JSON. A numerical check of camera-to-base composition cannot be repeated from these files alone.

## 7. Confirmed findings

1. **MEASUREMENT.** Set-1 N1 is **0 / 16**, with 7 penetration, 4 tracking, and 5 search-budget failures.
2. **MEASUREMENT.** Set-1 oracle teacher and learned oracle are also **0 / 16**. No oracle-teacher trial reached 14 mm hold depth.
3. **MEASUREMENT.** Set-1 learned perception is **0 / 16**, mostly `step_budget`, with tips still outside or shallow.
4. **MEASUREMENT.** N1 failures are not missing detections. Valid flags were present on every stored look.
5. **MEASUREMENT.** Valid looks still had align port-origin errors up to 1.306 mm and near-face true-versus-FK differences up to 2.020 mm.
6. **MEASUREMENT.** Search-exhaustion trials stalled at the face for 856 probes and held with the true tip about 6 mm outside, laterally more than 0.5 mm off centre.
7. **MEASUREMENT.** Penetration aborts occurred at 0.100–0.112 mm with the true tip still near the face.
8. **MEASUREMENT.** Three of four tracking aborts happened during seat after an FK-declared entry, with the true tip still near depth 0.
9. **FACT.** Tracking abort is an 8 mm world-frame FK residual. Entry uses estimated-frame FK depth. Scoring uses the true port frame.
10. **FACT.** Phase 5 N1 **1 / 8** and Phase 6 **0 / 8** used a different, translation-only list and remain comparison records only.

## 8. Hypotheses requiring experiments

These are not confirmed.

1. **HYPOTHESIS.** Combined set-1 jack rotation plus grasp offset prevents seating even with true-pose aiming. A later isolation that keeps the frozen set-1 values but removes one factor at a time would test this. That experiment was not run here.
2. **HYPOTHESIS.** N1 search stalls because the true opening is offset from the estimated spiral centre by more than the search can recover inside the 0.1 mm budget.
3. **HYPOTHESIS.** Seat tracking aborts because the plug is commanded inward while the true nose is still on the lip or outside the opening.
4. **HYPOTHESIS.** Penetration aborts are face or opening-edge overlap on the sharp-box jack, the same class Phase 5 recorded on translation-only trials.
5. **HYPOTHESIS.** Reducing M1 tilt error would reduce near-face frame mismatch. The oracle 0 / 16 result means this hypothesis cannot be assumed to raise the set-1 success rate by itself.

## 9. Missing evidence

- Commanded and measured joint trajectories, and the tracking residual at abort.
- Contact pair, contact point, and plug-corner clearance for N1 trials.
- True tip pose at the align look, simultaneous with the perceived tip.
- Full estimated and true port transforms at each look.
- Near-face diagnostics for trials 1, 2, and 10.
- Unprinted probes between subsampled log lines.
- A set-1 oracle contact trace comparable to the rotation-only diagnostic traces.
- Any hardware measurement. All records here are simulation.

## 10. Recommended next engineering investigation

Do not retrain, and do not change ADR 0005 or the 0.1 mm budget, on the present evidence.

The next investigation should be a written, offline-first comparison of the already stored set-1 oracle-teacher rows against the N1 rows, trial by trial: start tip, hold tip, penetration, and failure reason. The existing teacher JSON already shows that true-pose aiming did not seat any set-1 trial. That comparison can be done without a new Isaac run.

If a later experiment is approved, the first scored question should be which set-1 factor stops the true-pose teacher from seating: jack rotation, jack translation, grasp offset, or their combination. Perception and N1 search should be re-examined only after that true-pose ceiling is measured. Until then, perception remains a measured residual, not a demonstrated root cause.

## 11. Highest-priority unresolved issue

**The highest-priority unresolved issue is why true-pose set-1 insertion fails.** The oracle teacher scored **0 / 16** on the same frozen poses, and no teacher trial reached seated depth. The N1 result is also **0 / 16**, but the existing records do not show that perception caused that zero. Resolving the true-pose set-1 failure comes before any perception, search, or policy change.

Phase 7 is not complete.
