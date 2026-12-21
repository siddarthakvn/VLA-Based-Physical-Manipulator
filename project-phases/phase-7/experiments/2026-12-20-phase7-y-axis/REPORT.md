# Phase 7 Y-axis translation failure analysis

**Date:** 2026-12-20  
**Scope:** review of the completed single-axis diagnostic, then Y-only trajectory analysis. Teacher v8 unchanged. Safety supervisor unchanged. ADR 0005 unchanged. 0.1 mm penetration budget unchanged. No RL training. Rotation-only not started.

Labels: FACT / MEASUREMENT / INTERPRETATION / HYPOTHESIS / CONCLUSION.

Source records, not overwritten:
- Axis isolation config: `robot/reports/data/phase7_axis_isolation_config.json`
- Axis isolation result: `robot/reports/data/phase7_axis_isolation.json`
- Axis traces: `experiments/2026-12-20-phase7-axis-isolation/traces/`
- Prior combined report: `experiments/2026-12-20-phase7-contact-jamming/REPORT.md`

This analysis reads those measured traces. It does not add a new insertion score.

## Review of the single-axis diagnostic

**MEASUREMENT.** The completed axis diagnostic scored **17 / 25**. The zero control succeeded. Z-only **8 / 8**. X-only **7 / 8**. Y-only **1 / 8**. Those counts match `phase7_axis_isolation.json` and the earlier report.

**MEASUREMENT.** The only Y-only success was source 1 at Y = +1.657 mm. The other seven Y-only trials failed. The eight Y values are the 0.50 and 1.00 fractions of the four frozen translation-only Y components.

## 1. Port-frame and jack-frame check

**FACT.** ADR 0004 defines the port frame as: origin at the jack opening centre on the face, z into the jack, x up, y = z × x. The held-plug tip is logged as `[up, lateral, depth]` in that frame.

**FACT.** `jack_shift_mm` is a world-frame fixture translation. The axis diagnostic applied that shift with jack rotation held at zero.

**MEASUREMENT.** On the zero trial and on Y-only trials 3 and 10, the recovered port axes were:
- port x, up, aligned with world +Z
- port y, lateral, aligned with world +Y
- port z, into the jack, aligned with world −X

The logged port axis stayed `[-1, 0, 0]` on every Y-only step. Port origin error after settle was 0.0 mm. A Y-only shift moved the settled port origin only in world Y, by the commanded amount. Nominal port origin is `[-310.0, -5.073553, 100.0]` mm.

**CONCLUSION.** With jack rotation at zero, world Y and port lateral are the same axis. The Y-only diagnostic is a lateral jack-shift test. World X is the insertion line. World Z is vertical.

## 2. Magnitude comparison

**FACT.** Set-1 jack translation uses the Phase 5 box, including world Y in `[-6, 6]` mm. The four translation-only sources, copied from the first four frozen set-1 translations, have Y components `-2.555`, `3.314`, `-5.984`, and `-2.731` mm.

**MEASUREMENT.** The Y-only values were exactly half and full of those four components: `-1.2775`, `-2.555`, `1.657`, `3.314`, `-2.992`, `-5.984`, `-1.3655`, `-2.731` mm. They lie inside the set-1 Y range. They are the original Phase 7 lateral offsets, not a new magnitude set.

**MEASUREMENT.** Set 1 also contains other Y values, from `-5.984` to `3.657` mm, that were not tested as Y-only trials. The eight tested points are comparable with the original offsets. They are not a full Y sweep.

## 3. Trajectory plots

![Y-only commanded versus actual](plots/y_commanded_vs_actual.png)

![Y-only outcomes](plots/y_trial_outcomes.png)

**MEASUREMENT.** On every Y-only trial, true depth and FK depth stayed together until the face. Commanded tool-port tilt stayed 0°. Before depth −1.2 mm, maximum joint error stayed under 0.041°. Align starts stayed within 0.029 mm of the true port axis, and start tilt stayed under 0.01°.

**MEASUREMENT.** At the first step with depth at or past −0.2 mm, true lateral error was between −0.014 mm and +0.014 mm. Side clearance from the design dimensions is 0.114 mm. The tip centre was inside that clearance on every Y trial, including the failures.

## 4. Trial-by-trial classification

Loaded contact means a logged PhysX point with nonzero impulse and separation at or below 0.05 mm. The contact log stores every collider pair. Point details are truncated to 12 headers and 8 points per header. Geometric overlap is not a contact force.

| id | source | Y mm | outcome | classification |
|----|--------|------|---------|----------------|
| 3 | 0 | −1.2775 | fail | Face contact, partial entry, penetration abort. Tilt stayed under 0.5°. |
| 4 | 0 | −2.555 | fail | Face stall and contact-induced rotation to 17.930°. Supervisor did not abort. |
| 9 | 1 | 1.657 | success | Brief face contact, then seated. |
| 10 | 1 | 3.314 | fail | Face stall near depth 0.06 mm, penetration abort. Tilt stayed under 0.8°. |
| 15 | 2 | −2.992 | fail | Face stall, rotation to 9.890°, then penetration abort at 1.117 mm. |
| 16 | 2 | −5.984 | fail | Face stall and contact-induced rotation to 18.302°. Supervisor did not abort. |
| 21 | 3 | −1.3655 | fail | Face contact, partial entry, penetration abort. Tilt stayed under 0.5°. |
| 22 | 3 | −2.731 | fail | Face stall and contact-induced rotation to 17.933°. Supervisor did not abort. |

### Trial 3, Y = −1.2775 mm

**MEASUREMENT.** First loaded contact at step 7, tip `[-0.014, -0.002, 0.002]` mm, was `body|jack/top`. Contact-point up was 3.416 mm, lateral −5.813 to −2.963 mm, depth 0. Normal was `[0.971, 0.000, -0.240]`. The plug then advanced to depth 1.956 mm. Abort overlap was body against `jack/ledge_left`, 0.113 mm. Maximum tilt was 0.479°.

### Trial 4, Y = −2.555 mm

**MEASUREMENT.** First loaded contact at step 7, tip `[0.008, 0.001, -0.002]` mm, was `body|jack/top`. Contact-point up was 3.416 to 3.424 mm, depth 0, normal `[1, 0, 0]`. True depth then stopped near −1.00 mm. FK depth reached 44.9 mm. Tilt rose to 17.930°. From step 15 the logged loaded pair was `body|jack/ledge_left`. Maximum overlap was 0.057 mm.

### Trial 9, Y = +1.657 mm, success

**MEASUREMENT.** First loaded contact at step 7 was `body|jack/top`, with the same top-lip location and face normal `[1, 0, 0]`. True depth paused for that step, then continued. The seat completed at depth 14.996 mm, tilt 0.042°. Maximum overlap was 0.0067 mm.

### Trial 10, Y = +3.314 mm

**MEASUREMENT.** First loaded contact at step 7 was `body|jack/top` and `body|jack/ledge_right`. Top contact-point up was 3.416 to 3.502 mm, normal `[1, 0, 0]`. Ledge-right contact-point up was −3.416 mm, lateral −5.758 mm, normal `[0.936, 0.000, 0.353]`. True depth ended at 0.057 mm. Abort overlap was body against `jack/ledge_left`, 0.118 mm. Maximum tilt was 0.746°.

### Trial 15, Y = −2.992 mm

**MEASUREMENT.** First loaded contact at step 7 was `body|jack/top` and `body|jack/ledge_left`. Later loaded contact included `body|jack/right`. Tilt reached 9.890°. At step 32 the supervisor aborted on body against `jack/bottom`, overlap 1.117 mm, after true depth had reached 0.558 mm.

### Trial 16, Y = −5.984 mm

**MEASUREMENT.** First loaded contact at step 7 was `body|jack/top` and `body|jack/right`. Right-wall contact-point up was about −2.64 to −3.02 mm, lateral about −5.96 mm, normal `[1, 0, 0]`. True depth ended at −1.018 mm. Tilt reached 18.302°. Later logged loaded contact settled on `body|jack/ledge_left`. Maximum overlap was 0.040 mm.

### Trial 21, Y = −1.3655 mm

**MEASUREMENT.** The path matched trial 3. First loaded contact was `body|jack/top` at the face. The plug entered to depth 1.959 mm. Abort overlap was body against `jack/ledge_left`, 0.125 mm. Maximum tilt was 0.460°.

### Trial 22, Y = −2.731 mm

**MEASUREMENT.** The path matched trial 4. First loaded contact was `body|jack/top` at the face, normal `[1, 0, 0]`. True depth ended at −1.004 mm. Tilt reached 17.933°. Maximum overlap was 0.056 mm.

## 5. Cause check

**MEASUREMENT.** Kinematic limits did not cause these failures. At the align start, every joint was more than 29° inside its URDF limit. During the 17–18° trials, the smallest measured limit margin was about 16.8° on `joint_5`. Commanded `q_des` stayed farther from the limits.

**MEASUREMENT.** Pre-face controller tracking did not cause these failures. Joint error before the face stayed under 0.041°, the same order as the successful zero trial.

**MEASUREMENT.** A large lateral tip-centre error did not cause the first face contact. Lateral error at the face stayed within 0.014 mm, inside the 0.114 mm side clearance.

**MEASUREMENT.** The penetration supervisor did not start the failures. Loaded face contact and the depth stall occurred while overlap was still below 0.1 mm. The supervisor then aborted trials 3, 10, 15, and 21 after overlap exceeded the written budget. Trials 4, 16, and 22 failed without a supervisor abort.

**MEASUREMENT.** After the stall, FK depth and joint error diverged from the true plug on every failed trial. On the rotation trials, commanded orientation stayed aligned while actual tilt rose, and later teacher corrections fired only after tilt and tip error had already grown.

**CONCLUSION.** The Y-only failures start as jack-face contact after a near-centred align. Three measured endings followed: partial entry then a ledge penetration abort; a face stall with penetration abort and small tilt; or a face stall followed by contact-induced rotation while commands continued. The rotation endings are the same mechanism already measured on the combined 100% translations.

**INTERPRETATION.** Lateral jack shift is associated with these failures, but the measured tip centre was not laterally outside the opening. The contact points were on the opening lip, mainly the top face, and on some trials a ledge or side wall.

## 6. Unresolved hypotheses

**HYPOTHESIS.** A Y shift changes the arm configuration enough that a plug corner or edge meets the lip even when the tip centre is inside clearance. Untested by a separate corner-clearance measurement.

**HYPOTHESIS.** The successful +1.657 mm trial shows that top-lip contact can be followed by entry. The failed trials may differ by a residual smaller than the logged tip-centre error. Untested.

**HYPOTHESIS.** A stop after loaded face contact would keep tilt small on the rotation trials. Untested. No controller change was made.

**HYPOTHESIS.** Sign or magnitude of Y sets the failure class. The tested points do not support a single threshold: +1.657 mm succeeded, −1.2775 mm failed after entry, and −2.555 mm failed by rotation.

## 7. Recommended corrective experiments

Keep teacher v8, the supervisor, ADR 0005, and the 0.1 mm budget frozen. Do not start rotation-only testing or RL training.

After this analysis is reviewed, the next written diagnostic should stay translation-only and Y-focused:

1. Corner-clearance measurement at the face on the eight Y-only poses, using the true plug pose and the jack opening. No controller change.
2. One stop rule on the seven failed Y poses: when loaded PhysX contact is present and true depth progress is below 0.2 mm on an insertion command, stop further insertion commands and hold. Record tilt, overlap, and whether any trial then seats.
3. Do not add a lateral correction as the first test. The measured tip centre was already inside lateral clearance at the face.

## Limitations

Simulation only. Eight Y-only points copied from four frozen translations. Contact point logs are truncated. Not a robustness claim. No sim-to-real claim. Rotation-only not started.

A later measurement of nose-corner clearance on these same traces is in `clearance-investigation.md`. That file does not change the outcomes above.
