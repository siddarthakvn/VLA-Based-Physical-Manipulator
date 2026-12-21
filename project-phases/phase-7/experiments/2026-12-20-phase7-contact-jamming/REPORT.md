# Phase 7 contact-induced jamming and translation failure investigation

**Date:** 2026-12-20  
**Scope:** teacher v8 unchanged. Safety supervisor unchanged. ADR 0005 unchanged. 0.1 mm penetration budget unchanged. No RL training. Rotation-only not started.

Labels: FACT / MEASUREMENT / INTERPRETATION / HYPOTHESIS / CONCLUSION.

Prior records used and not overwritten:
- Translation-only **0 / 4**: `robot/reports/data/phase7_translation_only.json`. That run stored end-of-trial summaries. It did not store step traces.
- Translation sweep **10 / 20**: `robot/reports/data/phase7_translation_sweep.json`
- Sweep traces: `experiments/2026-12-20-phase7-translation-sweep/traces/`

**MEASUREMENT.** The translation-only summaries match the later 100% failures: sources 0 and 3 aborted on `penetration_0.113_mm` and `penetration_0.179_mm`; sources 1 and 2 ran 80 steps and ended after the hold with tilt 17.473° and 18.211°. Step timing below comes from the sweep traces and from the contact repeats, which reproduced those same four vectors.

New records:
- Geometry audit: `robot/reports/data/phase7_penetration_geometry_audit.json`
- Contact repeats config, written before the run: `robot/reports/data/phase7_contact_jamming_config.json`
- Contact repeats: `robot/reports/data/phase7_contact_jamming.json`
- Axis isolation config, written before the run: `robot/reports/data/phase7_axis_isolation_config.json`
- Axis isolation: `robot/reports/data/phase7_axis_isolation.json`

Geometric overlap is a cube-frame distance check. It is not a contact force. PhysX contact points, normals, separations, and impulses were recorded with `PhysxContactReportAPI` and `get_contact_report()`. Impulse values below are the reported contact impulses. They are not used as a controller threshold.

## 1. Confirmed failure mechanisms

**MEASUREMENT.** The four contact-repeat trials reproduced the earlier 100% outcomes: **0 / 4**. Sources 0 and 3 aborted on penetration. Sources 1 and 2 ran 80 steps and reached maximum tilt 17.632° and 18.491°.

**MEASUREMENT.** Align starts stayed near the true port axis, with start tilt under 0.03°. After reset and 6 physics steps, port origin error was 0.0 mm. The commanded jack shifts were present in the settled port origins.

**MEASUREMENT.** On the successful zero trial of the axis diagnostic, true depth and FK depth both advanced about 1 mm per step, joint error stayed under 0.07°, and the seat completed in 21 steps.

**MEASUREMENT.** On the four 100% repeats, the plug advanced about 1 mm per step until the face. Then true depth stopped. FK depth of `q_des` kept increasing by about 1 mm per step. Joint error stayed under 0.05° while true depth was still below -1.2 mm. On the stall step, joint error was already about 0.56–0.60° because the commanded tip had moved about 1 mm past the blocked plug.

Event times on the contact repeats:

| trial | source | first proximity report | first loaded contact | first cube overlap | stall | tilt ≥ 1° | supervisor abort |
|-------|--------|------------------------|----------------------|--------------------|-------|-----------|------------------|
| 0 | 0 | step 5, depth -1.047 mm, impulse 0 | step 9, depth -0.004 mm, body/top | step 9 | step 9 | not reached | step 16, `penetration_0.113_mm` |
| 1 | 1 | step 5, depth -1.035 mm, impulse 0 | step 7, depth -0.001 mm | step 7, body/top 0.002 mm | step 7 | step 15, 1.447° | none |
| 2 | 2 | step 5, depth -1.024 mm, impulse 0 | step 8, depth -0.004 mm | step 8, body/top 0.002 mm | step 8 | step 16, 1.523° | none |
| 3 | 3 | step 5, depth -1.047 mm, impulse 0 | step 7, depth 0.008 mm, body/ledge_left | step 7 | step 7 | step 15, 1.568° | step 15, `penetration_0.179_mm` |

Proximity reports at step 5 had separation 1.39 to 1.84 mm and impulse 0. The scene contact offset is 1.0 mm. Those reports are contact-offset proximity. Loaded contact is the later event with nonzero impulse and separation at or below 0.05 mm.

**MEASUREMENT.** After the plug stopped advancing, teacher v8 kept issuing commands. On source 1, 73 further steps ran, and 44 of those steps were insertion commands. The largest absolute `q_des` joint change after the stall was 30.9°, while tilt rose by 17.5°. On source 2, 72 further steps ran, 46 of them insertion commands. The largest absolute `q_des` joint change was 32.8°, while tilt rose by 18.2°. True depth ended near -1.0 mm. FK depth ended at 44.9 mm and 46.8 mm. End joint error was 48.8° and 50.5°. Commanded tool-port tilt from FK of `q_des` stayed 0.0°. Actual tool-port tilt and plug-port tilt rose together.

**CONCLUSION.** The 17–18° tilt is a measured orientation change after loaded face contact. The plug is physically blocked. The articulation then fails to track the continued position commands. Continued commands increase angular error after the plug stops advancing.

**MEASUREMENT.** On source 0, the oneshot fired at step 6 because `|up|` exceeded 0.05 mm near depth -1.05 mm. After that correction sequence, tip up at the face was +0.154 mm. Vertical clearance from the design dimensions is 0.116 mm. Loaded contact at step 9 was body against `jack/top`, with contact-point up 3.417 to 3.625 mm and normal along world +X, the jack face. The logged loaded pair stayed `body|jack/top` through the abort. Source 2 also fired the oneshot at step 6, then stalled at step 8 with tip up -0.066 mm.

**MEASUREMENT.** On source 1, tip up at the face was 0.008 mm. Logged loaded contact at the stall was body against `jack/top` and `jack/ledge_right`. Contact-point depth was about 0. `jack/right` appeared in the contact-pair list with zero impulse in the logged points. From step 10 through the 17° tilt, the logged loaded pair was body against `jack/ledge_right`.

## 2. Unresolved hypotheses

**HYPOTHESIS.** A world-Y jack shift changes the arm configuration enough that the near-face pose error exceeds the 0.11 mm clearance. Untested as a causal measurement. Axis isolation shows Y-only failures, and it also shows that the same Y component can fail alone and succeed inside a combined vector.

**HYPOTHESIS.** The source-0 X-only 50% failure is an after-entry ledge jam caused by that arm configuration. The same source at X-only 100% seated. The non-monotonic pair is measured. The cause is not isolated.

**HYPOTHESIS.** Face-lip contact on a nearly centred plug, as on source 1, comes from a residual smaller than the tip-centre error, such as corner contact or a short tracking lag at the face. The tip centre at that stall was within 0.01 mm of the axis. The contact points were on the opening lip. A separate corner-clearance measurement was not made.

**HYPOTHESIS.** Teacher oneshot near depth -1 mm can increase face error on some shifted poses. Source 0 shows that sequence. Other failures stalled with no oneshot. Oneshot is not a common cause of every failure.

**HYPOTHESIS.** A stop, retreat, or small lateral correction after loaded face contact would keep tilt small. Untested. No controller change was made.

## 3. Commanded versus actual trajectory plots

Sweep traces, existing evidence:

![Sweep commanded versus actual](plots/sweep_commanded_vs_actual.png)

![Sweep depth, tilt, and joint error](plots/sweep_depth_tilt_joint_error.png)

![Sweep commanded versus actual orientation](plots/sweep_commanded_vs_actual_orientation.png)

Contact repeats, with the same controller and the added contact log:

![Contact-repeat commanded versus actual](plots/contact_commanded_vs_actual.png)

![Contact-repeat commanded versus actual orientation](plots/contact_commanded_vs_actual_orientation.png)

**MEASUREMENT.** On the zero success, true and FK end-effector position, joints, and depth stay together. On the failed 100% cases, true depth flattens at the face while FK depth continues. On the tilt cases, measured joints leave `q_des` and tilt rises after that divergence. Commanded orientation is FK of `q_des`. On these translation trials the port axis stayed `[-1, 0, 0]`. Commanded tool-port tilt stayed 0°. Actual plug-port tilt rose after the stall. The contact repeats logged the actual tool axis; that tool tilt matched the plug-port tilt.

## 4. Contact geometry findings

**FACT.** Plug collision bodies are the held-plug `body` and `latch` cubes. Jack collision bodies are sharp boxes: `top`, `bottom`, `left`, `right`, `ledge_left`, `ledge_right`, and `back`. The wall plate is a separate set of collision boxes.

**FACT.** The contact log stores the full collider-pair list. Point details are truncated to 12 headers and 8 points per header. Loaded-pair statements below use logged points with nonzero impulse and separation at or below 0.05 mm.

**MEASUREMENT.** At the stall of the 17–18° trials, logged loaded contacts were on the jack face. Normals were along world +X, the outward face direction. Contact points sat at port depth about 0.

Source 1 stall, logged loaded pairs: `body|jack/top` and `body|jack/ledge_right`. Contact-point port coordinates were up about 3.42 to 3.47 mm on the top, and up about -3.42 to -3.45 mm on the lower-right ledge. Later, while tilt grew, the logged loaded pair was `body|jack/ledge_right`, still with a face normal.

Source 2 stall, logged loaded pairs: `body|jack/top` and `body|jack/right`. Contact-point up was about 3.42 to 3.55 mm on the top, and about -2.41 to -3.04 mm on the right wall. From step 24, logged loaded contact also included `body|jack/ledge_left`. At the end, the logged loaded pair was `body|jack/ledge_left`.

**MEASUREMENT.** Source 0 abort: logged loaded contact stayed body against `jack/top`. Overlap identity at abort was body against `jack/top`, 0.113 mm. Tip up at the abort was 0.155 mm, tilt 0.992°. After the later 1 s hold, the summary overlap was 0.132 mm and tilt was 1.158°. The abort used the abort-step overlap.

**MEASUREMENT.** Source 3 abort: first logged loaded contact was `body|jack/ledge_left`. Later logged loaded pairs included `jack/left` and `jack/top`. Abort overlap was body against `jack/ledge_left`, 0.179 mm. Abort-step tilt was 1.568°. After the later 1 s hold, the summary overlap was 0.230 mm and tilt was 2.011°.

**INTERPRETATION.** Contact occurs at the connector face and lip. On the tilt trials the lasting loaded contact is a lower ledge or the right wall, not a free-space tracking failure before contact. Before the face, joint error stayed under 0.05°. After loaded contact, the plug stopped and the joints lagged the command.

**MEASUREMENT.** Maximum reported contact impulse on the four repeats was 0.076 to 0.088. Those impulses rose after the face stall. They are recorded here as contact data. They are not converted into a force abort.

## 5. Penetration-supervisor audit

**FACT.** The supervisor aborts when cube-frame overlap exceeds 0.1 mm. The check uses plug `body` and `latch` against every `UsdGeom.Cube` under `/World/rj45_fixture`. Overlap is measured in each cube frame, then converted to millimetres with that cube's world scale.

**MEASUREMENT.** That cube list contains 40 cubes: 12 with `CollisionAPI` and 28 visual-only marker cells. The jack and plate collision bodies are those same `UsdGeom.Cube` prims. The audit found no separate jack visual mesh beside those cubes. Marker cells have no collision.

**MEASUREMENT.** Plug body USD extent is 6.600 × 11.684 × 22.480 mm. Jack opening from the design is 6.8326 × 11.9126 mm. Side clearance is 0.114 mm. Vertical clearance is 0.116 mm. Those clearances are computed from the design dimensions.

**MEASUREMENT.** An aligned plug, using the authored plug-to-tip transforms, had 0.000 mm overlap at depths -6, -1, 0, 2, 8, and 14 mm. The same zero overlap was reported for all fixture cubes, jack cubes only, and collision cubes only. A centred insertion is not classified as penetration.

**MEASUREMENT.** At depth 2 mm, an up offset of 0.12 mm produced jack overlap 0.0037 mm. An up offset of 0.20 mm produced 0.0837 mm. A lateral offset of 0.20 mm produced 0.0857 mm. Those values match offset minus clearance. At depth 0 mm, the same offsets produced overlap near 0, because the plug body had not yet entered the jack wall.

**MEASUREMENT.** The 0.1 mm budget is applied in millimetres after cube-axis scaling of the local overlap. On the abort trials, the reported overlap grew past 0.1 mm while the plug was at the face or just inside it. Abort identities were jack cubes, not marker cells and not plate cubes.

**CONCLUSION.** The recorded penetration aborts match genuine cube overlap above the written 0.1 mm budget. The checker is not using a world-axis bounding box. It does include visual-only marker cubes, and those markers did not cause the aborts in this investigation. The 0.1 mm budget is tighter than the 0.114–0.116 mm clearance, so a lip overlap can abort before a deep insertion. That is the written budget. The budget was not relaxed.

The AABB-in-cube-frame test is exact for aligned boxes and conservative after a large tilt. The tilt failures stayed under 0.011 mm overlap, so AABB conservatism did not create those failures. The abort trials ended near 1–2° tilt, where the aligned-box check remains close to the measured clearance arithmetic.

## 6. X/Y/Z translation sensitivity

**FACT.** `jack_shift_mm` is the world-frame fixture shift. World Y is lateral. World Z is vertical. World X is along the insertion line. Each axis trial set the other two components to zero. Magnitudes were 0.50 and 1.00 of each frozen component. Rotation and grasp stayed zero.

**MEASUREMENT.** Axis diagnostic **17 / 25**. The zero control succeeded. GPU 1581 MiB.

![Axis trial outcomes](../2026-12-20-phase7-axis-isolation/plots/axis_trial_outcomes.png)

![Axis success versus tested shift](../2026-12-20-phase7-axis-isolation/plots/axis_success_vs_shift.png)

| axis | tested successes | tested failures |
|------|------------------|-----------------|
| Z | 8 / 8 | none |
| X | 7 / 8 | source 0 at 50%, shift -1.3615 mm |
| Y | 1 / 8 | seven of eight Y trials |

Y-only results, tested points only:

| source | Y shift mm | result |
|--------|------------|--------|
| 0 | -1.2775 | fail, entered to 1.956 mm, `penetration_0.113_mm` |
| 0 | -2.555 | fail, depth -1.004 mm, tilt 17.930° |
| 1 | 1.657 | success, brief stall at the face, then seated |
| 1 | 3.314 | fail, depth 0.057 mm, `penetration_0.118_mm` |
| 2 | -2.992 | fail, depth 0.558 mm, tilt 9.890°, `penetration_1.117_mm` |
| 2 | -5.984 | fail, depth -1.018 mm, tilt 18.302° |
| 3 | -1.3655 | fail, entered to 1.959 mm, `penetration_0.125_mm` |
| 3 | -2.731 | fail, depth -1.004 mm, tilt 17.933° |

All eight Z-only trials seated, including source 0 Z = 4.9 mm and source 2 Z = -2.334 mm. Seven of eight X-only trials seated, including source 0 X = -2.723 mm.

**MEASUREMENT.** Combined source 0 at scale 0.50 succeeded in the earlier sweep. That pose includes Y = -1.2775 mm together with X and Z. Y-only at -1.2775 mm failed. Combined source 0 at 100% failed. X-only -2.723 mm and Z-only 4.9 mm both succeeded.

**INTERPRETATION.** On these tested points, vertical shift alone did not cause failure. Lateral shift is the axis most often associated with failure. The association is not a single Y threshold: Y = 1.657 mm succeeded and Y = -1.2775 mm failed. Combined vectors are not the sum of the isolated axis outcomes. Source 0 X-only 50% is a separate measured failure. The plug entered to about 2.00 mm, then stalled. Logged loaded contact was latch against `jack/bottom`, then body against `jack/ledge_left`. The abort overlap was body against `jack/ledge_left`, 0.147 mm.

Every axis trial recorded the plug-to-port pose after reset and settle. Port origin error was 0.0 mm. Align starts remained within 0.11 mm of the true port axis.

## 7. Proposed controller corrections

No controller change was implemented.

| Option | Evaluation from these measurements |
|--------|-------------------------------------|
| Contact-aware stopping | Needed as a candidate. After loaded face contact, teacher v8 continued for up to 73 further steps, including later insertion commands. |
| Actual-versus-commanded motion monitoring | Needed as a candidate. Joint error stayed under 0.05° before the face, then rose to 5–50° after the stall, and true depth diverged from FK depth by more than 1 mm. |
| Adaptive Cartesian step size | Possible later test. The stall occurred inside one 1 mm command. A smaller step may change the contact, and that is untested. |
| Controlled retreat when insertion progress stops | Candidate. After the stall, further insertion commands increased tilt. A retreat was not run. |
| Visual re-localization near the jack face | These runs already used the true port and true tip. Face re-localization does not explain the oracle failures measured here. It remains relevant to later perception-in-the-loop work. |
| Small bounded lateral alignment corrections | Candidate. Clearance is about 0.11 mm. Teacher oneshot already exists and fired on some trials. A new face correction was not tested. |
| Mechanical compliance or a compliant insertion strategy | Candidate only as a later written experiment. Phase 5 N2 already measured limited success. No new compliance controller was run. |

Do not introduce a force abort from the recorded impulses. The impulses are measured contact data. They have not been calibrated as a control threshold.

## 8. Recommended validation experiment

Keep teacher v8, the supervisor, ADR 0005, and the 0.1 mm budget frozen.

After this report is reviewed, the next written diagnostic should stay translation-only and test one stop rule: when a loaded PhysX contact is present and true depth progress is below 0.2 mm on an insertion command, stop further insertion commands and hold. Score the same four 100% vectors and the failed Y-only poses. Record whether tilt stays small and whether the supervisor still sees the same overlap. Do not raise the penetration budget. Do not start rotation-only until that review, and do not start RL training.

## Limitations

Simulation only. Four frozen directions. Two magnitudes per axis. No interpolated tolerance. Translation-only stored no step traces. Contact point logs are truncated. Contact repeats are diagnostic repeats, not a new set-1 score. Not a robustness claim. No sim-to-real claim. Rotation-only not started.
