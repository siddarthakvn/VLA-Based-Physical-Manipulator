# Phase 7 roll-induced RJ45 corner-interference validation

**Date:** 2026-12-20  
**Scope:** controlled simulation diagnostic. Teacher v8, the safety supervisor, ADR 0005, the 0.1 mm penetration budget, and collision geometry were left unchanged. Previous Y-axis traces, the clearance record, and axis-isolation results were left in place.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / HYPOTHESIS / UNKNOWN / CONCLUSION.

**Verdict:** roll-induced corner interference is **partially supported**.

Records:
- Config, written before the run: `robot/reports/data/phase7_roll_validation_config.json`
- Result: `robot/reports/data/phase7_roll_validation.json`
- Traces: `experiments/2026-12-20-phase7-y-axis/roll-traces/`
- Reconstruction check: `robot/reports/data/phase7_roll_reconstruction_check.json`
- Reconstruction script: `scripts/verify_phase7_roll_reconstruction.py`
- Diagnostic runner: `simulation/isaac/eval_phase7_roll_validation.py`

This diagnostic is a Phase 7 measurement record. It is separate from the stopped set-1 score.

## 1. Checks before interpreting the diagnostic

### 1.1 Stored contacts and the reconstructed pose use the same step

**MEASUREMENT.** On all eight prior Y trials, the clearance record used trace step 7. Tip pose and joint angles in that record match step 7 of the axis-isolation trace. Every stored loaded-contact position is present in the step-7 loaded contacts. Step-6 maximum impulse is 0, and step 6 has no loaded contact.

### 1.2 Plug and jack frames

**MEASUREMENT.** The live USD port rotation, stored as rows in the settle record, has columns:
- port x = world +Z
- port y = world +Y
- port z = world −X

That matches ADR 0004: origin at the jack opening, x up, z into the jack. On trial 0 the settled port origin was `[-310.000, -3.417, 100.000]` mm after a Y shift of +1.657 mm from the authored origin. The logged tip during insertion used `[up, lateral, depth]` in that frame. `plug_tip` is 18.480 mm along tool0 z.

### 1.3 Roll sign and axis

**DEFINITION.** Positive roll is `atan2(plug_x_port_lateral, plug_x_port_up)`. The rotation axis is the plug insertion axis, plug z.

**MEASUREMENT.** A +1.0 deg rotation about plug z changed the reported roll by +1.000007 deg. Before the diagnostic trials, a +1.0 deg grasp rotation about the same axis changed measured roll from 0.0789 deg to 1.0790 deg, a change of +1.00018 deg.

### 1.4 Clearance uses the collision geometry

**MEASUREMENT.** Nose clearance in this diagnostic used the live USD body corners and the live USD jack inner faces. Opening bounds on every trial were up ±3.4163 mm, lateral ±5.9563 mm, slot lateral ±3.1496 mm, and slot bottom −4.7837 mm. Those bounds match the prior clearance record.

**MEASUREMENT.** The reconstruction check read USD body half-extents of 3.3000, 5.8420, and 11.2400 mm. The prior clearance calculation used the same USD half-extents.

**UNKNOWN.** PhysX collider cooking beyond the authored cube, contact offset, and rest offset is not recorded on the stage.

### 1.5 FK reconstruction against USD

**MEASUREMENT.** The saved reconstruction check reports `passed: true`. That flag compared URDF FK with the live USD plug pose after a drive toward the logged joints. It did not require the live pose to equal the logged contact pose.

**MEASUREMENT.** After that drive, the live tip differed from the logged tip by 0.172 mm on trial 9 and by 6.930 to 6.965 mm on the other seven Y trials. Live joints differed from the logged joints by 0.696 to 0.789 deg. Live USD roll differed from the clearance-record roll by 0.022 to 0.074 deg. The saved check therefore did not restore the logged contact pose.

**MEASUREMENT.** At the live pose that the drive actually reached, FK and USD agreed. Maximum FK-versus-USD rotation error was 0.00160 deg. Maximum reconstructed-roll versus USD-roll error was 0.00081 deg. Maximum FK-versus-USD tip error was 0.0144 mm. That comparison verifies the reconstruction method at the reached pose.

**MEASUREMENT.** The later replays measured USD roll at first loaded contact. Replay roll differed from the prior reconstructed roll by at most 0.00004 deg. Replay nose clearance matched the prior clearance to 0.0001 mm. Those replay measurements are the check that the historical reconstructed rolls match the authored USD orientation at the logged contact step.

**CONCLUSION.** The frame convention, roll sign, contact-step alignment, and collision-geometry checks passed. The saved pre-run reconstruction check did not place the arm on the logged contact pose. The reconstruction method itself agreed with USD at the pose that was reached, and the replay USD rolls then matched the historical reconstructed rolls. The diagnostic results below use those live USD measurements.

## 2. Method

**FACT.** The config froze 17 trials before the run:
- Replays of axis-isolation Y trials 9, 3, 4, 10, and 16, with the original Y shift and zero grasp rotation.
- Zero-roll controls of those same Y shifts. Grasp rotation about the plug insertion axis was the negative of the previously reconstructed face roll.
- A roll sweep at zero jack shift, grasp roll −3, −2, −1, 0, +1, +2, and +3 deg.

**FACT.** The 5-joint arm does not command roll independently. A control that kept grasp rotation at zero would keep the configuration roll of the paired Y trial. The zero-roll control therefore kept the paired Y shift, jack rotation, grasp shift, teacher, supervisor, and physics, and changed only plug roll about the insertion axis.

**ASSUMPTION.** That grasp rotation changes plug roll and leaves the commanded tip origin and approach axis unchanged. The measured start tips stayed within 0.03 mm of the paired replay start tips. Achieved face roll stayed near zero and was not exactly zero.

**FACT.** Teacher v8, the supervisor, physics settings, and collision geometry were the same objects used by the earlier Phase 7 diagnostics.

Seventeen trials completed. The result file records 9 successes out of 17. Replay outcomes matched the prior Y trials.

## 3. Replay of the selected Y trials

**MEASUREMENT.** USD roll and nose clearance at first loaded contact reproduced the prior reconstructed values. First loaded contact was step 7 on every replay.

| run | Y mm | success | face roll deg | pitch / yaw deg | face nose clearance mm | first loaded pair | tip at contact mm | final depth mm | abort |
|-----|------|---------|---------------|-----------------|------------------------|-------------------|-------------------|----------------|-------|
| 0 | +1.657 | yes | −0.629 | −0.036 / 0.068 | +0.0224 | body / top | [0.030, −0.013, 0.009] | 14.996 | none |
| 1 | −1.2775 | no | +0.584 | −0.023 / 0.035 | +0.0429 | body / top | [−0.014, −0.002, 0.002] | 1.956 | penetration 0.113 mm |
| 2 | −2.555 | no | +1.164 | −0.027 / 0.040 | −0.0098 | body / top | [0.008, 0.001, −0.002] | −1.004 | success definition |
| 3 | +3.314 | no | −1.393 | −0.043 / 0.053 | −0.0827 | body / top and ledge right | [0.058, −0.014, 0.007] | 0.057 | penetration 0.118 mm |
| 4 | −5.984 | no | +2.698 | 0.006 / 0.044 | −0.2078 | body / top and right | [−0.053, 0.015, −0.004] | −1.018 | success definition |

**MEASUREMENT.** Settle port origins, millimetres: run 0 `[-310.000, -3.417, 100.000]`; run 1 `[-310.000, -6.351, 100.000]`; run 2 `[-310.000, -7.629, 100.000]`; run 3 `[-310.000, -1.760, 100.000]`; run 4 `[-310.000, -11.058, 100.000]`. Settle plug roll was 0.091 deg on every replay. Insertion-start roll was −0.794, +0.502, +1.069, −1.523, and +2.596 deg.

**MEASUREMENT.** Representative first loaded contacts:
- Run 0: body / top, port `[3.420, 5.794, 0.000]` mm, normal `[1.000, 0.000, −0.000]`, impulse 0.0159. All four nose corners inside. Supervisor overlap none.
- Run 1: body / top, port `[3.416, −5.813, 0.000]` mm, normal `[0.971, 0.000, −0.240]`, impulse 0.0203. All four nose corners inside. Supervisor overlap none.
- Run 2: body / top, port `[3.424, −5.773, 0.000]` mm, normal `[1.000, 0.000, 0.000]`, impulse 0.0165. One nose corner outside. Supervisor overlap 0.0040 mm.
- Run 3: body / top, port `[3.502, 5.746, 0.000]` mm, normal `[1.000, 0.000, 0.000]`, impulse 0.0114. One nose corner outside. Supervisor overlap 0.0151 mm.
- Run 4: body / top, port `[3.573, −5.673, 0.000]` mm, normal `[1.000, 0.000, 0.000]`, impulse 0.0105. All four nose corners outside. Supervisor overlap 0.0009 mm.

**MEASUREMENT.** During the failed rotation replays, tilt rose after the face. Run 2 reached 17.930 deg and ended at pitch −17.068 deg, yaw −0.352 deg, roll 0.247 deg. Run 4 reached 18.301 deg and ended at pitch −18.282 deg, yaw 0.899 deg, roll 1.991 deg. Roll during the run stayed within a few degrees of the face value. The large end rotation was pitch.

**MEASUREMENT.** Run 0 seated with roll from −0.813 to −0.629 deg, maximum tilt 0.086 deg, and maximum penetration 0.0067 mm. Run 1 entered to 1.956 mm, then aborted at penetration 0.1146 mm, with maximum tilt 0.479 deg and roll up to 0.945 deg.

## 4. Zero-roll controls

**MEASUREMENT.** All five zero-roll controls seated. Final depth was 14.996 to 14.997 mm. Achieved roll at the last pre-face sample, step 6, was −0.077 to −0.167 deg.

| run | Y mm | grasp roll deg | step-6 roll deg | step-6 clearance mm | first loaded step | first loaded pair | final depth mm | success |
|-----|------|----------------|-----------------|---------------------|-------------------|-------------------|----------------|---------|
| 5 | +1.657 | +0.629 | −0.167 | +0.0828 | 9 | latch / bottom | 14.996 | yes |
| 6 | −1.2775 | −0.584 | −0.077 | +0.0748 | 7 | body / top | 14.996 | yes |
| 7 | −2.555 | −1.164 | −0.088 | +0.0748 | 7 | body / top | 14.996 | yes |
| 8 | +3.314 | +1.393 | −0.136 | +0.0909 | 10 | body / top and latch / bottom | 14.997 | yes |
| 9 | −5.984 | −2.698 | −0.088 | +0.0626 | 7 | body / top | 14.996 | yes |

**MEASUREMENT.** On these controls, step-7 tip depth was already about 0.97 mm. Nose clearance at step 7 stayed positive, from 0.0442 to 0.0591 mm. Maximum tilt stayed at or below 0.032 deg. Maximum penetration stayed at or below 0.0015 mm. Roll during insertion stayed within 0.11 deg of the start roll on each control.

**MEASUREMENT.** First loaded contact was after the face on runs 5 and 8. Run 5 first loaded contact was latch / bottom at depth 2.970 mm. Run 8 first loaded contact was at depth 3.973 mm. On those two controls, first loaded contact is a later entry contact.

**MEASUREMENT.** Replay 1 failed with positive face clearance 0.0429 mm and roll 0.584 deg. The paired zero-roll control of the same Y shift seated, with step-6 roll −0.077 deg and step-6 clearance 0.0748 mm.

## 5. Bounded roll sweep at zero jack shift

**MEASUREMENT.** Jack shift was zero. Only grasp roll changed. Settle port origin was `[-310.000, -5.074, 100.000]` mm. First loaded contact was step 7 on every sweep trial.

| grasp roll deg | step-6 roll deg | step-6 clearance mm | step-7 roll deg | step-7 clearance mm | success | final depth mm | max tilt deg | outcome |
|----------------|-----------------|---------------------|-----------------|---------------------|---------|----------------|--------------|---------|
| −3 | −3.062 | −0.2180 | −2.997 | −0.2163 | no | −1.098 | 17.992 | face stall and rotation |
| −2 | −2.063 | −0.1136 | −1.995 | −0.1110 | no | −1.123 | 18.738 | face stall and rotation |
| −1 | −1.063 | −0.0141 | −0.890 | −0.0140 | yes | 14.993 | 0.157 | seated |
| 0 | −0.062 | +0.0855 | −0.062 | +0.0651 | yes | 14.996 | 0.029 | seated |
| +1 | +0.938 | +0.0053 | +0.942 | −0.0001 | yes | 14.996 | 0.046 | seated |
| +2 | +1.937 | −0.0991 | +2.010 | −0.1264 | no | −1.007 | 17.936 | face stall and rotation |
| +3 | +2.938 | −0.2057 | +3.002 | −0.2168 | no | −1.018 | 16.810 | face stall and rotation |

**MEASUREMENT.** At the −1 deg command, one nose corner was already outside at step 6, and the plug still seated. Supervisor overlap at first loaded contact was 0.0140 mm. At the +1 deg command, step-6 clearance was still positive at 0.0053 mm, and step-7 clearance was −0.0001 mm with one corner outside. That trial also seated. The ±2 deg and ±3 deg commands had negative step-6 clearance and failed at the face.

**MEASUREMENT.** First loaded contacts on the failed sweep trials were face contacts of the plug body against top, side, or ledge cubes. The −2 deg trial logged body / right at port `[3.066, −5.957, 0.000]` mm with normal `[1.000, 0.000, 0.000]`. The +2 deg trial logged body / right at port `[−3.120, −5.956, 0.000]` mm with normal `[0.979, 0.202, 0.000]`. The −1 deg success logged body / top. The 0 deg success first loaded contact was body / top at depth 0.973 mm, with normal nearly world −Z.

**MEASUREMENT.** Failed sweep trials ended with pitch between −16.7 and −18.7 deg. Seated sweep trials kept maximum tilt at or below 0.157 deg.

## 6. Whole-trial nose clearance

**MEASUREMENT.** The runner also stored the minimum nose-corner clearance over every logged step. Those minima were negative on every trial, including the seats, from −0.0224 mm on zero-roll run 9 to −0.3400 mm on sweep run 10.

**INTERPRETATION.** That whole-trial minimum is a cross-section test against the opening rectangle. It becomes negative when a nose corner leaves that rectangle during approach or after entry. The face metric used above is the clearance at the last pre-face sample and at first loaded contact.

## 7. Interpretation

**CONCLUSION.** The historical Y-trial rolls are usable. The five replays reproduced the prior face rolls, face clearances, and outcomes, and those rolls were measured from live USD orientation.

**CONCLUSION.** Isolated plug roll is sufficient to cause corner interference and insertion failure on this arm when jack shift is zero. Grasp rolls of ±2 deg and ±3 deg put nose corners outside the USD opening and produced face stalls. Grasp rolls of −1, 0, and +1 deg seated.

**CONCLUSION.** Cancelling the reconstructed face roll changed the four selected Y failures into seats, with the Y shift unchanged. The successful +1.657 mm Y trial also seated after its roll was cancelled. That supports roll as a cause of the selected Y failures.

**CONCLUSION.** The result is partial. A negative nose clearance of 0.014 mm did not prevent seating on the −1 deg sweep. The Y = −1.2775 mm replay failed while all four nose corners were still inside the opening. The zero-roll controls retained a residual roll of about 0.08 to 0.17 deg. These points do not establish one zero-clearance threshold.

**INTERPRETATION.** On the selected Y failures with absolute face roll of at least 1.16 deg, replay clearance was negative and the zero-roll control seated. On the Y = −1.2775 mm failure, face clearance was positive, and the zero-roll control still changed the outcome. Roll can affect insertion after the first face pose. The earlier Y-axis record already showed a later ledge contact on that trial.

**ASSUMPTION.** The grasp rotation also rotates the latch about the insertion axis. At the face, the latch is still about 2 mm behind the nose, so the face-clearance numbers are body measurements. After entry, latch contact is not separated from body roll by this diagnostic.

## 8. Limitations

Simulation only. Five Y values were replayed. The sweep used 1 deg steps at zero jack shift. Zero-roll controls used one cancellation angle per Y value and did not reach exactly 0 deg. The saved pre-run reconstruction check did not restore the logged contact pose; the replay USD measurements supplied that comparison afterward. Contact and clearance after the face were logged, and the latch contribution was not isolated. This record is separate from the stopped Phase 7 set-1 score. `PROJECT_STATUS.md` and `ENGINEERING_LOG.md` stay unchanged until this diagnostic is reviewed.
