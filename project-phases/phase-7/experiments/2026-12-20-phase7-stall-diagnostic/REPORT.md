# Phase 7 stop-on-stall diagnostic

**Date:** 2026-12-20  
**Scope:** simulation diagnostic. Teacher v8, the safety supervisor, ADR 0005, the 0.1 mm penetration budget, collision geometry, and physics settings were left unchanged. PPO was not retrained. Previous experiment records were left in place.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / HYPOTHESIS / CONCLUSION.

Records:
- Definition, written before the run: `experiments/2026-12-20-phase7-stall-diagnostic/EXPERIMENT.md`
- Config, written before the run: `robot/reports/data/phase7_stall_diagnostic_config.json`
- Prior-trace threshold check: `robot/reports/data/phase7_stall_threshold_prior_traces.json`
- Result: `robot/reports/data/phase7_stall_diagnostic.json`
- Traces: `experiments/2026-12-20-phase7-stall-diagnostic/traces/`
- Runner: `simulation/isaac/eval_phase7_stall_diagnostic.py`

This diagnostic is separate from the stopped Phase 7 set-1 score.

## 1. Methods

**FACT.** Teacher v8 commands a 1 mm port-frame step. While the tip is aligned, that step is insertion along port depth. The Phase 7 runner applies the command through the unchanged safety supervisor.

**FACT.** The stall detector is in the diagnostic runner. Teacher mode logs the detector and does not change commands. Stop-on-stall mode uses the same teacher and stops further commands when the frozen rule fires.

**DEFINITION.** A step is a stall candidate only when all of these are true:
- the teacher action is an insertion command, depth component greater than 0.5
- commanded tool depth progress is at least 0.5 mm, measured as goal depth minus true tip depth immediately before the command
- actual tool depth progress is below 0.2 mm
- actual tool displacement is below 0.2 mm, the Euclidean change of the true tip in the port frame

**DEFINITION.** Persistence window: 3 consecutive stall-candidate steps.

**DEFINITION.** On detection, the runner stops further teacher commands, holds the current joint command for 1.0 s, and logs that hold. There is no retry. A stall stop is recorded as `stall_stop` and is not an insertion success. ADR 0005 remains the insertion-success rule.

**COMPUTED.** Before the run, the same rule was applied to the existing axis-isolation and translation-sweep traces. Successful trials in those records had a maximum low-progress insertion streak of 2. Failed trials had a minimum streak of 6. The 3-step rule fired on none of those successes and on every one of those failures. That calculation selected the window.

**FACT.** Thirteen poses were frozen before the run. Each pose was run twice, teacher v8 and stop-on-stall, from the same settle and align path. Jack rotation and grasp stayed zero.

| pose | role | jack shift mm | prior record |
|------|------|---------------|--------------|
| 0 | success control | 0, 0, 0 | axis isolation id 0 |
| 1 | success control | 0, 1.657, 0 | axis isolation id 9 |
| 2 | failed pose | 0, −1.2775, 0 | axis isolation id 3 |
| 3 | failed pose | 0, −2.555, 0 | axis isolation id 4 |
| 4 | failed pose | 0, 3.314, 0 | axis isolation id 10 |
| 5 | failed pose | 0, −2.992, 0 | axis isolation id 15 |
| 6 | failed pose | 0, −5.984, 0 | axis isolation id 16 |
| 7 | failed pose | 0, −1.3655, 0 | axis isolation id 21 |
| 8 | failed pose | 0, −2.731, 0 | axis isolation id 22 |
| 9 | failed pose | −2.723, −2.555, 4.9 | translation sweep id 4 |
| 10 | failed pose | −0.343, 3.314, 1.17 | translation sweep id 9 |
| 11 | failed pose | −2.035, −5.984, −2.334 | translation sweep id 14 |
| 12 | failed pose | −0.339, −2.731, 3.391 | translation sweep id 19 |

**MEASUREMENT.** On every pose, the teacher run and the stop-on-stall run had the same start tip, start joints, and start roll. Port origin error after settle was 0.0 mm. GPU use for the process was 1581 MiB.

## 2. Trial results

**MEASUREMENT.** 26 trials completed. Insertion successes: 4. Stall stops: 11. The four insertion successes are the two controls under both modes. Every previously failed pose stopped under stop-on-stall and failed again under teacher v8.

| pose | teacher outcome | teacher depth mm | teacher max tilt deg | teacher max overlap mm | stop outcome | stop step | stop depth mm | stop max tilt deg | stop max overlap mm |
|------|-----------------|------------------|----------------------|------------------------|--------------|-----------|---------------|-------------------|---------------------|
| 0 | insertion success | 14.996 | 0.043 | 0.0013 | insertion success | — | 14.996 | 0.043 | 0.0013 |
| 1 | insertion success | 14.996 | 0.086 | 0.0067 | insertion success | — | 14.996 | 0.086 | 0.0067 |
| 2 | penetration abort 0.113 mm | 1.956 | 0.483 | 0.1146 | stall stop | 12 | 1.991 | 0.144 | 0.0367 |
| 3 | insertion failure | −1.004 | 17.930 | 0.0568 | stall stop | 9 | −0.007 | 0.127 | 0.0077 |
| 4 | penetration abort 0.118 mm | 0.057 | 0.746 | 0.1204 | stall stop | 9 | 0.018 | 0.184 | 0.0403 |
| 5 | penetration abort 1.117 mm | 0.558 | 9.890 | 1.1274 | stall stop | 9 | −0.006 | 0.129 | 0.0090 |
| 6 | insertion failure | −1.018 | 18.302 | 0.0400 | stall stop | 9 | −0.011 | 0.121 | 0.0013 |
| 7 | penetration abort 0.125 mm | 1.959 | 0.460 | 0.1260 | stall stop | 12 | 1.991 | 0.144 | 0.0441 |
| 8 | insertion failure | −1.004 | 17.933 | 0.0564 | stall stop | 9 | −0.006 | 0.128 | 0.0086 |
| 9 | penetration abort 0.113 mm | 0.055 | 1.158 | 0.1318 | stall stop | 11 | −0.009 | 0.102 | 0.0028 |
| 10 | insertion failure | −1.011 | 17.632 | 0.0110 | stall stop | 9 | −0.001 | 0.113 | 0.0112 |
| 11 | insertion failure | −1.035 | 18.491 | 0.0072 | stall stop | 10 | −0.012 | 0.129 | 0.0017 |
| 12 | penetration abort 0.179 mm | 0.098 | 2.011 | 0.2298 | stall stop | 9 | 0.020 | 0.234 | 0.0461 |

**MEASUREMENT.** Teacher outcomes on these poses match the earlier recorded failure classes. The zero control and the Y = +1.657 mm control seated again.

**MEASUREMENT.** On the Y = +1.657 mm control, the detector saw one stall-candidate step and did not reach the 3-step window. The plug then seated. The zero control had no stall-candidate step.

**MEASUREMENT.** Stop-on-stall did not convert any failed pose into an insertion success. Final depth on the eleven stops stayed between −0.012 mm and 1.991 mm.

## 3. State at the stall stop

**MEASUREMENT.** At every stop, commanded depth progress on the detecting step was 1.000 mm. Actual depth progress was between −0.008 mm and 0.006 mm. Actual displacement was between 0.005 mm and 0.017 mm.

| pose | stop step | depth mm | tilt deg | roll deg | pitch deg | overlap mm | loaded pair |
|------|-----------|----------|----------|----------|-----------|------------|-------------|
| 2 | 12 | 1.991 | 0.143 | 0.864 | −0.025 | 0.0365 | body / top; latch / ledge right |
| 3 | 9 | −0.007 | 0.126 | 1.351 | −0.047 | 0.0076 | body / top |
| 4 | 9 | 0.019 | 0.184 | −1.114 | −0.078 | 0.0403 | body / top |
| 5 | 9 | −0.006 | 0.128 | 1.549 | −0.050 | 0.0089 | body / top |
| 6 | 9 | −0.011 | 0.120 | 2.879 | 0.003 | 0.0013 | body / top |
| 7 | 12 | 1.992 | 0.135 | 0.889 | −0.019 | 0.0439 | body / top; latch / ledge right |
| 8 | 9 | −0.006 | 0.127 | 1.431 | −0.049 | 0.0084 | body / top |
| 9 | 11 | −0.009 | 0.101 | 1.373 | 0.067 | 0.0027 | body / top |
| 10 | 9 | −0.001 | 0.112 | −1.375 | 0.081 | 0.0110 | body / top and ledge right |
| 11 | 10 | −0.012 | 0.128 | 2.816 | 0.005 | 0.0012 | body / top and right |
| 12 | 9 | 0.020 | 0.233 | 1.774 | 0.052 | 0.0460 | body / ledge left and left |

**MEASUREMENT.** Poses 2 and 7 paused at the face for fewer than 3 steps, then entered to about 2.0 mm, then stalled. The detector fired on step 12, after that entry, while overlap was still 0.0365 mm and 0.0439 mm. The paired teacher runs continued and later aborted at 0.1146 mm and 0.1260 mm.

**MEASUREMENT.** The other failed poses stopped at the face, at steps 9, 10, or 11. Overlap at those stops stayed between 0.0012 mm and 0.0460 mm.

## 4. Hold after the stop

**MEASUREMENT.** Each stall stop was followed by a 1.0 s hold of the current joint command, logged in ten 0.1 s samples. Across the eleven holds, tilt changed by at most 0.010 deg, overlap changed by at most 0.002 mm, and depth changed by at most 0.001 mm. No hold produced a supervisor abort. End overlap after the hold stayed at or below 0.0461 mm.

**MEASUREMENT.** The largest hold tilt change was 0.0095 deg, on pose 7. The largest hold overlap change was 0.0020 mm, a decrease, on pose 4.

## 5. Trajectory comparison

**MEASUREMENT.** On pose 3, Y = −2.555 mm, both modes followed the same path through step 9. At step 6, depth was −0.029 mm, commanded depth progress was 1.000 mm, and actual depth progress was 1.005 mm. At step 7, actual depth progress fell to 0.027 mm while the command remained 1.000 mm. FK depth of the command was then 0.996 mm, and true depth was −0.002 mm. Loaded contact count was 36.

| step | teacher depth mm | teacher FK depth mm | teacher tilt deg | teacher overlap mm | stop-on-stall depth mm | stop-on-stall tilt deg |
|------|------------------|---------------------|------------------|--------------------|------------------------|------------------------|
| 6 | −0.029 | −0.002 | 0.005 | 0.0000 | −0.029 | 0.005 |
| 7 | −0.002 | 0.996 | 0.048 | 0.0040 | −0.002 | 0.048 |
| 8 | −0.004 | 1.994 | 0.086 | 0.0059 | −0.004 | 0.086 |
| 9 | −0.007 | 2.992 | 0.126 | 0.0076 | −0.007 | 0.126 |
| 12 | −0.002 | 5.985 | 0.424 | 0.0401 | stopped | — |
| 15 | −0.058 | 8.979 | 1.478 | 0.0542 | stopped | — |
| 20 | −0.247 | 13.966 | 4.638 | 0.0414 | stopped | — |
| 40 | −0.754 | 32.908 | 13.370 | 0.0195 | stopped | — |
| 80 | −1.003 | 44.852 | 17.078 | 0.0052 | stopped | — |

**MEASUREMENT.** After the matched step-9 state, teacher v8 continued for 71 further steps. True depth ended at −1.004 mm, FK depth reached 44.852 mm, tilt reached 17.930 deg, and end pitch was −17.068 deg. The stop-on-stall run ended after the hold at depth −0.007 mm, tilt 0.127 deg, pitch −0.048 deg, and roll 1.353 deg.

**MEASUREMENT.** The same pattern appears on the other large-tilt teacher failures. At the step where the paired stop fired, teacher tilt was still between 0.101 and 0.128 deg. Teacher end tilt on those poses was 9.890 to 18.491 deg, and end pitch was −9.888 to −18.282 deg.

**MEASUREMENT.** On the penetration-abort teacher failures, overlap at the paired stop step was still below the 0.1 mm budget. Teacher maximum overlap then reached 0.1146, 0.1204, 1.1274, 0.1260, 0.1318, and 0.2298 mm.

**MEASUREMENT.** Roll at the stop stayed close to the face roll already present on that pose. The large teacher end rotation on the tilt failures was pitch. Stopping the commands kept that later pitch change from occurring on these runs.

## 6. Limitations

Simulation only. Thirteen previously measured poses. One stall rule and one 3-step window. The detector uses oracle true-tip progress. It does not use a contact force. The stop holds the current command and does not retreat or realign. Partial-entry poses were allowed to enter about 2 mm before the later stall met the 3-step window. A stall stop is a failed insertion. This record is not a robustness claim and not a sim-to-real claim. `PROJECT_STATUS.md` and `ENGINEERING_LOG.md` stay unchanged until this diagnostic is reviewed.

## 7. Conclusions

**CONCLUSION.** On the eleven previously failed poses, commanded insertion progress continued after actual tool progress had stopped. Teacher v8 kept issuing commands. The paired stop-on-stall runs detected that mismatch and stopped.

**CONCLUSION.** Stopping further commanded motion prevented the additional plug rotation and penetration measured when teacher v8 continued. On the large-tilt failures, stop-on-stall maximum tilt stayed at or below 0.129 deg, while teacher maximum tilt reached 9.890 to 18.491 deg. On the penetration-abort failures, stop-on-stall maximum overlap stayed at or below 0.0461 mm, while teacher maximum overlap crossed the 0.1 mm budget.

**CONCLUSION.** The stop did not complete the insertion. All eleven stops remain insertion failures. The two success controls still seated, and the detector did not fire on them.

**CONCLUSION.** The 1.0 s hold after the stop did not produce the later rotation or penetration seen under continued teacher commands. The measured difference on these poses is the continued command after the stall.
