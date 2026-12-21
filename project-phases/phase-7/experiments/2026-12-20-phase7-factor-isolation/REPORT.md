# Phase 7 factor-isolation diagnostic

**Date:** 2026-12-20  
**Scope:** simulation diagnostic. Teacher v8, the safety supervisor, ADR 0005, the 0.1 mm penetration budget, collision geometry, and physics settings were left unchanged. PPO was not retrained. The frozen set-1 contract was not edited. Historical set-1 result files were left in place.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / HYPOTHESIS / UNKNOWN / CONCLUSION.

Records:
- Definition, written before the run: `experiments/2026-12-20-phase7-factor-isolation/EXPERIMENT.md`
- Config, written before the run: `robot/reports/data/phase7_factor_isolation_config.json`
- Result: `experiments/2026-12-20-phase7-factor-isolation/results/phase7_factor_isolation.json`
- Log: `experiments/2026-12-20-phase7-factor-isolation/results/phase7_factor_isolation.log`
- Traces: `experiments/2026-12-20-phase7-factor-isolation/traces/`
- Incomplete first attempt, not a score: `experiments/2026-12-20-phase7-factor-isolation/failed-attempt-1/`

This diagnostic is separate from the set-1 score. The counts below are diagnostic outcomes. They are not a robustness claim. Phase 7 is not complete.

## 1. Test matrix

**FACT.** The frozen set-1 list has 16 trials. Every set-1 trial combines jack translation, three jack rotations, grasp shift, and grasp rotation.

**DEFINITION.** This diagnostic copies those frozen values and applies one group at a time. No new random draw. Groups are not combined. The combined set-1 teacher score **0 / 16** stays a separate record.

| block | ids | applied | held at zero |
|-------|-----|---------|--------------|
| zero control | 0 | all factors zero | none |
| translation | 1–16 | set-1 `jack_shift_mm` | jack rotation, grasp |
| rotation | 17–32 | set-1 `jack_rot_deg`, all three axes together | jack translation, grasp |
| grasp | 33–48 | set-1 `grasp_shift_mm` and `grasp_rot_deg` | jack translation, jack rotation |

**FACT.** Teacher v8 aims in the settled true port frame. Success remains ADR 0005. Pose-application bounds, reused from the Phase 7 pose-after-reset check: port origin 0.2 mm, port axis 0.2°, grasp tip 0.2 mm, grasp rotation 0.2°.

**MEASUREMENT.** Before the scored trials, a +1.0° command on each jack axis changed the recovered port-relative angle by +1.0° on that axis and by 0.0° on the other two axes. All three sign checks passed.

**FACT.** The first launch stopped on trial 1 after a runner bug. Trial 0 of that launch seated. That attempt is preserved and is not this score. The frozen trial list was not changed. The completed run started 2026-12-20T16:02:03+05:30 and finished 2026-12-20T16:05:57+05:30, exit code 0.

## 2. Pose application

**MEASUREMENT.** On all 49 trials, pose application passed the written bounds. Maximum residuals: port origin 5.56e-14 mm, port axis 0.0°, grasp tip 1.20e-6 mm, grasp rotation 1.21e-6°.

**MEASUREMENT.** On the 16 combined-rotation trials, recovered `[roll, yaw, pitch]` matched the commanded set-1 rotation within 0.0°.

**MEASUREMENT.** GPU use for the process was 1581 MiB. All 49 trials completed.

## 3. Set-level result

| block | measured rate |
|-------|---------------|
| zero control | **1 / 1** |
| translation only | **6 / 16** |
| combined set-1 rotation only | **0 / 16** |
| grasp only | **0 / 16** |
| all 49 trials | **7 / 49** |

**MEASUREMENT.** No failed trial reached hold depth 14 mm. Failed hold depths stayed between −2.106 mm and +0.368 mm.

Failure counts:

| block | success | penetration abort | `success_definition` | `tip_step_1.00_gt_1.0` |
|-------|---------|-------------------|----------------------|------------------------|
| translation | 6 | 7 | 3 | 0 |
| rotation | 0 | 4 | 10 | 2 |
| grasp | 0 | 7 | 9 | 0 |

## 4. Translation block

**MEASUREMENT.** Translation-only seated set-1 sources 4, 6, 7, 8, 9, and 14. It failed sources 0, 1, 2, 3, 5, 10, 11, 12, 13, and 15.

**MEASUREMENT.** Sources 0–3 reproduced the earlier four-trial translation diagnostic: same abort reasons, same step counts, and the same hold tips to 0.001 mm.

| source | jack shift mm | start tip mm | start roll deg | steps | hold tip mm | max tilt deg | result |
|--------|---------------|--------------|----------------|-------|-------------|--------------|--------|
| 0 | −2.723, −2.555, 4.9 | −0.108, 0.010, −6.013 | 1.158 | 16 | 0.155, −0.017, 0.055 | 0.992 | `penetration_0.113_mm` |
| 1 | −0.343, 3.314, 1.17 | −0.005, −0.010, −6.002 | −1.551 | 80 | −0.214, 0.001, −1.011 | 17.632 | `success_definition` |
| 2 | −2.035, −5.984, −2.334 | −0.095, 0.016, −5.991 | 2.507 | 80 | −0.208, −0.022, −1.035 | 18.491 | `success_definition` |
| 3 | −0.339, −2.731, 3.391 | −0.022, 0.010, −6.014 | 1.211 | 15 | 0.084, 0.087, 0.098 | 1.568 | `penetration_0.179_mm` |
| 4 | −0.870, −1.197, 0.573 | −0.036, 0.004, −6.001 | 0.472 | 21 | −0.043, 0.027, 14.996 | 0.139 | success |
| 5 | −2.329, 0.266, 1.566 | −0.084, 0.000, −6.001 | −0.184 | 16 | 0.150, −0.015, 0.067 | 1.132 | `penetration_0.130_mm` |
| 6 | −2.478, 1.998, −0.564 | −0.085, −0.007, −5.992 | −0.937 | 22 | −0.006, 0.018, 14.996 | 0.127 | success |
| 7 | 1.449, −1.338, −1.794 | 0.045, 0.003, −5.996 | 0.514 | 22 | −0.038, 0.027, 14.995 | 0.050 | success |
| 8 | −2.641, 3.038, −1.208 | −0.089, −0.010, −5.989 | −1.378 | 22 | 0.011, 0.011, 14.590 | 0.408 | success |
| 9 | 1.146, −0.963, −3.407 | 0.036, 0.000, −5.988 | 0.343 | 21 | −0.052, 0.028, 14.997 | 0.045 | success |
| 10 | −2.954, 3.657, 4.3 | −0.098, −0.009, −6.007 | −1.790 | 16 | 0.169, −0.019, 0.066 | 1.028 | `penetration_0.128_mm` |
| 11 | −2.003, −3.791, 2.85 | −0.086, 0.013, −6.008 | 1.695 | 53 | 0.317, −0.092, 0.368 | 18.854 | `penetration_1.439_mm` |
| 12 | 1.717, −1.706, 1.687 | 0.054, 0.006, −6.011 | 0.711 | 17 | 0.160, −0.013, 0.065 | 1.156 | `penetration_0.132_mm` |
| 13 | −2.915, −4.601, 4.739 | −0.123, 0.016, −6.013 | 2.137 | 56 | 0.334, −0.042, 0.207 | 20.677 | `penetration_1.378_mm` |
| 14 | 2.016, 2.582, −4.47 | 0.075, −0.011, −5.983 | −1.122 | 23 | 0.007, 0.015, 14.844 | 0.159 | success |
| 15 | −2.531, −5.286, −4.061 | −0.110, 0.012, −5.984 | 2.149 | 80 | −0.337, 0.040, −1.015 | 18.318 | `success_definition` |

**MEASUREMENT.** Translation-only aligned starts stayed near the true axis: largest `|up|` 0.123 mm, largest `|lateral|` 0.016 mm. Start roll ranged from 0.184° to 2.507° in magnitude.

**INTERPRETATION.** Lateral `|y|` does not separate the outcomes on this list. Source 8 seated with `|y|` 3.038 mm. Source 5 aborted on penetration with `|y|` 0.266 mm.

## 5. Combined-rotation block

**MEASUREMENT.** Combined set-1 rotation, with translation and grasp at zero, seated **0 / 16**.

| source | jack rot `[roll, yaw, pitch]` deg | start tip mm | start roll deg | steps | hold tip mm | max tilt deg | pre-face nose clearance mm | result |
|--------|-----------------------------------|--------------|----------------|-------|-------------|--------------|----------------------------|--------|
| 0 | −1.51, 0.544, 2.129 | 0.005, −0.015, −5.974 | −2.709 | 13 | 0.142, 0.012, 0.061 | 1.020 | −0.3179 | `penetration_0.135_mm` |
| 1 | 1.622, −3.575, 0.490 | −0.053, 0.051, −6.007 | 9.930 | 80 | −0.452, −0.156, −1.003 | 16.662 | −1.0205 | `success_definition` |
| 2 | 0.508, −3.380, −2.501 | −0.063, 0.055, −6.031 | 10.083 | 80 | −0.842, −0.895, −1.064 | 11.873 | −1.6079 | `success_definition` |
| 3 | 1.040, −3.110, −1.026 | −0.054, 0.056, −6.023 | 8.996 | 80 | −0.398, −0.108, −1.013 | 17.181 | −0.9293 | `success_definition` |
| 4 | 0.317, 3.172, 4.875 | 0.010, −0.068, −5.934 | −5.396 | 80 | −0.456, 0.164, −0.999 | 15.926 | −0.5916 | `success_definition` |
| 5 | −0.846, 3.051, −1.063 | 0.026, −0.056, −6.005 | −8.556 | 80 | −0.677, 0.350, −1.050 | 15.616 | −0.8968 | `success_definition` |
| 6 | −1.386, 2.367, 1.332 | 0.021, −0.043, −5.980 | −6.592 | 80 | −0.386, 0.112, −1.014 | 16.567 | −0.6998 | `success_definition` |
| 7 | −0.929, −1.887, −4.098 | −0.057, 0.035, −6.044 | 5.058 | 80 | −5.381, −8.416, −2.106 | 30.927 | −1.4312 | `success_definition` |
| 8 | 1.619, 4.020, 2.566 | 0.031, −0.078, −5.956 | −6.494 | 80 | −0.841, 0.411, −1.026 | 14.988 | −0.8896 | `success_definition` |
| 9 | 1.409, 3.715, −4.158 | 0.029, −0.057, −6.028 | −10.107 | 68 | −0.752, 1.193, −1.628 | 31.878 | −1.5459 | `penetration_0.238_mm` |
| 10 | −1.571, −4.981, −4.211 | −0.091, 0.082, −6.043 | 14.434 | 79 | −1.002, −1.502, −1.035 | 10.756 | −2.2874 | `tip_step_1.00_gt_1.0` |
| 11 | −0.112, −4.943, −2.682 | −0.084, 0.080, −6.032 | 14.062 | 80 | −0.728, −1.088, −1.019 | 11.195 | −1.8298 | `tip_step_1.00_gt_1.0` |
| 12 | 1.398, 2.091, 1.512 | 0.021, −0.038, −5.978 | −3.169 | 80 | −0.360, 0.047, −1.021 | 16.851 | −0.3668 | `success_definition` |
| 13 | −1.560, −3.964, 3.853 | −0.059, 0.056, −5.967 | 6.050 | 80 | −0.438, −0.145, −1.022 | 16.453 | −0.6672 | `success_definition` |
| 14 | −1.346, 0.599, −3.701 | −0.020, −0.002, −6.038 | −3.268 | 77 | −1.386, 0.125, 1.020 | 31.962 | −0.3533 | `penetration_2.777_mm` |
| 15 | 1.594, 1.657, 4.993 | 0.003, −0.042, −5.938 | −1.420 | 12 | 0.130, −0.040, 0.048 | 0.833 | −0.1578 | `penetration_0.110_mm` |

**MEASUREMENT.** Combined-rotation aligned starts had largest `|up|` 0.091 mm and largest `|lateral|` 0.082 mm. Start roll magnitude ranged from 1.420° to 14.434°. Every trial recorded a negative minimum pre-face nose clearance, from −0.1578 mm to −2.2874 mm.

**MEASUREMENT.** On this list, start-roll sign was opposite the commanded yaw sign on every combined-rotation trial.

**INTERPRETATION.** The earlier single-axis rotation diagnostic left some roll, yaw, and pitch values seated. Combining the three set-1 rotation components removed every success on this 16-value list. That comparison uses two different trial designs. It does not by itself identify which pair of axes causes the combined failure.

## 6. Grasp block

**MEASUREMENT.** Grasp-only, with the jack at the nominal pose, seated **0 / 16**.

| source | grasp shift mm | grasp rot deg | start tip mm | start rpy deg | steps | hold tip mm | max tilt deg | result |
|--------|----------------|---------------|--------------|---------------|-------|-------------|--------------|--------|
| 0 | 0.752, 0.135, −0.07 | −1.836, 0.187, 0.937 | −0.005, 0.001, −5.999 | 0.927 / 1.837 / −0.185 | 13 | 0.103, 0.005, −0.132 | 2.231 | `penetration_0.125_mm` |
| 1 | 0.785, −0.138, −0.98 | 0.328, −2.158, 2.81 | −0.042, −0.002, −5.998 | 2.676 / −0.323 / 2.167 | 80 | −0.291, −0.082, −1.000 | 16.268 | `success_definition` |
| 2 | −0.873, 0.043, 0.615 | 1.881, −1.846, −3.118 | 0.017, 0.000, −6.007 | −3.222 / −1.879 / 1.846 | 17 | 0.391, −0.142, −0.092 | 2.633 | `penetration_0.120_mm` |
| 3 | −0.642, 0.14, −1.708 | 2.619, 1.047, 4.225 | −0.062, −0.003, −6.007 | 4.268 / −2.619 / −1.034 | 80 | −0.216, −0.056, −1.805 | 25.629 | `success_definition` |
| 4 | 0.015, 0.179, −0.442 | 1.688, −1.111, −4.817 | −0.018, 0.000, −5.999 | −4.832 / −1.688 / 1.116 | 80 | −0.107, −0.062, −1.701 | 29.445 | `success_definition` |
| 5 | −0.779, −0.291, 1.366 | 2.646, −1.707, 4.075 | 0.047, 0.001, −6.005 | 3.801 / −2.640 / 1.710 | 80 | −0.238, −0.137, −1.780 | 24.839 | `success_definition` |
| 6 | 0.011, −0.035, 0.752 | 0.818, 0.246, −3.6 | 0.024, −0.001, −6.002 | −3.674 / −0.818 / −0.249 | 80 | −0.209, −0.052, −1.643 | 28.106 | `success_definition` |
| 7 | 0.874, 0.23, −0.659 | 1.648, 2.003, −3.312 | −0.030, 0.002, −5.999 | −3.217 / −1.646 / −1.998 | 80 | 0.026, −0.051, −1.429 | 25.623 | `success_definition` |
| 8 | 0.297, 0.039, −0.416 | 2.513, 2.961, −4.628 | −0.018, 0.000, −5.998 | −4.546 / −2.515 / −2.957 | 80 | −0.175, −0.076, −1.665 | 30.443 | `success_definition` |
| 9 | −0.722, 0.025, 0.184 | −1.638, 2.285, 0.075 | 0.005, 0.000, −6.005 | −0.042 / 1.636 / −2.287 | 6 | −0.110, 0.005, −0.003 | 2.834 | `penetration_0.261_mm` |
| 10 | 0.969, −0.144, 1.92 | −2.946, 0.652, 0.835 | 0.067, −0.002, −5.999 | 0.675 / 2.944 / −0.672 | 11 | 0.293, −0.022, −0.254 | 3.134 | `penetration_0.104_mm` |
| 11 | 0.127, 0.242, −1.812 | 2.204, −2.033, 3.137 | −0.067, 0.001, −5.996 | 3.103 / −2.205 / 2.048 | 80 | −0.239, −0.136, −1.663 | 24.205 | `success_definition` |
| 12 | −0.451, 0.217, 0.004 | −2.029, 0.225, 0.444 | −0.002, −0.001, −6.002 | 0.469 / 2.029 / −0.222 | 13 | 0.285, −0.003, −0.150 | 2.366 | `penetration_0.122_mm` |
| 13 | 0.145, 0.293, 0.985 | 0.801, −0.609, −4.421 | 0.031, 0.004, −6.003 | −4.363 / −0.801 / 0.603 | 80 | −0.201, −0.095, −1.272 | 21.658 | `success_definition` |
| 14 | 0.935, −0.01, −1.727 | −0.973, 2.205, 3.834 | −0.063, −0.001, −5.993 | 3.732 / 0.971 / −2.192 | 57 | 0.069, −0.027, −1.253 | 23.243 | `penetration_0.103_mm` |
| 15 | −0.716, 0.198, −1.18 | 1.754, 2.359, −0.025 | −0.042, −0.004, −6.006 | 0.073 / −1.753 / −2.350 | 6 | −0.106, 0.004, −0.002 | 2.952 | `penetration_0.278_mm` |

Start rpy order is roll / yaw / pitch.

**MEASUREMENT.** Grasp-only aligned starts kept the true tip near the axis: largest `|up|` 0.067 mm, largest `|lateral|` 0.004 mm. The plug orientation was not nominal. Start roll reached 4.832°, start pitch 2.957°, and start yaw 2.944° in magnitude.

**MEASUREMENT.** Sources 9 and 15 aborted on penetration at step 6. Cube overlap was 0.261 mm on `jack/right` and 0.278 mm on `jack/left`. Those two steps recorded `n_loaded` 0, so no loaded PhysX contact point was stored.

**INTERPRETATION.** Grasp-only failure is not a missed tip centre at the aligned start. The oracle align placed the true tip near the opening, and the residual plug rotation remained.

## 7. Comparison with the set-1 teacher

**MEASUREMENT.** Set-1 teacher remains **0 / 16**. That score used translation, rotation, and grasp together.

**COMPUTED.** On every set-1 source, both the combined-rotation trial and the grasp trial failed. Translation alone failed 10 / 16 sources and seated 6 / 16.

| source | translation only | combined rotation only | grasp only | set-1 teacher |
|--------|------------------|------------------------|------------|---------------|
| 0 | fail, penetration | fail, penetration | fail, penetration | fail, penetration |
| 1 | fail, no seat | fail, no seat | fail, no seat | fail, no seat |
| 2 | fail, no seat | fail, no seat | fail, penetration | fail, no seat |
| 3 | fail, penetration | fail, no seat | fail, no seat | fail, no seat |
| 4 | success | fail, no seat | fail, no seat | fail, no seat |
| 5 | fail, penetration | fail, no seat | fail, no seat | fail, penetration |
| 6 | success | fail, no seat | fail, no seat | fail, no seat |
| 7 | success | fail, no seat | fail, no seat | fail, penetration |
| 8 | success | fail, no seat | fail, no seat | fail, no seat |
| 9 | success | fail, penetration | fail, penetration | fail, penetration |
| 10 | fail, penetration | fail, tip step | fail, penetration | fail, no seat |
| 11 | fail, penetration | fail, tip step | fail, no seat | fail, no seat |
| 12 | fail, penetration | fail, no seat | fail, penetration | fail, penetration |
| 13 | fail, penetration | fail, no seat | fail, no seat | fail, no seat |
| 14 | success | fail, penetration | fail, penetration | fail, penetration |
| 15 | fail, no seat | fail, penetration | fail, penetration | fail, penetration |

**INTERPRETATION.** Translation alone does not explain the set-1 zero. Six frozen translations seated when rotation and grasp were removed, and the same sources still failed on the combined set-1 teacher run.

**INTERPRETATION.** On this frozen list, either the combined set-1 rotation group or the grasp group was already enough for teacher v8 to fail every trial. The set-1 zero is therefore over-determined on these 16 poses: more than one isolated group failed every source.

**HYPOTHESIS.** A later controller or pose correction would need to handle both combined jack rotation and grasp orientation. This run does not test that change, and it does not show that removing one group would make the combined set succeed.

## 8. Protected files

**MEASUREMENT.** After the run, these hashes still matched the pre-run records:

| file | SHA-256 |
|------|---------|
| `phase7_set1_config.json` | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` |
| `phase7_set1_eval_config.json` | `ee174c49448a8370cef39c5161a5c36674bd7471a9aec96458d03d212a067f2e` |
| `phase7_oracle.json` | `690d0ec9ea2e6e0a65f3b37eb614d0bc84553ffa12014cc217f778e4c57de46d` |
| `phase7_n1_perception.json` | `1208eb665d16ca8623a2fb5e92ba1b0d7fc965e0f1660134f0201df230f5c5bf` |
| `phase7_policy_perception.json` | `f245e4d63c7882bcfa2803a7652d4a3afb33ee23bc72d01640f9bdb5d680a39b` |
| teacher v8 | `6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc` |
| safety supervisor | `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca` |
| ADR 0005 | `59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c` |

Frozen diagnostic config SHA-256: `1d71a502cf7acb2c5c83d28e7178bceae4146f7af4eca9b11050fbb5f7069221`.

## 9. Limitations

Simulation only. One controller, teacher v8, with oracle true-port aiming. One diagnostic list copied from the frozen set-1 values. Groups were tested separately. Pairwise combinations were not run. Perception-in-the-loop controllers were not run.

The 7 / 49 count is a diagnostic tally on this list. It is not a Phase 7 set-1 score, not a robustness claim, and not a sim-to-real claim.

Nose clearance is a geometric measurement from USD corners. It is not the PhysX contact condition. Sources 9 and 15 in the grasp block aborted on cube overlap with no loaded contact stored.

`PROJECT_STATUS.md` and `ENGINEERING_LOG.md` stay unchanged until this diagnostic is reviewed.

## 10. Conclusions

**CONCLUSION.** The fixture and grasp transforms applied the frozen set-1 values. Pose residuals stayed inside the written bounds.

**CONCLUSION.** On this isolated sample, teacher v8 seated the zero control and 6 of 16 translation-only trials. Combined set-1 rotation seated 0 of 16. Grasp alone seated 0 of 16.

**CONCLUSION.** The set-1 teacher zero is not explained by jack translation alone. Combined rotation and grasp offset each failed every frozen set-1 value when applied alone.

**CONCLUSION.** These measurements describe teacher v8 on isolated set-1 factor groups. They do not establish robustness, and they do not close Phase 7.
