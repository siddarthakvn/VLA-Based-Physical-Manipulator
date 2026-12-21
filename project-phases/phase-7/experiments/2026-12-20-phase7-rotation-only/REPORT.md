# Phase 7 rotation-only diagnostic

**Date:** 2026-12-20  
**Scope:** simulation diagnostic. Teacher v8, the safety supervisor, ADR 0005, the 0.1 mm penetration budget, collision geometry, and physics settings were left unchanged. PPO was not retrained. Previous Phase 7 records were left in place. The frozen set-1 contract was not edited.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / HYPOTHESIS / UNKNOWN / CONCLUSION.

Records:
- Definition, written before the run: `experiments/2026-12-20-phase7-rotation-only/EXPERIMENT.md`
- Config, written before the run: `robot/reports/data/phase7_rotation_only_config.json`
- Result: `robot/reports/data/phase7_rotation_only.json`
- Traces: `experiments/2026-12-20-phase7-rotation-only/traces/`
- Runner: `simulation/isaac/eval_phase7_rotation_only.py`

This diagnostic is separate from the stopped Phase 7 set-1 score. The counts below are diagnostic outcomes. They are not a robustness claim.

## 1. Test matrix and rationale

**FACT.** The Phase 7 fixture transform supports three jack rotations: port roll, world-z yaw, and world-y pitch.

`T_fix = trans(face + shift) @ rot(world z, yaw) @ rot(world y, pitch) @ rot(-port_z, roll) @ trans(-face)`

`jack_rot_deg` order is `[roll_port, yaw_world_z, pitch_world_y]`. Set-1 ranges are roll ±2°, yaw ±5°, and pitch ±5°.

**FACT.** The frozen set-1 list has 16 trials, seed `20261220`. Every set-1 trial combines nonzero values on all three rotation axes with jack translation and grasp offsets. No set-1 trial is rotation-only.

**DEFINITION.** This diagnostic uses the 16 frozen set-1 values of each rotation component, one axis at a time. Jack translation stays zero. Grasp shift and grasp rotation stay zero. The other two rotation components stay zero. Axes are not combined.

| block | ids | applied rotation | count |
|-------|-----|------------------|-------|
| zero control | 0 | 0, 0, 0 | 1 |
| roll only | 1–16 | set-1 `roll_port`, yaw 0, pitch 0 | 16 |
| yaw only | 17–32 | set-1 `yaw_world_z`, roll 0, pitch 0 | 16 |
| pitch only | 33–48 | set-1 `pitch_world_y`, roll 0, yaw 0 | 16 |

**FACT.** Teacher v8 is the diagnostic controller. The Phase 7 runner aims in the settled true port frame. Success remains ADR 0005.

**MEASUREMENT.** Before the scored trials, a +1.0° command on each axis changed the recovered port-relative angle by +1.0° on that axis and by 0.0° on the other two axes. All three sign checks passed.

## 2. Pose application after reset

**MEASUREMENT.** On all 49 trials, recovered port-relative rotation matched the commanded `[roll, yaw, pitch]` within 4.4e-16 deg. Port origin error after settle was 0.0 mm. Port axis error was 0.0 deg. Grasp tip error was 0.0 mm. The settled port origin stayed `[-310.000, -5.074, 100.000]` mm, because each rotation is applied about the face.

**MEASUREMENT.** Live port-frame opening bounds were the same on every trial, within 3e-14 mm: up ±3.4163 mm, lateral ±5.9563 mm, slot lateral ±3.1496 mm, slot bottom −4.7837 mm. Those bounds match the earlier roll-validation opening.

**MEASUREMENT.** GPU use for the process was 1581 MiB. All 49 trials completed.

**DEFINITION.** Settle relative pose is the plug tip and plug rpy in the live port frame after the physics reset, before the arm is moved to the align pose. Aligned start is the pose after the unchanged align step, at commanded depth −6 mm. Pre-face alignment is the last logged sample with tip depth below 0. On a trial that never enters, that sample is the stall pose.

**DEFINITION.** Plug roll is `atan2(plug_x_port_lateral, plug_x_port_up)`. Nose clearance uses the four body corners with the largest port depth and the live port-frame opening. A negative value means at least one nose corner is outside the opening polygon. First loaded contact is the first plug-to-jack PhysX contact with nonzero impulse and separation at or below 0.05 mm. The reported location and normal are the first loaded point of that step. The normal is the PhysX world normal.

**MEASUREMENT.** The zero control also recorded a negative pre-face nose clearance, −0.0389 mm, and still seated. A small negative clearance is therefore not by itself a failure marker.

## 3. Trial-by-trial measurements

**MEASUREMENT.** 49 trials completed. Diagnostic successes: 22 / 49. Zero control: 1 / 1. Roll only: 7 / 16. Yaw only: 1 / 16. Pitch only: 13 / 16.

Settle tip is far from the opening because the arm is still at the reset pose. The insertion measurements start after align.

| id | axis | commanded rot deg | recovered rot deg | settle tip mm | settle rpy deg | aligned start tip mm | start rpy deg | last depth<0 tip mm | pre-face rpy deg | first contact | location port mm | normal world | min pre-face clearance mm | final depth mm | max tilt deg | max overlap mm | result |
|----|------|-------------------|-------------------|---------------|----------------|----------------------|---------------|---------------------|--------------------------|---------------|------------------|--------------|---------------------------|----------------|--------------|----------------|--------|
| 0 | none | 0.000, 0.000, 0.000 | 0.000, 0.000, -0.000 | 80.021, -0.009, -25.906 | 0.091 / 1.375 / 0.026 | -0.002, -0.000, -6.000 | -0.063 / 0.002 / 0.000 | -0.025, 0.002, -0.033 | -0.062 / 0.008 / 0.002 | body/top | 3.416, 5.842, 0.423 | 0.000, 0.001, -1.000 | -0.0389 | 14.996 | 0.029 | 0.0013 | success |
| 1 | roll_port | -1.510, 0.000, 0.000 | -1.510, 0.000, -0.000 | 79.993, -2.118, -25.906 | -1.419 / 1.374 / 0.063 | -0.002, -0.000, -6.000 | -1.573 / 0.002 / 0.000 | -0.203, -0.009, -1.188 | -1.485 / -21.061 / -0.522 | body/ledge_right | -3.426, -5.750, 0.000 | 1.000, 0.000, 0.000 | -0.1916 | -1.188 | 21.202 | 0.0091 | success_definition |
| 2 | roll_port | 1.622, 0.000, 0.000 | 1.622, 0.000, -0.000 | 79.989, 2.256, -25.906 | 1.713 / 1.375 / -0.012 | -0.002, -0.000, -6.000 | 1.559 / 0.002 / 0.000 | -0.206, -0.060, -1.302 | 1.512 / -23.419 / 0.534 | body/ledge_left | 3.489, -5.747, 0.000 | 1.000, -0.000, -0.000 | -0.1902 | -1.305 | 23.424 | 0.0207 | success_definition |
| 3 | roll_port | 0.508, 0.000, 0.000 | 0.508, 0.000, -0.000 | 80.018, 0.700, -25.906 | 0.599 / 1.375 / 0.014 | -0.002, -0.000, -6.000 | 0.445 / 0.002 / 0.000 | -0.008, 0.000, -0.031 | 0.446 / 0.003 / 0.001 | body/top | 3.416, -5.815, 0.000 | 0.969, 0.002, -0.247 | -0.0778 | 14.996 | 0.038 | 0.0017 | success |
| 4 | roll_port | 1.040, 0.000, 0.000 | 1.040, 0.000, -0.000 | 80.008, 1.443, -25.906 | 1.131 / 1.375 / 0.001 | -0.002, -0.000, -6.000 | 0.977 / 0.002 / 0.000 | 0.001, 0.004, -0.057 | 1.628 / -1.444 / 0.324 | body/top | 3.416, -5.785, 0.000 | 1.000, -0.000, -0.000 | -0.1317 | 0.137 | 2.351 | 0.3024 | penetration_0.270_mm |
| 5 | roll_port | 0.317, 0.000, 0.000 | 0.317, 0.000, -0.000 | 80.020, 0.433, -25.906 | 0.408 / 1.375 / 0.019 | -0.002, -0.000, -6.000 | 0.254 / 0.002 / 0.000 | -0.016, 0.001, -0.032 | 0.255 / 0.005 / 0.001 | body/top | 3.416, -5.827, 0.000 | 0.953, 0.002, -0.304 | -0.0584 | 14.996 | 0.039 | 0.0014 | success |
| 6 | roll_port | -0.846, 0.000, 0.000 | -0.846, 0.000, -0.000 | 80.012, -1.191, -25.906 | -0.755 / 1.374 / 0.047 | -0.002, -0.000, -6.000 | -0.909 / 0.002 / 0.000 | 0.015, -0.001, -0.028 | -0.908 / -0.003 / 0.001 | body/top | 3.416, 5.788, 0.000 | 0.952, -0.005, -0.305 | -0.1248 | 14.995 | 0.168 | 0.0071 | success |
| 7 | roll_port | -1.386, 0.000, 0.000 | -1.386, 0.000, -0.000 | 79.997, -1.945, -25.906 | -1.295 / 1.374 / 0.060 | -0.002, -0.000, -6.000 | -1.449 / 0.002 / 0.000 | 0.036, -0.001, -0.026 | -1.448 / -0.008 / 0.001 | body/ledge_right | 3.483, 5.757, 0.000 | 1.000, -0.000, -0.000 | -0.1792 | 14.607 | 0.421 | 0.0579 | success |
| 8 | roll_port | -0.929, 0.000, 0.000 | -0.929, 0.000, -0.000 | 80.010, -1.307, -25.906 | -0.838 / 1.374 / 0.049 | -0.002, -0.000, -6.000 | -0.992 / 0.002 / 0.000 | 0.019, -0.001, -0.028 | -0.992 / -0.004 / 0.001 | body/top | 3.420, 5.784, 0.000 | 1.000, -0.000, -0.000 | -0.1332 | 14.995 | 0.159 | 0.0113 | success |
| 9 | roll_port | 1.619, 0.000, 0.000 | 1.619, 0.000, -0.000 | 79.989, 2.252, -25.906 | 1.710 / 1.375 / -0.012 | -0.002, -0.000, -6.000 | 1.556 / 0.002 / 0.000 | -0.197, -0.062, -1.304 | 1.500 / -23.488 / 0.520 | body/ledge_left | 3.489, -5.747, 0.000 | 1.000, -0.000, -0.000 | -0.1899 | -1.304 | 23.621 | 0.0302 | success_definition |
| 10 | roll_port | 1.409, 0.000, 0.000 | 1.409, 0.000, -0.000 | 79.997, 1.958, -25.906 | 1.500 / 1.375 / -0.007 | -0.002, -0.000, -6.000 | 1.346 / 0.002 / 0.000 | 0.034, -0.004, -0.001 | 1.491 / -0.050 / 0.062 | body/ledge_left | 3.469, -5.761, 0.000 | 1.000, -0.000, -0.000 | -0.1688 | 0.071 | 1.212 | 0.1576 | penetration_0.139_mm |
| 11 | roll_port | -1.571, 0.000, 0.000 | -1.571, 0.000, -0.000 | 79.991, -2.203, -25.906 | -1.480 / 1.374 / 0.064 | -0.002, -0.000, -6.000 | -1.634 / 0.002 / 0.000 | -0.207, -0.007, -1.215 | -1.539 / -21.540 / -0.548 | body/ledge_right | -3.436, -5.746, 0.000 | 1.000, 0.000, 0.000 | -0.1977 | -1.214 | 21.575 | 0.0095 | success_definition |
| 12 | roll_port | -0.112, 0.000, 0.000 | -0.112, 0.000, -0.000 | 80.021, -0.166, -25.906 | -0.021 / 1.375 / 0.029 | -0.002, -0.000, -6.000 | -0.175 / 0.002 / 0.000 | -0.023, 0.001, -0.033 | -0.174 / 0.007 / 0.002 | body/top | 3.416, 5.832, 0.578 | 0.000, 0.001, -1.000 | -0.0503 | 14.996 | 0.031 | 0.0013 | success |
| 13 | roll_port | 1.398, 0.000, 0.000 | 1.398, 0.000, -0.000 | 79.997, 1.943, -25.906 | 1.489 / 1.375 / -0.007 | -0.002, -0.000, -6.000 | 1.335 / 0.002 / 0.000 | 0.033, -0.004, -0.001 | 1.487 / -0.050 / 0.065 | body/ledge_left | 3.469, -5.762, 0.000 | 1.000, -0.000, -0.000 | -0.1677 | 0.071 | 1.214 | 0.1576 | penetration_0.139_mm |
| 14 | roll_port | -1.560, 0.000, 0.000 | -1.560, 0.000, -0.000 | 79.991, -2.188, -25.906 | -1.469 / 1.374 / 0.064 | -0.002, -0.000, -6.000 | -1.623 / 0.002 / 0.000 | -0.206, -0.007, -1.215 | -1.528 / -21.539 / -0.544 | body/ledge_right | -3.434, -5.746, 0.000 | 1.000, 0.000, 0.000 | -0.1966 | -1.215 | 21.574 | 0.0094 | success_definition |
| 15 | roll_port | -1.346, 0.000, 0.000 | -1.346, 0.000, -0.000 | 79.999, -1.889, -25.906 | -1.255 / 1.374 / 0.059 | -0.002, -0.000, -6.000 | -1.409 / 0.002 / 0.000 | 0.036, -0.001, -0.026 | -1.408 / -0.008 / 0.001 | body/ledge_right | 3.478, 5.759, 0.000 | 1.000, -0.000, -0.000 | -0.1751 | 14.632 | 0.423 | 0.0567 | success |
| 16 | roll_port | 1.594, 0.000, 0.000 | 1.594, 0.000, -0.000 | 79.990, 2.217, -25.906 | 1.685 / 1.375 / -0.012 | -0.002, -0.000, -6.000 | 1.531 / 0.002 / 0.000 | -0.206, -0.069, -1.412 | 1.509 / -25.511 / 0.611 | body/ledge_left | 3.488, -5.749, 0.000 | 1.000, -0.000, -0.000 | -0.1874 | -1.412 | 25.516 | 0.0528 | success_definition |
| 17 | yaw_world_z | 0.000, 0.544, 0.000 | 0.000, 0.544, -0.000 | 80.021, -0.255, -25.905 | 0.104 / 1.375 / 0.570 | 0.005, -0.009, -5.998 | -1.360 / 0.000 / -0.003 | 0.041, -0.006, -0.025 | -1.366 / -0.009 / -0.001 | body/top | 3.480, 5.756, 0.000 | 1.000, 0.010, -0.000 | -0.1771 | 14.615 | 0.416 | 0.0528 | success |
| 18 | yaw_world_z | 0.000, -3.575, 0.000 | 0.000, -3.575, -0.000 | 80.021, 1.606, -25.856 | 0.005 / 1.378 / -3.549 | -0.053, 0.058, -6.013 | 8.567 / 0.013 / 0.023 | -0.459, -0.147, -1.000 | 3.919 / -14.882 / -0.607 | body/right | 4.118, -5.244, 0.000 | 0.998, -0.062, 0.000 | -0.8987 | -1.000 | 16.742 | 0.0132 | success_definition |
| 19 | yaw_world_z | 0.000, -3.380, 0.000 | 0.000, -3.380, -0.000 | 80.021, 1.518, -25.861 | 0.010 / 1.377 / -3.354 | -0.050, 0.054, -6.011 | 8.096 / 0.012 / 0.022 | -0.436, -0.138, -1.017 | 3.833 / -15.543 / -0.381 | body/right | 4.077, -5.281, -0.000 | 0.998, -0.059, 0.000 | -0.8493 | -1.017 | 16.895 | 0.0136 | success_definition |
| 20 | yaw_world_z | 0.000, -3.110, 0.000 | 0.000, -3.110, -0.000 | 80.021, 1.396, -25.868 | 0.016 / 1.377 / -3.084 | -0.045, 0.050, -6.010 | 7.443 / 0.011 / 0.020 | -0.400, -0.110, -1.024 | 3.781 / -16.218 / -0.012 | body/right | 4.020, -5.330, 0.000 | 0.999, -0.054, 0.000 | -0.7805 | -1.023 | 17.112 | 0.0136 | success_definition |
| 21 | yaw_world_z | 0.000, 3.172, 0.000 | 0.000, 3.172, -0.000 | 80.021, -1.443, -25.866 | 0.167 / 1.377 / 3.198 | 0.031, -0.055, -5.992 | -7.487 / -0.006 / -0.021 | -0.617, 0.311, -1.028 | -0.850 / -12.369 / 3.142 | body/ledge_right | 4.101, 5.326, 0.000 | 0.998, 0.056, -0.000 | -0.7988 | -1.028 | 15.781 | 0.0101 | success_definition |
| 22 | yaw_world_z | 0.000, 3.051, 0.000 | 0.000, 3.051, -0.000 | 80.021, -1.388, -25.869 | 0.164 / 1.377 / 3.077 | 0.031, -0.053, -5.992 | -7.211 / -0.006 / -0.020 | -0.585, 0.287, -1.013 | -0.989 / -12.512 / 2.873 | body/ledge_right | 4.074, 5.347, -0.000 | 0.999, 0.053, -0.000 | -0.7720 | -1.013 | 15.781 | 0.0100 | success_definition |
| 23 | yaw_world_z | 0.000, 2.367, 0.000 | 0.000, 2.367, -0.000 | 80.021, -1.079, -25.883 | 0.148 / 1.376 / 2.393 | 0.024, -0.041, -5.993 | -5.639 / -0.005 / -0.016 | -0.439, 0.152, -1.009 | -1.631 / -14.664 / 1.417 | body/ledge_right | 2.764, -6.165, 0.000 | 0.999, 0.041, -0.000 | -0.6170 | -1.009 | 16.615 | 0.0104 | success_definition |
| 24 | yaw_world_z | 0.000, -1.887, 0.000 | 0.000, -1.887, -0.000 | 80.021, 0.844, -25.892 | 0.046 / 1.376 / -1.861 | -0.027, 0.030, -6.005 | 4.482 / 0.008 / 0.012 | -0.262, -0.025, -1.002 | 2.689 / -17.368 / 0.545 | body/right | 3.754, -5.545, -0.000 | 0.999, -0.033, 0.000 | -0.4642 | -1.001 | 17.749 | 0.0111 | success_definition |
| 25 | yaw_world_z | 0.000, 4.020, 0.000 | 0.000, 4.020, -0.000 | 80.021, -1.825, -25.842 | 0.187 / 1.378 / 4.046 | 0.037, -0.069, -5.994 | -9.399 / -0.008 / -0.027 | -0.868, 0.494, -1.072 | -0.263 / -10.802 / 4.578 | body/ledge_right | 4.217, 5.221, 0.000 | 0.998, 0.070, -0.000 | -0.9817 | -1.073 | 14.956 | 0.0105 | tip_step_1.00_gt_1.0 |
| 26 | yaw_world_z | 0.000, 3.715, 0.000 | 0.000, 3.715, -0.000 | 80.021, -1.688, -25.851 | 0.180 / 1.378 / 3.741 | 0.035, -0.064, -5.993 | -8.715 / -0.008 / -0.025 | -0.877, 0.494, -1.093 | 0.504 / -10.883 / 4.859 | body/ledge_right | 4.154, 5.271, -0.000 | 0.998, 0.065, -0.000 | -0.9194 | -1.094 | 15.372 | 0.0103 | tip_step_1.00_gt_1.0 |
| 27 | yaw_world_z | 0.000, -4.981, 0.000 | 0.000, -4.981, -0.000 | 80.021, 2.240, -25.809 | -0.029 / 1.380 / -4.955 | -0.076, 0.079, -6.008 | 11.948 / 0.017 / 0.032 | -0.451, -0.058, -1.012 | 9.249 / -16.619 / 3.377 | body/right | 4.448, -5.026, -0.000 | 0.996, -0.087, 0.000 | -1.2217 | -1.012 | 18.008 | 0.0144 | success_definition |
| 28 | yaw_world_z | 0.000, -4.943, 0.000 | 0.000, -4.943, -0.000 | 80.021, 2.223, -25.810 | -0.028 / 1.380 / -4.917 | -0.075, 0.078, -6.008 | 11.857 / 0.017 / 0.032 | -0.460, -0.121, -1.026 | 8.589 / -17.474 / 2.978 | body/right | 4.440, -5.034, -0.000 | 0.996, -0.086, 0.000 | -1.2136 | -1.026 | 17.984 | 0.0141 | success_definition |
| 29 | yaw_world_z | 0.000, 2.091, 0.000 | 0.000, 2.091, -0.000 | 80.021, -0.955, -25.888 | 0.141 / 1.376 / 2.117 | 0.022, -0.036, -5.994 | -5.000 / -0.004 / -0.014 | -0.380, 0.085, -1.025 | -1.943 / -15.965 / 0.686 | body/ledge_right | 2.831, -6.131, -0.000 | 0.999, 0.037, -0.000 | -0.5529 | -1.025 | 16.773 | 0.0101 | success_definition |
| 30 | yaw_world_z | 0.000, -3.964, 0.000 | 0.000, -3.964, -0.000 | 80.021, 1.782, -25.845 | -0.004 / 1.378 / -3.938 | -0.059, 0.064, -6.016 | 9.505 / 0.014 / 0.026 | -0.356, 0.024, -1.002 | 6.387 / -17.594 / 1.941 | body/right | 4.198, -5.171, -0.000 | 0.998, -0.069, 0.000 | -0.9962 | -1.001 | 18.000 | 0.0156 | success_definition |
| 31 | yaw_world_z | 0.000, 0.599, 0.000 | 0.000, 0.599, -0.000 | 80.021, -0.280, -25.904 | 0.106 / 1.375 / 0.625 | 0.006, -0.010, -5.998 | -1.491 / 0.000 / -0.004 | 0.045, -0.006, -0.024 | -1.497 / -0.010 / -0.002 | body/ledge_right | 3.497, 5.748, -0.000 | 1.000, 0.010, -0.000 | -0.1909 | 0.058 | 0.718 | 0.1214 | penetration_0.119_mm |
| 32 | yaw_world_z | 0.000, 1.657, 0.000 | 0.000, 1.657, -0.000 | 80.021, -0.758, -25.895 | 0.131 / 1.376 / 1.683 | 0.017, -0.028, -5.995 | -3.987 / -0.003 / -0.011 | -0.303, 0.039, -1.006 | -1.968 / -16.734 / 0.034 | body/ledge_right | 2.934, -6.076, -0.000 | 1.000, 0.029, -0.000 | -0.4501 | -1.006 | 17.122 | 0.0100 | success_definition |
| 33 | pitch_world_y | 0.000, 0.000, 2.129 | 0.000, 0.000, 2.129 | 80.928, -0.009, -22.915 | 0.091 / 3.504 / 0.026 | 0.000, -0.005, -5.975 | -0.056 / -0.001 / -0.002 | -0.028, -0.003, -0.010 | -0.056 / 0.007 / -0.000 | body/top | 3.416, 5.834, 2.623 | -0.037, 0.001, -0.999 | -0.0310 | 14.996 | 0.032 | 0.0013 | success |
| 34 | pitch_world_y | 0.000, 0.000, 0.490 | 0.000, 0.000, 0.490 | 80.240, -0.009, -25.221 | 0.091 / 1.865 / 0.026 | -0.000, -0.001, -5.994 | -0.061 / 0.001 / -0.000 | -0.025, 0.001, -0.028 | -0.060 / 0.007 / 0.001 | body/top | 3.416, 5.841, 0.431 | -0.008, 0.001, -1.000 | -0.0379 | 14.996 | 0.030 | 0.0015 | success |
| 35 | pitch_world_y | 0.000, 0.000, -2.501 | 0.000, 0.000, -2.501 | 78.814, -0.009, -29.373 | 0.091 / -1.126 / 0.026 | -0.016, 0.005, -6.027 | -0.073 / 0.007 / 0.002 | -0.033, 0.006, -0.058 | -0.072 / 0.010 / 0.003 | body/top | 3.416, 5.855, 0.648 | 0.044, 0.001, -0.999 | -0.0342 | 14.997 | 0.028 | 0.0013 | success |
| 36 | pitch_world_y | 0.000, 0.000, -1.026 | 0.000, 0.000, -1.026 | 79.544, -0.009, -27.335 | 0.091 / 0.349 / 0.026 | -0.006, 0.002, -6.011 | -0.067 / 0.004 / 0.001 | -0.026, 0.003, -0.043 | -0.066 / 0.009 / 0.002 | body/top | 3.416, 5.843, 0.406 | 0.018, 0.001, -1.000 | -0.0388 | 14.997 | 0.029 | 0.0011 | success |
| 37 | pitch_world_y | 0.000, 0.000, 4.875 | 0.000, 0.000, 4.875 | 81.933, -0.009, -19.012 | 0.092 / 6.250 / 0.027 | -0.014, -0.014, -5.947 | -0.050 / -0.004 / -0.005 | -0.406, -0.033, -1.013 | -0.004 / -17.893 / 0.012 | body/top | 3.483, -5.860, 0.000 | 0.996, 0.000, -0.086 | -0.1829 | -1.012 | 18.009 | 0.0071 | success_definition |
| 38 | pitch_world_y | 0.000, 0.000, -1.063 | 0.000, 0.000, -1.063 | 79.527, -0.009, -27.386 | 0.091 / 0.312 / 0.026 | -0.006, 0.002, -6.012 | -0.067 / 0.004 / 0.001 | -0.026, 0.003, -0.044 | -0.066 / 0.009 / 0.002 | body/top | 3.416, 5.843, 0.405 | 0.019, 0.001, -1.000 | -0.0387 | 14.997 | 0.029 | 0.0012 | success |
| 39 | pitch_world_y | 0.000, 0.000, 1.332 | 0.000, 0.000, 1.332 | 80.601, -0.009, -24.039 | 0.091 / 2.707 / 0.026 | 0.001, -0.003, -5.985 | -0.059 / -0.000 / -0.001 | -0.026, -0.001, -0.019 | -0.058 / 0.007 / 0.001 | body/top | 3.416, 5.840, 0.445 | -0.023, 0.001, -1.000 | -0.0354 | 14.996 | 0.031 | 0.0013 | success |
| 40 | pitch_world_y | 0.000, 0.000, -4.098 | 0.000, 0.000, -4.098 | 77.965, -0.009, -31.558 | 0.091 / -2.723 / 0.026 | -0.033, 0.007, -6.042 | -0.081 / 0.010 / 0.003 | -0.047, 0.008, -0.073 | -0.080 / 0.013 / 0.004 | body/top | 3.416, 5.842, 1.363 | 0.072, 0.001, -0.997 | -0.0220 | 14.997 | 0.030 | 0.0013 | success |
| 41 | pitch_world_y | 0.000, 0.000, 2.566 | 0.000, 0.000, 2.566 | 81.100, -0.009, -22.297 | 0.091 / 3.941 / 0.027 | -0.001, -0.007, -5.970 | -0.055 / -0.002 / -0.002 | -0.031, -0.004, -0.006 | -0.055 / 0.006 / -0.000 | latch/bottom | -4.784, -3.051, -0.001 | 0.045, 0.000, 0.999 | -0.0281 | 14.996 | 0.033 | 0.0017 | success |
| 42 | pitch_world_y | 0.000, 0.000, -4.158 | 0.000, 0.000, -4.158 | 77.932, -0.009, -31.640 | 0.091 / -2.783 / 0.026 | -0.033, 0.007, -6.043 | -0.082 / 0.010 / 0.003 | -0.047, 0.008, -0.073 | -0.081 / 0.013 / 0.004 | body/top | 3.416, 5.842, 1.362 | 0.073, 0.001, -0.997 | -0.0215 | 14.998 | 0.030 | 0.0014 | success |
| 43 | pitch_world_y | 0.000, 0.000, -4.211 | 0.000, 0.000, -4.211 | 77.903, -0.009, -31.712 | 0.091 / -2.836 / 0.026 | -0.034, 0.007, -6.043 | -0.082 / 0.010 / 0.003 | -0.048, 0.008, -0.074 | -0.081 / 0.013 / 0.004 | body/top | 3.416, 5.842, 1.361 | 0.074, 0.001, -0.997 | -0.0210 | 14.998 | 0.030 | 0.0013 | success |
| 44 | pitch_world_y | 0.000, 0.000, -2.682 | 0.000, 0.000, -2.682 | 78.721, -0.009, -29.622 | 0.091 / -1.307 / 0.026 | -0.017, 0.005, -6.028 | -0.074 / 0.007 / 0.002 | -0.034, 0.006, -0.060 | -0.073 / 0.011 / 0.003 | body/top | 3.416, 5.855, 0.645 | 0.047, 0.001, -0.999 | -0.0332 | 14.997 | 0.029 | 0.0012 | success |
| 45 | pitch_world_y | 0.000, 0.000, 1.512 | 0.000, 0.000, 1.512 | 80.677, -0.009, -23.785 | 0.091 / 2.887 / 0.026 | 0.001, -0.004, -5.982 | -0.058 / -0.000 / -0.001 | -0.026, -0.002, -0.017 | -0.057 / 0.007 / 0.000 | body/top | 3.416, 5.840, 0.448 | -0.026, 0.001, -1.000 | -0.0345 | 14.996 | 0.031 | 0.0012 | success |
| 46 | pitch_world_y | 0.000, 0.000, 3.853 | 0.000, 0.000, 3.853 | 81.581, -0.009, -20.470 | 0.092 / 5.228 / 0.027 | -0.006, -0.010, -5.957 | -0.052 / -0.003 / -0.004 | -0.003, -0.008, -0.990 | -0.052 / -0.001 / -0.002 | body/top | 3.416, 5.831, 1.651 | -0.067, 0.001, -0.998 | -0.0159 | 1.968 | 0.378 | 0.1254 | penetration_0.124_mm |
| 47 | pitch_world_y | 0.000, 0.000, -3.701 | 0.000, 0.000, -3.701 | 78.182, -0.009, -31.017 | 0.091 / -2.326 / 0.026 | -0.028, 0.007, -6.038 | -0.079 / 0.009 / 0.003 | -0.042, 0.007, -0.069 | -0.078 / 0.012 / 0.004 | body/top | 3.416, 5.842, 1.369 | 0.065, 0.001, -0.998 | -0.0259 | 14.997 | 0.029 | 0.0013 | success |
| 48 | pitch_world_y | 0.000, 0.000, 4.993 | 0.000, 0.000, 4.993 | 81.972, -0.009, -18.843 | 0.092 / 6.368 / 0.027 | -0.015, -0.014, -5.946 | -0.050 / -0.004 / -0.005 | -0.401, -0.033, -1.009 | -0.002 / -17.820 / 0.014 | body/top | 3.480, -5.860, -0.000 | 0.996, 0.000, -0.088 | -0.1793 | -1.008 | 17.935 | 0.0073 | success_definition |

Rpy columns are roll / pitch / yaw, degrees. Settle and start rpy use the same order.

## 4. Comparison with the zero-rotation control

**MEASUREMENT.** Trial 0 seated. Aligned start tip was `[-0.002, 0.000, -6.000]` mm. Start roll was −0.063 deg. Last pre-face tip was `[-0.025, 0.002, -0.033]` mm. First loaded contact was body / top at port `[3.416, 5.842, 0.423]` mm, normal `[0.000, 0.001, −1.000]`. Final depth was 14.996 mm. Maximum tilt was 0.029 deg. Maximum overlap was 0.0013 mm.

**MEASUREMENT.** Roll-only trials kept the aligned start tip at the control value, `[-0.002, 0.000, -6.000]` mm. Start pitch and yaw stayed at the control values, 0.002 deg and 0.000 deg. Start roll tracked the commanded jack roll: −1.571 deg command gave start roll −1.634 deg, and +1.622 deg command gave start roll +1.559 deg.

| roll deg | result | final depth mm | max tilt deg | max overlap mm | first contact |
|----------|--------|----------------|--------------|----------------|---------------|
| −1.571 | fail, face stall | −1.214 | 21.575 | 0.0095 | body / ledge right |
| −1.560 | fail, face stall | −1.215 | 21.574 | 0.0094 | body / ledge right |
| −1.510 | fail, face stall | −1.188 | 21.202 | 0.0091 | body / ledge right |
| −1.386 | success | 14.607 | 0.421 | 0.0579 | body / ledge right |
| −1.346 | success | 14.632 | 0.423 | 0.0567 | body / ledge right |
| −0.929 to +0.508 | success, 5 trials | 14.995 to 14.996 | 0.031 to 0.168 | 0.0013 to 0.0113 | body / top |
| +1.040 | fail, penetration 0.270 mm | 0.137 | 2.351 | 0.3024 | body / top |
| +1.398 | fail, penetration 0.139 mm | 0.071 | 1.214 | 0.1576 | body / ledge left |
| +1.409 | fail, penetration 0.139 mm | 0.071 | 1.212 | 0.1576 | body / ledge left |
| +1.594 to +1.622 | fail, face stall, 3 trials | −1.412 to −1.302 | 23.424 to 25.516 | 0.0207 to 0.0528 | body / ledge left |

**MEASUREMENT.** On the successful negative-roll trials at −1.386 deg and −1.346 deg, final depth was 14.607 mm and 14.632 mm, inside the ADR 0005 depth band, and maximum overlap stayed below 0.1 mm. Those two seats are less centred in depth and overlap than the zero control.

**MEASUREMENT.** Yaw-only trials changed the aligned start. At yaw −4.981 deg the start tip was `[-0.076, 0.079, -6.008]` mm and start roll was +11.948 deg. At yaw +4.020 deg the start tip was `[0.037, -0.069, -5.994]` mm and start roll was −9.399 deg. Start pitch and yaw stayed below 0.04 deg. Across the 16 yaw trials, aligned start roll divided by commanded yaw was −2.338 to −2.500. After settle, before align, plug yaw in the port frame was close to the jack yaw, and settle roll stayed near the control roll of 0.091 deg. The large start roll appeared after the align step.

**MEASUREMENT.** The only yaw success was +0.544 deg. Final depth was 14.615 mm, maximum tilt 0.416 deg, maximum overlap 0.0528 mm, start roll −1.360 deg. Yaw +0.599 deg entered to 0.058 mm and aborted at penetration 0.119 mm. Every other tested yaw, from −4.981 deg to −1.887 deg and from +1.657 deg to +4.020 deg, failed.

**MEASUREMENT.** Pitch-only trials kept start roll near the control, −0.050 to −0.082 deg. Settle pitch tracked the jack pitch: −4.211 deg command gave settle pitch −2.836 deg, and +4.993 deg command gave settle pitch +6.368 deg. After align, start pitch returned to within 0.010 deg of zero.

**MEASUREMENT.** Every tested negative pitch seated, including −4.211 deg. Positive pitch seated through +2.566 deg. Pitch +3.853 deg entered to 1.968 mm and aborted at penetration 0.124 mm. Pitch +4.875 deg and +4.993 deg stalled at the face, with maximum tilt 18.009 deg and 17.935 deg.

**INTERPRETATION.** Relative to the zero control, this sample shows three different sensitivities. Small roll can still seat. Yaw above about 0.6 deg failed on every tested set-1 value. Negative pitch seated across the tested set-1 range. Positive pitch failed only at the three largest tested values.

## 5. Failure classification

**MEASUREMENT.** The 27 failed trials fall into three recorded classes.

| class | count | trials | measured pattern |
|-------|-------|--------|------------------|
| face stall, `success_definition` | 20 | roll −1.571, −1.560, −1.510, +1.594, +1.619, +1.622; yaw −4.981, −4.943, −3.964, −3.575, −3.380, −3.110, −1.887, +1.657, +2.091, +2.367, +3.051, +3.172; pitch +4.875, +4.993 | 80 steps, final depth about −1.0 to −1.4 mm, maximum tilt 14.956 to 25.516 deg, overlap below 0.053 mm |
| penetration abort | 5 | roll +1.040, +1.398, +1.409; yaw +0.599; pitch +3.853 | entered the face, then cube overlap crossed 0.1 mm; abort cubes were `ledge_left` |
| supervisor `tip_step_1.00_gt_1.0` | 2 | yaw +3.715, +4.020 | already stalled near depth −1.07 to −1.09 mm; the supervisor then rejected a near-face tip step |

**MEASUREMENT.** On the roll face stalls, first loaded contact was a ledge corner. Negative roll contacted `ledge_right`. Positive roll contacted `ledge_left`. The contact normal was approximately world +X, the outward face direction. End pitch on those stalls was −21.056 to −25.513 deg.

**MEASUREMENT.** On the yaw face stalls, negative yaw first contacted `right`, and positive yaw first contacted `ledge_right`. Last pre-face nose clearance was −0.4501 to −1.2217 mm. End tilt was 15.781 to 18.008 deg. The large end rotation was pitch, while roll moved back toward zero from the aligned start roll.

**MEASUREMENT.** On the two large positive-pitch stalls, first loaded contact was body / top at the face, normal approximately `[0.996, 0.000, -0.087]`. Last pre-face tip up was about −0.40 mm. End pitch was about −17.8 deg. Start roll stayed near −0.050 deg.

**MEASUREMENT.** The five penetration aborts ended on `jack/ledge_left`. Roll +1.040 deg reached maximum overlap 0.3024 mm. The other four aborts reached 0.1214 to 0.1576 mm.

**INTERPRETATION.** The face-stall class matches the earlier translation failures: the tip stops outside the jack, tilt grows, and ADR 0005 is not met. The penetration class matches the earlier lip-overlap aborts. The two tip-step rejects are supervisor outcomes after a yaw stall. They are insertion failures.

**HYPOTHESIS.** Yaw failures are consistent with a roll that the 5-DOF align step leaves in the port frame. That roll grows with yaw magnitude, and the failed yaw trials also show nose corners outside the opening before entry. This run does not isolate whether the roll, the residual start offset, or both cause the stall.

**HYPOTHESIS.** The roll asymmetry, with positive roll failing at +1.040 deg while negative roll still seated at −1.386 deg, may come from the latch or the ledge geometry. This run records the contact sides. It does not prove the geometric cause.

## 6. Limitations and unresolved questions

Simulation only. One controller, teacher v8, with oracle true-port aiming. One diagnostic list built from the frozen set-1 rotation components. Axes were tested separately. Translation and grasp stayed zero. The sharp-box jack, contact offset, and rest offset were unchanged.

The 22 / 49 count is a diagnostic tally on this list. It is not a Phase 7 set-1 score, not a robustness claim, and not a sim-to-real claim.

Nose clearance was negative on the successful zero control. Clearance is a geometric measurement from USD corners. It is not the PhysX contact condition and not the supervisor overlap.

First-contact location and normal are the first loaded point of the first loaded step. Other points on that step are stored in the trial JSON.

Unresolved:

- Why align after a yawed jack leaves a start roll of about −2.4 times the yaw, while start pitch and yaw stay small.
- Why positive jack roll fails at smaller magnitude than negative jack roll.
- Why negative pitch seated through −4.211 deg while positive pitch failed at +3.853 deg and above.
- Whether the only yaw success, +0.544 deg, sits in a narrow window between the control and the +0.599 deg abort.
- Whether combined set-1 rotations fail by the same contact classes measured here.
- Whether a perception-in-the-loop controller would see the same rotation failures. That comparison was not part of this diagnostic.

`PROJECT_STATUS.md` and `ENGINEERING_LOG.md` stay unchanged until this diagnostic is reviewed.

## 7. Conclusions

**CONCLUSION.** The fixture applied each commanded single-axis rotation. After reset, recovered jack rotation matched the command, and the port origin stayed on the face.

**CONCLUSION.** On this isolated sample, teacher v8 seated the zero control, 7 of 16 roll-only trials, 1 of 16 yaw-only trials, and 13 of 16 pitch-only trials.

**CONCLUSION.** Yaw was the most sensitive axis in this set. After align, yaw left a large plug roll and a small start offset. Most yaw trials then stalled at the face with a nose corner outside the opening.

**CONCLUSION.** Roll and pitch were asymmetric on the tested set-1 values. Negative pitch seated across the tested range. Large positive pitch, and roll magnitudes near the set-1 extremes, produced face stalls or penetration aborts.

**CONCLUSION.** These measurements describe teacher v8 on isolated set-1 rotation values. They do not establish robustness, and they do not score the combined set-1 randomization.

