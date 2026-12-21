# Phase 7 translation failure investigation

**Date:** 2026-12-20  
**Config:** `robot/reports/data/phase7_translation_sweep_config.json`  
**Result JSON:** `robot/reports/data/phase7_translation_sweep.json`  
**Traces:** `experiments/2026-12-20-phase7-translation-sweep/traces/`  
**Scope:** teacher v8 unchanged. Supervisor unchanged. No RL training. No rotation-only run.

Labels: FACT / MEASUREMENT / INTERPRETATION / HYPOTHESIS / CONCLUSION.

## Configuration and seed

- No new random draw. Scales 0, 0.25, 0.50, 0.75, and 1.00 of frozen set-1 ids 0–3 jack translations.
- Rotation and grasp held at zero.
- ADR 0005, 0.1 mm penetration budget, cube-frame overlap, same Phase 7 oracle runner path.
- 20 trials: 4 directions × 5 scales. The four 0% trials are repeats of the nominal pose.

Frozen 100% vectors, mm:

| source | jack shift mm |
|--------|----------------|
| 0 | -2.723, -2.555, 4.9 |
| 1 | -0.343, 3.314, 1.17 |
| 2 | -2.035, -5.984, -2.334 |
| 3 | -0.339, -2.731, 3.391 |

## Trial results

**MEASUREMENT.** Sweep **10 / 20**. All four 0% repeats succeeded. All four 100% repeats failed, matching the earlier translation-only **0 / 4**.

| id | source | scale | applied shift mm | start tip mm | start tilt | steps | final depth mm | max tilt | max pen mm | result |
|----|--------|-------|------------------|--------------|------------|-------|----------------|----------|------------|--------|
| 0 | 0 | 0.00 | 0, 0, 0 | -0.002, 0.000, -6.000 | 0.002° | 21 | 14.996 | 0.043° | 0.001 | success |
| 1 | 0 | 0.25 | -0.681, -0.639, 1.225 | -0.028, 0.003, -6.004 | 0.008° | 21 | 14.996 | 0.047° | 0.002 | success |
| 2 | 0 | 0.50 | -1.362, -1.278, 2.450 | -0.054, 0.005, -6.007 | 0.014° | 21 | 14.996 | 0.155° | 0.014 | success |
| 3 | 0 | 0.75 | -2.042, -1.916, 3.675 | -0.081, 0.008, -6.010 | 0.020° | 16 | 0.060 | 1.222° | 0.139 | `penetration_0.120_mm` |
| 4 | 0 | 1.00 | -2.723, -2.555, 4.900 | -0.108, 0.010, -6.013 | 0.026° | 16 | 0.055 | 1.158° | 0.132 | `penetration_0.113_mm` |
| 5 | 1 | 0.00 | 0, 0, 0 | -0.002, 0.000, -6.000 | 0.002° | 21 | 14.996 | 0.043° | 0.001 | success |
| 6 | 1 | 0.25 | -0.086, 0.829, 0.293 | -0.004, 0.000, -6.003 | 0.003° | 21 | 14.996 | 0.062° | 0.002 | success |
| 7 | 1 | 0.50 | -0.172, 1.657, 0.585 | -0.003, -0.005, -6.001 | 0.003° | 21 | 14.996 | 0.076° | 0.007 | success |
| 8 | 1 | 0.75 | -0.257, 2.486, 0.878 | -0.004, -0.007, -6.001 | 0.003° | 21 | 14.788 | 0.140° | 0.024 | success |
| 9 | 1 | 1.00 | -0.343, 3.314, 1.170 | -0.005, -0.010, -6.002 | 0.004° | 80 | -1.011 | 17.632° | 0.011 | `success_definition` |
| 10 | 2 | 0.00 | 0, 0, 0 | -0.002, 0.000, -6.000 | 0.002° | 21 | 14.996 | 0.043° | 0.001 | success |
| 11 | 2 | 0.25 | -0.509, -1.496, -0.584 | -0.024, 0.004, -5.997 | 0.007° | 15 | 1.955 | 0.486° | 0.134 | `penetration_0.132_mm` |
| 12 | 2 | 0.50 | -1.018, -2.992, -1.167 | -0.047, 0.008, -5.995 | 0.012° | 29 | 0.483 | 8.575° | 0.978 | `penetration_0.966_mm` |
| 13 | 2 | 0.75 | -1.526, -4.488, -1.751 | -0.071, 0.012, -5.993 | 0.016° | 80 | -1.045 | 19.197° | 0.006 | `success_definition` |
| 14 | 2 | 1.00 | -2.035, -5.984, -2.334 | -0.095, 0.016, -5.991 | 0.021° | 80 | -1.035 | 18.491° | 0.007 | `success_definition` |
| 15 | 3 | 0.00 | 0, 0, 0 | -0.002, 0.000, -6.000 | 0.002° | 21 | 14.996 | 0.043° | 0.001 | success |
| 16 | 3 | 0.25 | -0.085, -0.683, 0.848 | -0.007, -0.004, -6.008 | 0.004° | 21 | 14.996 | 0.047° | 0.001 | success |
| 17 | 3 | 0.50 | -0.170, -1.366, 1.696 | -0.012, 0.005, -6.007 | 0.005° | 15 | 1.958 | 0.455° | 0.115 | `penetration_0.113_mm` |
| 18 | 3 | 0.75 | -0.254, -2.048, 2.543 | -0.017, 0.008, -6.010 | 0.007° | 16 | 0.139 | 2.635° | 0.304 | `penetration_0.260_mm` |
| 19 | 3 | 1.00 | -0.339, -2.731, 3.391 | -0.022, 0.010, -6.014 | 0.009° | 15 | 0.098 | 2.011° | 0.230 | `penetration_0.179_mm` |

After reset and physics, every trial had port origin error 0.0 mm. Align starts stayed within 0.11 mm of the port axis, with start tilt under 0.03°.

Joint positions, per-step tip, tilt, overlap, and commanded joints are in the trace files.

## Translation magnitude versus success

![Success versus tested scale](plots/success_vs_scale.png)

Largest tested scale that succeeded, per source. Untested scales are not interpolated.

| source | largest tested success | first tested failure |
|--------|------------------------|----------------------|
| 0 | 0.50 | 0.75 |
| 1 | 0.75 | 1.00 |
| 2 | 0.00 | 0.25 |
| 3 | 0.25 | 0.50 |

## Trajectory and orientation

![Depth and tilt for the zero case and the four 100% cases](plots/depth_tilt_100pct.png)

**MEASUREMENT.** The 0% case advances about 1 mm depth per step and stays under 0.05° tilt. The four 100% cases reach the face and then stop gaining depth. Sources 1 and 2 then tilt past 17°. Sources 0 and 3 stay near 1–2° tilt and abort on penetration.

## Why the four 100% trials fail

### Initial pose, frames, and command direction

**FACT.** `teacher_action` reads the true tip in the port frame and, while aligned, commands `[0, 0, 1]`, which the runner scales by 1 mm along port depth.

```19:32:simulation/isaac/check_insert_teacher_v8.py
def teacher_action(tip, cfg, oneshot_used):
    up, lat, depth = [float(x) for x in tip]
    ...
        action = np.array([0.0, 0.0, 1.0], float)
    return np.clip(action, -1.0, 1.0), bool(oneshot)
```

**FACT.** The Phase 7 oracle path adds that port-frame delta to the true tip, converts the goal through FK, and solves IK with the true port axis.

**MEASUREMENT.** On the successful 0% trials, true depth increased by about 1 mm per step. The controller followed the port-frame insertion direction when the jack was unshifted.

**MEASUREMENT.** On the failed 100% trials, the first steps also advanced about 1 mm in port depth. The failure began at the face, after the align start was already centered.

### Trials 1 and 2 at 100%: 17–18° tilt

These are sweep ids 9 and 14.

**MEASUREMENT.** Both reached the face with tilt still near 0°. Tilt then rose: about 1.5° near depth -0.1 mm, about 5° near depth -0.3 mm, and above 17° by the end. Final tip depth stayed near -1.0 mm. Penetration stayed under 0.011 mm, so the supervisor did not abort.

**MEASUREMENT.** While the true tip stalled, the commanded joints kept changing. On id 9, measured `joint_3` ended at 11.59° while `q_des` `joint_3` was -19.61°. FK of the command no longer matched the true tip. The plug had rotated away from the port axis after face contact.

**INTERPRETATION.** The 17–18° tilt is a measured orientation change during a stalled face contact. It is not an initial pose error. The trace shows the tilt growing after the tip stopped advancing.

### Trials 0 and 3 at 100%: penetration aborts

These are sweep ids 4 and 19. The earlier translation-only trials 0 and 3 failed the same way.

**MEASUREMENT.** Id 4 reached depth 0.046 mm with tilt 0.992°, then overlap 0.113 mm between plug `body` and `/World/rj45_fixture/jack/top`. Id 19 reached depth 0.071 mm, then overlap 0.179 mm between plug `body` and `jack/ledge_left`.

**MEASUREMENT.** The overlap grew over the last steps while tip depth stayed near the face. The successful 0% seat ended with latch-to-`jack/bottom` overlap of only 0.001 mm.

**INTERPRETATION.** These aborts match the written cube-frame overlap check. The plug body overlapped a jack cube by more than 0.1 mm. That is a geometric collision measurement in the same model the supervisor uses. This run did not record a separate PhysX contact-force stream. The overlap identity is the contact evidence recorded here.

## Failure classification

| Class | Trials | What happened |
|-------|--------|----------------|
| Seat | all 0% and the successful partial scales | depth reached about 15 mm, tilt under 0.16° |
| Early entry abort | id 11 scale 0.25 source 2; id 17 scale 0.50 source 3 | entered about 2 mm, then body overlap abort |
| Face penetration abort | source 0 at 0.75 and 1.00; source 3 at 0.75 and 1.00 | depth stalled near 0 mm, body overlap above 0.1 mm |
| Face stall with large tilt | source 1 at 1.00; source 2 at 0.75 and 1.00; source 2 at 0.50 also tilted to 8.6° before a later penetration abort | depth stalled near -1 mm, tilt rose above 8° |

## Tolerance boundary, tested points only

- Source 2 failed first, at scale 0.25. Its frozen vector has the largest lateral component, `|y| = 5.984` mm.
- Source 1 has `|y| = 3.314` mm and still succeeded at scale 0.75, where `|y| = 2.486` mm, then failed at 1.00.
- Source 3 failed at scale 0.50. Source 0 failed at scale 0.75.
- Failure is not a single lateral, vertical, or depth threshold across these four vectors. Source 2 fails earliest, and it also has the largest `|y|`. That association is MEASUREMENT on these tested points, not a proven single-axis cause.
- Contact at the face is followed, on the large-tilt failures, by the plug rotating away from the port axis.

## Recommended corrective action

Do not change teacher v8 or the supervisor yet. Do not start rotation-only until this report is reviewed.

After review, the next diagnostic should stay translation-only and split the frozen vectors into one axis at a time, still using the frozen components and writing the list first. That would test whether the early source-2 failure follows the lateral shift, the depth shift, or the combination.

Do not raise the 0.1 mm budget to convert these aborts into successes.

## Limitations

Simulation only. Four frozen directions. Five tested scales. No PhysX contact-force log. No interpolated tolerance. Not a robustness claim. No sim-to-real claim.
