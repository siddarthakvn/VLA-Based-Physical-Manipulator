# Intermediate findings after Phase 8

**Status:** Intermediate. Published on the user's go, 2026-12-22. The seating and MoveIt gate stays open.  
**Scope:** Simulation only. Isaac Sim 5.1.0. ROS 2 Humble.  
**Contracts:** ADR 0010 and ADR 0011.  
**Success definition:** ADR 0005, unchanged. Penetration budget 0.1 mm, unchanged.

Labels: FACT / MEASUREMENT / INTERPRETATION / CONCLUSION.

A command-path motion, a MoveIt plan, and a spoken accept are not insertion success unless ADR 0005 is measured. Oracle seating and perception seating stay separate. No sim-to-real claim. Phase 9 hardware stays closed.

## What this slice covers

After Phase 8 closed, two simulation slices ran before Phase 9:

1. Simulation-only command path. ADR 0010.
2. Simulation seating repair and MoveIt as the coarse planner. ADR 0011.

Language output stayed a task object or a rejection. It did not become PWM, servo ticks, or joint commands. The arm stayed 5 DoF. `joint_6` stayed unused.

## Recorded measurements

| Check | Result | Label |
|-------|--------|-------|
| Typed visual command check | **8 / 8** | MEASUREMENT |
| Command-path replay seating | Failed ADR 0005. Tip depth -0.289 mm | MEASUREMENT |
| Gravity-biased stream seating | Failed ADR 0005. Tip depth -0.272 mm | MEASUREMENT |
| Nominal oracle N1 | Seated. Tip after hold depth 14.997 mm | MEASUREMENT |
| MoveIt coarse plan | Succeeded. 8 waypoints. End error 0.513° | MEASUREMENT |
| Accepted insert, MoveIt then oracle N1 | Seated. Penetration 0.00020 mm | MEASUREMENT |
| Live spoken seating session | 3 seated, 1 reject | MEASUREMENT |
| Perception-aimed nominal seating | Failed ADR 0005. Penetration abort 0.182 mm | MEASUREMENT |
| Near-face diagnosis | Perception tip outside 0.114 mm clearance | MEASUREMENT |
| Perception near-face repair then N1 | Failed ADR 0005. 856 probes, `entered` False | MEASUREMENT |

### Command path

**MEASUREMENT.** The Isaac Sim window check of the frozen typed list matched **8 / 8**. Accepted insert lines moved the arm. Rejected lines left it still. Report: `robot/reports/data/sim_command_check.json`. Not an insertion score.

**MEASUREMENT.** The first live spoken loop, still on the recorded joint path, processed 13 utterances. Six were accepted and seven were rejected. That session is recorded in `ENGINEERING_LOG.md`. It has no separate session JSON. Not an insertion score.

### Seating

**MEASUREMENT.** Command-path replay left the tip at `[-3.939, 0.103, -0.289]` mm. Gravity-biased streaming left the tip at `[-4.544, 0.046, -0.272]` mm. Both failed ADR 0005. Report: `robot/reports/data/sim_seating_check.json`.

**MEASUREMENT.** Nominal oracle N1 seated. Tip after hold `[-0.077, 0.056, 14.997]` mm. Penetration 0.00024 mm. Report: `robot/reports/data/sim_seating_n1_check.json`.

### MoveIt

**FACT.** The user approved `robot/reports/MOVEIT_HUMBLE_COMPATIBILITY.md` and installed the approved nine-package list. MoveIt 2.5.10. Meta packages `ros-humble-moveit` and `ros-humble-ros2-controllers` were not installed. No hardware interface. Record: `robot/reports/data/moveit_install.json`.

**MEASUREMENT.** The 5 DoF plan from home to pre-insert succeeded. 8 waypoints. End error 0.513°. Max waypoint step 11.692°. Report: `robot/reports/data/moveit_coarse_plan_check.json`. Plan only.

**MEASUREMENT.** An accepted insert followed that plan under the 3° bound, max executed step 2.424°, then oracle N1 seated. Tip after hold `[-0.077, 0.056, 14.997]` mm. Penetration 0.00020 mm. Report: `robot/reports/data/sim_insert_moveit_n1_check.json`. Nominal oracle case.

**MEASUREMENT.** The later live spoken seating session processed 4 utterances. Three accepted repeats of `Connect the Ethernet cable to the port.` seated. `Insert the plate into the jack.` was rejected as `cable_unspecified` and the arm stayed still. Report: `robot/reports/data/live_sim_insert_session.json`. The live loop stays on this oracle seating path.

### Perception seating

**MEASUREMENT.** M1 and P1b were valid. Perception-aimed N1 searched 65 probes, then the supervisor aborted at penetration 0.182 mm. Tip `[-0.315, 0.073, 0.024]` mm. Report: `robot/reports/data/sim_insert_moveit_n1_perception_check.json`.

**MEASUREMENT.** The near-face diagnosis stopped before N1. Oracle near tip `[-0.003, -0.012, -1.009]` mm. Perception near tip `[-0.185, 0.153, -0.424]` mm. Perception lateral 0.153 mm is outside the 0.114 mm clearance. The controller estimated that near tip at `[-0.111, 0.041, -1.223]` mm. Report: `robot/reports/data/perception_seating_diag.json`. Not an insertion score.

**MEASUREMENT.** The repair commanded stand-off -1.80 mm. True near tip `[-0.358, 0.044, -1.540]` mm. Lateral 0.044 mm is inside clearance. Up 0.358 mm is outside clearance. N1 searched 856 probes and did not enter. Tip after hold `[1.262, 0.012, -5.726]` mm. ADR 0005 failed. Report: `robot/reports/data/sim_insert_moveit_n1_perception_repair_check.json`.

## Interpretation

**INTERPRETATION.** Oracle aiming can seat this nominal simulated plug after the MoveIt approach. Camera aiming on the same path has not seated. The unrepaired miss was already present at the near-face pose. The repair improved lateral aim and stand-off, and the remaining up error stayed outside jack clearance. N1 then exhausted the probe budget without accepting an entry.

## Limits

**FACT.** Recorded Phase 5, Phase 6, Phase 6-clone, Phase 7, Phase 8, and typed visual-check scores stay unchanged. Phase 5 perception baseline remains **1 / 8**. Phase 7 set-1 remains **0 / 16**.

**FACT.** These are nominal simulation trials. They are not a randomized insertion score and not a hardware result.

**FACT.** The seating and MoveIt gate stays open. Closing it, and opening Phase 9, wait for a later user go. Phase 9 also needs the physical arm.

## Conclusion

The intermediate simulation work after Phase 8 produced written measurements. Oracle seating on the nominal fixture succeeded. Perception-aimed seating failed, including the near-face repair. MoveIt planned the coarse approach. The live spoken loop can seat the oracle case. Camera-aimed insertion is not demonstrated. Hardware deployment stays closed.
