# MoveIt coarse-approach plan

## Metadata

- **Experiment ID:** 2026-12-22-moveit-coarse-plan
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** other
- **Engineering phase:** simulation seating and MoveIt planner

## Research Question

Can the installed Humble MoveIt stack plan a joint-space coarse approach from home to the recorded pre-insert joints on the 5 DoF arm?

## Hypothesis

Label: HYPOTHESIS

OMPL RRTConnect returns a trajectory for group `arm` from home zeros to the recorded pre-insert joint target. This is unmeasured until the run finishes.

## Baseline

Recorded pre-insert joints from `robot/reports/data/rj45_fixture_design.json` `chosen.path_q_deg[0]`: `[-0.025, 15.873, 26.304, 0.081, -42.177]` deg.

## Variables

- **Independent:** MoveIt joint-space plan request
- **Dependent:** plan success, waypoint count, end-joint error, max waypoint step
- **Controlled:** home start, grasp gripper angle, OMPL pipeline, no Isaac GUI, no hardware

## Experiment Configuration

- Software versions: MoveIt 2.5.10, ROS 2 Humble, system Python 3.10.12
- Simulation or real: plan only, no Isaac GUI, no hardware
- Config files: `robot/reports/data/moveit_coarse_plan_config.json`
- Command: `python3 scripts/check_moveit_coarse_plan.py`

## Metrics

Plan success, joint names, waypoint count, end error in degrees, max waypoint step in degrees. A plan is not an ADR 0005 seating score.

## Results

Label: MEASUREMENT

**Status:** run

- success True
- error code 1
- joints `joint_1` … `joint_5`
- 8 waypoints
- planning time 0.288 s
- end joints `[0.338, 16.101, 26.817, -0.427, -41.846]` deg
- end error 0.513 deg
- max waypoint step 11.692 deg
- no `joint_6`

Report: `robot/reports/data/moveit_coarse_plan_check.json`

## Interpretation

Label: INTERPRETATION

MoveIt planned the coarse approach. The goal tolerance was 0.01 rad, about 0.573 deg, and the measured end error is inside that tolerance. The raw waypoints are coarser than the 3 deg Isaac step bound. Execution still needs interpolation and the safety supervisor.

## Limits

This plan is not seating success, not a Phase 5 or Phase 7 rescore, and not a sim-to-real result. Insertion after pre-insert stays on the N1 seating path. Phase 9 hardware stays closed.
