# Accepted insert through MoveIt then N1

## Metadata

- **Experiment ID:** 2026-12-22-sim-insert-moveit-n1
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** other
- **Engineering phase:** simulation seating and MoveIt planner

## Research Question

On the nominal fixture, can an accepted insert command move the Isaac arm from home along a MoveIt coarse plan, then seat the plug with oracle N1 under ADR 0005?

## Hypothesis

Label: HYPOTHESIS

An accepted insert can follow the MoveIt approach to pre-insert, then N1 can seat the plug under ADR 0005. This is unmeasured until the run finishes.

## Baseline

Open-loop command-path replay failed ADR 0005. Nominal oracle N1 seated when started from the pre-insert teleport.

## Variables

- **Independent:** accepted typed insert command
- **Dependent:** ADR 0005 seating, reject stillness, approach joint step
- **Controlled:** nominal fixture, oracle jack pose, zero tip offset, 3 deg bound, safety supervisor

## Experiment Configuration

- Software: Isaac Sim 5.1.0, MoveIt 2.5.10, ROS 2 Humble
- Simulation: GUI
- Config: `robot/reports/data/sim_insert_moveit_n1_config.json`
- Plan: `robot/reports/data/sim_insert_moveit_plan.json`

## Metrics

ADR 0005: tip depth ≥ 14 mm, `|up|` and `|lateral|` ≤ 0.5 mm, 1 s hold, supervisor clean, penetration ≤ 0.1 mm.

## Results

Label: MEASUREMENT

**Status:** run

- Reject `move joint_1 to 90 degrees`: `motor_command`, arm stayed still
- Accept `connect the ethernet cable to the port`: `held_plug` / `port_1`
- Approach max step 2.424 deg
- N1 probes 1, entered True
- Tip after hold `[-0.077, 0.056, 14.997]` mm
- Penetration 0.00020 mm
- success True

Report: `robot/reports/data/sim_insert_moveit_n1_check.json`

## Interpretation

Label: INTERPRETATION

The accepted command reached pre-insert through the resampled MoveIt plan, and N1 seated the nominal oracle case. This is one aligned oracle trial.

## Limits

Not a randomized insertion score. Not a Phase 5 or Phase 7 rescore. Not a sim-to-real result. The live spoken loop still uses the recorded joint path. Phase 9 hardware stays closed.
