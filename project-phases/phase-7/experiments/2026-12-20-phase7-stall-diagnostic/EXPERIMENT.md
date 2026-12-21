# Phase 7 stop-on-stall diagnostic

**Date:** 2026-12-20  
**Status:** run complete. Measured results are in `REPORT.md`.

## Research question

Can a stall detector that compares commanded tool progress with actual tool progress stop further commanded motion before the plug accumulates the rotation or penetration measured on previously failed insertion attempts?

## Hypothesis

**HYPOTHESIS.** On the previously failed poses, teacher v8 continues to command insertion after actual tool progress has stopped. A persisted commanded-versus-actual stall, followed by a stop and hold, will leave smaller end tilt and smaller peak overlap than the uninterrupted teacher on the same starting pose.

## Stall rule

**DEFINITION.** Written before the run. A step is a stall candidate only when all of the following are true:

1. The teacher action is an insertion command, with depth component greater than 0.5.
2. Commanded tool depth progress is at least 0.5 mm. Commanded depth progress is the goal depth minus the true tip depth immediately before the command.
3. Actual tool depth progress is below 0.2 mm.
4. Actual tool displacement is below 0.2 mm. Displacement is the Euclidean change of the true tip in the port frame.

**DEFINITION.** Persistence window: 3 consecutive stall-candidate steps.

**COMPUTED.** The same rule was applied to the existing axis-isolation and translation-sweep traces before this run. Record: `robot/reports/data/phase7_stall_threshold_prior_traces.json`. On those traces, successful trials had a maximum low-progress insertion streak of 2, failed trials had a minimum streak of 6, the 3-step rule fired on none of the successes, and it fired on every failure. That calculation selects the window. It is not a result of the stop-on-stall run.

## Comparison

Each frozen pose is run twice, with the same jack shift, zero jack rotation, zero grasp offset, teacher v8, supervisor, and physics:

- `teacher_v8`: original teacher behaviour. The detector is logged and does not change commands.
- `stop_on_stall`: the same teacher, plus the stall stop.

A stall stop is not counted as a successful insertion. There is no retry.

## Poses

Success controls: zero shift, and Y = +1.657 mm.  
Failed poses: the seven failed Y-only shifts, and the four 100% translation vectors.

Config: `robot/reports/data/phase7_stall_diagnostic_config.json`.

## Results

**MEASUREMENT.** 26 trials completed. Insertion successes: 4, the two controls under both modes. Stall stops: 11, one for each previously failed pose. Report: `REPORT.md`.
