# Phase 7 rotation-only diagnostic

**Date:** 2026-12-20  
**Status:** definition written before the run.

## Research question

How does each jack rotation axis supported by the Phase 7 fixture, applied alone, affect teacher v8 insertion success, contact, and plug alignment?

## Design

**FACT.** The fixture transform supports three jack rotations: port roll, world-z yaw, and world-y pitch. Set 1 draws those three components. This diagnostic uses the 16 frozen set-1 values of each component, one axis at a time.

**DEFINITION.** Jack translation stays zero. Grasp shift and grasp rotation stay zero. Teacher v8, the safety supervisor, physics, and collision geometry stay unchanged.

**DEFINITION.** Trial 0 is the zero-rotation control. Trials 1–16 apply only the set-1 port-roll values. Trials 17–32 apply only the set-1 yaw values. Trials 33–48 apply only the set-1 pitch values.

Config: `robot/reports/data/phase7_rotation_only_config.json`.

Runner: `simulation/isaac/eval_phase7_rotation_only.py`.

Command:

```bash
~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_rotation_only.py \
  simulation/isaac/output/rj45_arm.urdf robot/reports/data/phase7_rotation_only_config.json
```

This is a diagnostic sample. It is not a Phase 7 set-1 score and not a robustness claim.

## Results

**MEASUREMENT.** 49 trials completed. Diagnostic successes: 22 / 49. Zero control seated. Roll only **7 / 16**. Yaw only **1 / 16**. Pitch only **13 / 16**. Report: `REPORT.md`.

This is a diagnostic tally. It is not a Phase 7 set-1 score and not a robustness claim.
