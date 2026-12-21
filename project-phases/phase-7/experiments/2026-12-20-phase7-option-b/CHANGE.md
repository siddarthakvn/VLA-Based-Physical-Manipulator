# Phase 7 option B: proposed controller change

**Status:** written before any new insertion run.  
**Date:** 2026-12-20

## Problem

**MEASUREMENT.** Set-1 N1 is **0 / 16**. Set-1 teacher v8 is **0 / 16**. Combined rotation alone and grasp alone each failed **0 / 16**.

**MEASUREMENT.** Position-plus-approach IK leaves a fixed plug-roll error on those poses. Restart search does not remove it.

## Proposed change

**DEFINITION.** Add a new controller, separate from teacher v8. The new controller aims the plug frame. It may trade approach error for plug-roll error. Every command still passes the existing safety supervisor. Scoring stays ADR 0005.

Teacher v8 remains unchanged and remains the comparison controller.

## First test

Write the diagnostic trial list before the run. Use the frozen set-1 rotation values and the frozen set-1 grasp values, one group at a time. Keep jack translation at zero for that first diagnostic.

Do not rescore set-1, and do not run N1, until that diagnostic has a measured report.

## Not allowed

- Weakening ADR 0005
- Raising the 0.1 mm penetration budget
- Dropping failed trials
- Editing the frozen set-1 list
- Adding `joint_6`
- Claiming **16 / 16** before a real run measures it
