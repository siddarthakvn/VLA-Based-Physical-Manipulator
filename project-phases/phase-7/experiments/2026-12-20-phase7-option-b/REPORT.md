# Phase 7 option B: plug-alignment reachability

**Date:** 2026-12-20  
**Scope:** offline inverse kinematics. No Isaac Sim insertion run. Teacher v8, ADR 0005, the frozen set-1 list, and historical scores were left unchanged. `joint_6` was not added.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / HYPOTHESIS / CONCLUSION.

Records:
- Definition: `experiments/2026-12-20-phase7-option-b/EXPERIMENT.md`
- Position-plus-approach probe: `experiments/2026-12-20-phase7-option-b/reachability.json`
- Roll-compromise probe, written after the first probe: `experiments/2026-12-20-phase7-option-b/roll_compromise.json`

This is not a set-1 score and not a robustness claim. Phase 7 is not complete. No **16 / 16** result exists.

## 1. Why this measurement came first

**FACT.** The arm has five revolute joints. The current insertion aim commands tool0 position and the port approach axis. Roll about that axis is whatever the solver returns.

**MEASUREMENT.** Factor isolation already showed teacher v8 seated combined set-1 rotation **0 / 16** and grasp **0 / 16**. Combined-rotation start roll was 1.420° to 14.434°. Grasp-only starts kept the true tip near the opening and left the plug rotated.

**HYPOTHESIS.** If another inverse-kinematics solution can keep the tip on the align pose and also match plug roll, a later controller change can be tested. If roll stays fixed, restart search cannot create that alignment.

## 2. Position-plus-approach probe

**DEFINITION.** Align depth −6 mm. Current aim: tool tip and port approach, same construction as the insertion runner. Plug-frame search: 41 starts, keep the solution with the smallest plug-roll error. Probe bounds, ASSUMPTION and not ADR 0005: tip 0.2 mm, approach 0.5°, roll 1.0°.

**MEASUREMENT.** Current aim solved every probed pose. On the zero pose, plug-roll error was 0.059°.

**MEASUREMENT.** On the 16 combined-rotation poses, current-aim plug-roll error was 1.405° to 14.394°. Those magnitudes match the Isaac start rolls from the factor-isolation run.

**MEASUREMENT.** Plug-frame search did not recover roll on any combined-rotation pose. Reachable under the probe bounds: **0 / 16**. Across restarts, roll error on each rotation pose varied by less than 0.005°.

**MEASUREMENT.** On the 16 grasp poses, current aim left plug-roll error up to 4.907°. Plug-frame search met the probe bounds on **2 / 16** grasp poses, sources 4 and 7. Restart roll spread stayed below 0.005°.

**CONCLUSION.** Once tip position and approach are constrained, plug roll is fixed on this arm. Trying more inverse-kinematics restarts does not create a roll-aligned solution.

## 3. Roll-compromise probe

**DEFINITION.** This second probe was written after the first result. It allows tip, approach, and roll to share the five joints. Probe bounds, ASSUMPTION and not ADR 0005: tip error ≤ 0.5 mm and plug-roll error ≤ 1.0°.

**MEASUREMENT.** Zero pose: tip error 0.003 mm, roll error 0.009°.

**MEASUREMENT.** Combined rotation: **6 / 16** met the probe bounds. Roll error ranged to 1.569°. Tip error ranged to 0.601 mm. Approach error ranged to 4.252°.

**MEASUREMENT.** Grasp: **13 / 16** met the probe bounds. The misses were sources 3, 5, and 11.

**INTERPRETATION.** A compromise pose can reduce roll on some set-1 values by giving up approach alignment. That trade is a kinematic measurement. It is not an insertion result. An approach error of several degrees may still jam the plug.

**CONCLUSION.** The 5-DOF arm cannot hold the align tip, the port approach, and the port roll together on the frozen set-1 rotations. A later controller change has to be tested in simulation. It cannot be assumed to produce **16 / 16**.

## 4. What stays fixed

- ADR 0005 and the 0.1 mm penetration budget
- Frozen set-1 list and the measured set-1 scores, including N1 **0 / 16**
- Teacher v8 file and the historical **6 / 6**
- No `joint_6`
- Phase 8 remains closed

## 5. Next engineering change

The next change, if continued, is a new labelled controller that aims the plug frame with a roll compromise. Teacher v8 stays the comparison controller. The first insertion run is a diagnostic on the isolated set-1 rotation and grasp values, written before the run. A new N1 score comes only after that diagnostic is measured.
