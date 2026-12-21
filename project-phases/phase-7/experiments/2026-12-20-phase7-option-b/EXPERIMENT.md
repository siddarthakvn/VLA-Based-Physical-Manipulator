# Experiment: Phase 7 option B, plug-alignment reachability

## Metadata

- **Experiment ID:** phase7-option-b-reachability
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Engineering phase:** 7
- **Status:** definition written before the measurement

## Research question

Can the 5-DOF arm place the plug tip and plug orientation onto the port frame for the frozen set-1 rotation and grasp values, using inverse kinematics only?

## Hypothesis

Label: HYPOTHESIS

The current aim commands the tool tip and the port approach axis. Roll about that axis is whatever the solver returns. Set-1 combined rotation left a start roll of 1.420° to 14.434°. Set-1 grasp left the true tip centred and the plug rotated. A plug-frame aim may be kinematically reachable. Untested in this measurement.

## Baseline

- Set-1 teacher **0 / 16**
- Factor isolation: translation **6 / 16**, combined rotation **0 / 16**, grasp **0 / 16**
- Current IK: tool0 position plus tool0 z. `joint_6` is not encoded.

## Variables

- **Independent:** frozen set-1 jack rotation, frozen set-1 grasp, aim method
- **Dependent:** IK success, tip error, approach error, plug roll error in the port frame
- **Controlled:** URDF, joint limits, nominal align depth −6 mm, ADR 0004 port axes

## Experiment configuration

- Script: `scripts/probe_phase7_plug_align_ik.py`
- Source poses: `robot/reports/data/phase7_set1_config.json`
- URDF: `simulation/isaac/output/rj45_arm.urdf`
- No Isaac Sim. No insertion score.

## Metrics

- Current tool-axis aim: plug roll error after the same solve the insertion runner uses
- Plug-frame aim: whether any restart keeps tip error ≤ 0.2 mm, approach error ≤ 0.5°, and plug roll error ≤ 1.0°
- These bounds are ASSUMPTION checks for this probe. They are not ADR 0005.

## Results

**MEASUREMENT.** Position-plus-approach search recovered plug roll on **0 / 16** combined-rotation poses. Grasp plug-frame search met the probe bounds on **2 / 16**. Report: `REPORT.md`.

**MEASUREMENT.** The later roll-compromise probe met its own tip-and-roll bounds on **6 / 16** rotation poses and **13 / 16** grasp poses. That is not an insertion score.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [ ] Entry mirrored or linked from RESEARCH_LOG.md after the measurement
