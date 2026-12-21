# Experiment: Phase 7 contact-induced jamming diagnostic

## Metadata

- **Experiment ID:** phase7-contact-jamming
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

On the four frozen 100% translation failures, when does the plug meet the jack, when does insertion stop, and do measured PhysX contacts show a physical block while the commanded joints keep moving?

## Hypothesis

Label: HYPOTHESIS

The translation sweep traces show the true tip stalling at the face while FK of the commanded joints continues. That pattern is consistent with contact blocking the plug. PhysX contact points, normals, and impulses were not recorded in that sweep. Untested in this diagnostic.

## Baseline

- Translation-only teacher: **0 / 4** (`phase7_translation_only.json`)
- Translation sweep: **10 / 20**; all 100% repeats failed (`phase7_translation_sweep.json`)
- Zero-randomization teacher control: success

## Variables

- **Independent:** frozen 100% jack translations; rotation and grasp held at zero
- **Dependent:** ADR 0005 outcome, true versus commanded tip, joints, tilt, cube-frame overlap, PhysX contact pairs/points/normals/impulses
- **Controlled:** teacher v8, supervisor, 0.1 mm budget, physics, initial robot pose, Phase 7 oracle path

## Experiment Configuration

- Config written before the run: `robot/reports/data/phase7_contact_jamming_config.json`
- Command: `~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_jamming_diagnostic.py simulation/isaac/output/rj45_arm.urdf robot/reports/data/phase7_contact_jamming_config.json`
- Geometric overlap is not a contact force

## Metrics

- First cube-frame overlap step and identity
- First PhysX contact step, pair, point, normal, impulse
- True versus FK depth, tilt, and joint tracking error
- Abort reason where the supervisor triggers

## Results

Label: MEASUREMENT

Report: `robot/reports/data/phase7_contact_jamming.json`. Teacher v8, rotation and grasp zero. **0 / 4**. Outcomes matched the earlier 100% failures. Sources 0 and 3 aborted on penetration. Sources 1 and 2 ended near depth -1 mm with tilt 17.632° and 18.491°.

Loaded PhysX contact began at the face, after a zero-impulse proximity report near depth -1 mm. After the stall, true depth stopped while FK depth and `q_des` kept changing. Investigation report: `experiments/2026-12-20-phase7-contact-jamming/REPORT.md`.

## Interpretation

Label: INTERPRETATION

The 17–18° tilt grew after loaded face contact and after the plug stopped advancing. The plug was blocked. Continued position commands increased angular error.

## Limitations

Simulation only. Four diagnostic repeats. Not a robustness claim.

## Next Experiment

Axis isolation was written and run as a separate diagnostic. Rotation-only stays closed until the investigation report is reviewed.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
