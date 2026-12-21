# Experiment: Phase 7 translation failure investigation

## Metadata

- **Experiment ID:** phase7-translation-sweep
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

Why does teacher v8 seat the zero-translation control and fail the frozen translation-only offsets? At which tested scales of those four vectors does the failure begin?

## Hypothesis

Label: HYPOTHESIS

The earlier **0 / 4** failures began after a centered align start, so the failure may appear during the insertion push. Larger scales may fail earlier. Untested in this sweep.

## Baseline

- Zero-randomization control: success
- Translation-only diagnostic: **0 / 4**
- Phase 6 Lab teacher: **6 / 6** on port-frame start offsets, not these jack translations

## Variables

- **Independent:** scale 0, 0.25, 0.50, 0.75, 1.00 of frozen set-1 ids 0–3 jack translations
- **Dependent:** ADR 0005 success, trajectory, tilt, penetration, joints, contact/overlap identity
- **Controlled:** teacher v8, supervisor, ADR 0005, physics, rotation off, grasp off

## Experiment Configuration

- Config written before the run: `robot/reports/data/phase7_translation_sweep_config.json`
- No new seed. Scales are deterministic.
- Command: `~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_translation_sweep.py simulation/isaac/output/rj45_arm.urdf`

## Metrics

- Success versus tested scale
- Initial and per-step plug-port pose
- Final depth, max penetration, max tilt, steps, joints, failure reason

## Results

Label: MEASUREMENT

Full report: `REPORT.md`. Sweep **10 / 20**. All four 0% repeats succeeded. All four 100% repeats failed. Source 2 failed first, at scale 0.25. Sources 1, 2 at high scale stalled near the face and tilted above 17°. Sources 0 and 3 aborted on plug-body overlap with a jack cube.

## Interpretation

Label: INTERPRETATION

The align starts were centered. Failure began at the face during the insertion push. The 17–18° tilt grew after the tip stalled. Penetration aborts matched cube-frame body overlap above 0.1 mm.

## Limitations

Simulation only. Four frozen directions. Five tested scales. No interpolated tolerance. Not a robustness claim.

## Next Experiment

Rotation-only stays closed until the user reviews this report.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
