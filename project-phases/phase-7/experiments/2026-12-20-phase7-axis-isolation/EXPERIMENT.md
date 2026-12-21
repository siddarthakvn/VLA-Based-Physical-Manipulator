# Experiment: Phase 7 single-axis translation diagnostic

## Metadata

- **Experiment ID:** phase7-axis-isolation
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

When each frozen jack-translation component is applied alone, which world axis and which tested magnitude cause teacher v8 to fail?

## Hypothesis

Label: HYPOTHESIS

The combined-vector sweep did not isolate a single axis. Source 2 has the largest lateral component and failed first. A single-axis cause is untested.

## Baseline

- Combined translation sweep: **10 / 20**
- Zero combined scale: **4 / 4** success

## Variables

- **Independent:** one world-axis component of a frozen translation, at 0.50 or 1.00 of that component; the other two components zero
- **Dependent:** ADR 0005 outcome, plug-to-port pose after reset and settle, depth, tilt, overlap, PhysX contacts
- **Controlled:** teacher v8, supervisor, ADR 0005, physics, initial robot pose, rotation and grasp off

## Experiment Configuration

- Config written before the run: `robot/reports/data/phase7_axis_isolation_config.json`
- 25 trials: one zero control plus 4 sources × 3 axes × 2 magnitudes
- Command: `~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_jamming_diagnostic.py simulation/isaac/output/rj45_arm.urdf robot/reports/data/phase7_axis_isolation_config.json`

## Metrics

- Success count on the written set
- Per trial: settle pose, start tip, final depth, tilt, penetration, abort reason
- Axis and magnitude of each tested failure

## Results

Label: MEASUREMENT

Report: `robot/reports/data/phase7_axis_isolation.json`. Teacher v8, rotation and grasp zero. **17 / 25**. Zero control succeeded. Z-only **8 / 8**. X-only **7 / 8**. Y-only **1 / 8**. Port origin error after settle was 0.0 mm. Investigation report: `experiments/2026-12-20-phase7-contact-jamming/REPORT.md`.

## Interpretation

Label: INTERPRETATION

On these tested points, vertical shift alone seated every trial. Lateral shift failed on seven of eight trials. The Y outcomes are not a single threshold: 1.657 mm succeeded and -1.2775 mm failed. Combined vectors are not the sum of the isolated axis outcomes.

## Limitations

Simulation only. Two magnitudes per component. Not a robustness claim. Untested magnitudes are not interpolated.

## Next Experiment

Y-axis analysis: `experiments/2026-12-20-phase7-y-axis/REPORT.md`. Rotation-only stays closed until that analysis is reviewed.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
