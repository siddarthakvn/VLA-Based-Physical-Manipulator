# Experiment: Phase 7 Y-axis translation failure analysis

## Metadata

- **Experiment ID:** phase7-y-axis
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

On the eight completed Y-only trials, is world Y the port lateral axis, and which measured mechanism ended each failure?

## Hypothesis

Label: HYPOTHESIS

Y-only failures may come from lateral collision, kinematic limits, contact-induced rotation, controller tracking, or penetration supervision. Untested until the traces are classified.

## Baseline

- Axis isolation: **17 / 25**
- Y-only: **1 / 8**
- Zero control: success

## Variables

- **Independent:** the eight already measured Y-only jack shifts
- **Dependent:** port-frame pose, true versus commanded tip and orientation, PhysX contacts, overlap, joint-limit margin
- **Controlled:** teacher v8, supervisor, ADR 0005, 0.1 mm budget. No new insertion run.

## Experiment Configuration

- Source result: `robot/reports/data/phase7_axis_isolation.json`
- Source traces: `experiments/2026-12-20-phase7-axis-isolation/traces/`
- Analysis report: `experiments/2026-12-20-phase7-y-axis/REPORT.md`

## Metrics

- Recovered port axes versus world axes
- Face contact pair, point, and normal
- Depth stall, tilt, joint-limit margin, abort reason

## Results

Label: MEASUREMENT

World Y matched port lateral on the checked zero-rotation poses. Y-only **1 / 8**. Seven failures began with jack-face contact after a near-centred align. Three failures ended by contact-induced rotation. Four failures ended by penetration abort. Joint limits and pre-face tracking did not cause the failures. Report: `experiments/2026-12-20-phase7-y-axis/REPORT.md`.

## Interpretation

Label: INTERPRETATION

The tip centre stayed inside lateral clearance at the face. The measured contacts were on the opening lip. Penetration supervision ended some trials after that contact. It did not start the stall.

Face-corner clearance of the same eight trials is in `experiments/2026-12-20-phase7-y-axis/clearance-investigation.md`. That measurement uses the authored USD collision geometry and the existing traces.

## Limitations

Simulation only. Analysis of an existing diagnostic. Not a robustness claim.

## Next Experiment

Rotation-only stays closed until this analysis is reviewed.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
