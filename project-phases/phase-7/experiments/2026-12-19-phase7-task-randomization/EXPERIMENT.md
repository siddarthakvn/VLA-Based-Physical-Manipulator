# Experiment: Phase 7 task-geometry randomization

## Metadata

- **Experiment ID:** phase7-task-randomization-set1
- **Date:** 2026-12-19
- **Owner:** Phase 7 evaluation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

On a frozen insertion-task randomization set, written before any scored run, what ADR 0005 success counts and failure cases do the existing Phase 5 and Phase 6 controllers produce in Isaac Sim?

## Hypothesis

Label: HYPOTHESIS

Adding fixture rotation and grasp offset will produce more face-contact and axis-error failures than the Phase 5 translation-only set. The learned perception-in-the-loop policy, already **0 / 8** on that set, is not expected to look robust. This is untested.

## Baseline

Prior measurements, not Phase 7 scores:

- Phase 5 scripted N1 with perception in the loop: **1 / 8**
- Phase 6 learned policy with perception in the loop: **0 / 8**
- Phase 6 learned oracle offsets: **5 / 6**
- Phase 6 scripted teacher: **6 / 6**

## Variables

- **Independent:** jack translation and rotation, grasp shift and rotation, as frozen in ADR 0007 set 1
- **Dependent:** ADR 0005 success, abort reason, true tip in the true port
- **Controlled:** ADR 0005, safety supervisor, gravity feed-forward, sharp-box jack, nominal camera mount, simulation stack

## Experiment Configuration

- Software versions: Isaac Sim 5.1.0, Isaac Lab 2.3.0, existing `~/isaacsim-511-env`
- Simulation or real: simulation
- Seeds: `20261220`
- Config files / commands: contract in [ADR 0007](../../docs/decisions/0007-domain-randomization-contract.md). Frozen list: `robot/reports/data/phase7_set1_config.json`.

## Metrics

- Success fraction `k / 16` for each controller
- Failure counts by abort reason
- Separate oracle and perception-in-the-loop tables

## Results

Label: MEASUREMENT  
**Status:** not run

## Interpretation

Label: INTERPRETATION

## Limitations

Simulation only. One seed. One episode per trial. No hardware. No sim-to-real claim.

## Next Experiment

Implement the runner that applies the frozen factors, then score the written controllers.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md

## Later note (2026-12-19, scoring stopped)

The Results section above is the pre-run text and is left unchanged. The user later stopped Phase 7 scoring. Partial and completed Phase 7 files, the cancelled N1 record, and the Phase 6 revisit are documented in `experiments/2026-12-19-phase6-revisit/REPORT.md`. Snapshot: `experiments/2026-12-19-phase7-stopped-234434/`. Phase 7 is not complete. No robustness claim.
