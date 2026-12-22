# Near-face diagnosis: perception aiming vs oracle

## Metadata

- **Experiment ID:** 2026-12-22-perception-seating-diag
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** other
- **Engineering phase:** simulation seating and MoveIt planner

## Research Question

On the nominal fixture, how does the perception-aimed near-face pose differ from the oracle near-face pose that later seated?

## Hypothesis

Label: HYPOTHESIS

The perception-aimed near-face true tip is farther from the jack axis, or closer to the face, than the oracle near-face tip. This is unmeasured until the diagnostic finishes. The run stops before N1 and is not an insertion score.

## Baseline

Oracle MoveIt then N1 seated. Perception-aimed N1 failed ADR 0005. Reports: `sim_insert_moveit_n1_check.json`, `sim_insert_moveit_n1_perception_check.json`.

## Variables

- **Independent:** oracle true-pose aiming versus camera M1+P1b aiming
- **Dependent:** true tip up, lateral, depth at near-face; plug tilt; estimated axis error
- **Controlled:** nominal fixture, saved MoveIt plan, gravity bias, 3 deg bound, safety supervisor

## Experiment Configuration

- Software: Isaac Sim 5.1.0
- Simulation: headless
- Config: `robot/reports/data/perception_seating_diag_config.json`
- Runner: `simulation/isaac/check_perception_seating_diag.py`

## Metrics

True `plug_tip` in the true port frame at the near-face hold. Clearance about 0.114 mm per side. ADR 0005 centre band 0.5 mm.

## Results

Label: MEASUREMENT

**Status:** run

- Oracle near tip `[-0.003, -0.012, -1.009]` mm, tilt 0.002 deg, inside 0.114 mm clearance
- Perception align tip `[-0.600, 0.016, -4.260]` mm, tilt 3.325 deg, axis error 2.020 deg
- Perception near tip `[-0.185, 0.153, -0.424]` mm, tilt 2.029 deg
- Perception controller estimate at near `[-0.111, 0.041, -1.223]` mm
- Perception lateral 0.153 mm is outside the 0.114 mm clearance
- Perception near depth is 0.576 mm closer to the face than the -1.0 mm target

Report: `robot/reports/data/perception_seating_diag.json`

## Interpretation

Label: INTERPRETATION

The miss is already present at the near-face pose, before N1. Oracle aiming placed the tip on the axis and at the commanded depth. Perception aiming left the true tip outside clearance and closer to the face, while the controller estimate stayed nearer the commanded near pose. N1 search is not the first cause of the seating failure.

## Limits

Not an insertion score. Not a Phase 5 or Phase 7 rescore. Not a sim-to-real result. Phase 9 hardware stays closed.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
