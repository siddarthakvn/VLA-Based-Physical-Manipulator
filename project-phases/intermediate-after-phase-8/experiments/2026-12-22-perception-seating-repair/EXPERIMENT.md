# Perception seating repair after near-face diagnosis

## Metadata

- **Experiment ID:** 2026-12-22-perception-seating-repair
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** other
- **Engineering phase:** simulation seating and MoveIt planner

## Research Question

Can a camera-only near-face repair place the true tip inside jack clearance, then seat with N1 under ADR 0005?

## Hypothesis

Label: HYPOTHESIS

A conservative estimated stand-off of -1.80 mm, plus a near-face M1+P1b look, can put the true tip inside the 0.114 mm clearance before N1, and N1 can then seat on the nominal fixture.

## Baseline

Unrepaired perception seating failed ADR 0005. Near-face diagnosis: perception tip `[-0.185, 0.153, -0.424]` mm. Oracle near tip `[-0.003, -0.012, -1.009]` mm.

## Variables

- **Independent:** repaired near-face aim
- **Dependent:** true near-face tip, ADR 0005 seating
- **Controlled:** nominal fixture, saved MoveIt plan, M1+P1b, 3 deg bound, safety supervisor, 0.1 mm penetration budget

## Experiment Configuration

- Software: Isaac Sim 5.1.0
- Simulation: GUI
- Config: `robot/reports/data/sim_insert_moveit_n1_perception_repair_config.json`
- Runner: `simulation/isaac/check_perception_seating_repair.py`

## Metrics

True near-face tip against 0.114 mm clearance. ADR 0005 seating after N1.

## Results

Label: MEASUREMENT

**Status:** run

- Command accepted. MoveIt approach max step 2.424°. Looks at pre-insert, align, and near all had valid M1 and P1b.
- Near-face camera estimate `tip_si [0.091, 0.065, -1.936]` mm. Axis error 1.101°.
- True near tip after the near correction `[-0.358, 0.044, -1.540]` mm. Controller estimate `[-0.244, -0.049, -2.276]` mm. Tilt 1.102°.
- Lateral 0.044 mm is inside the 0.114 mm clearance. Up 0.358 mm is outside that clearance.
- N1 searched 856 probes. `entered` False. 1711 stalls. Logged probes stalled on the face. Penetration at score 0.0 mm. Supervisor clean.
- Tip after hold `[1.262, 0.012, -5.726]` mm. depth_ok False. centre_ok False. held_ok False. success False. Reason `success_definition`.
- GPU 1783 MiB. Session about 3 h 44 min. EXIT 0.

Report: `robot/reports/data/sim_insert_moveit_n1_perception_repair_check.json`

## Interpretation

Label: INTERPRETATION

The hypothesis is rejected for this nominal trial. The repair moved the true near tip further from the face than the diagnosis stand-off, and it brought lateral error inside clearance. The remaining up error is still outside the 0.114 mm clearance. N1 then spent the full probe budget without accepting an entry. Logged contact probes kept true depth near the face while the controller estimated depth stayed about 0.7 mm further out, and entry requires that estimate to pass 0.6 mm. The live loop stays on the oracle seating path.

## Limits

Not a randomized insertion score. Not a Phase 5 or Phase 7 rescore. Not a sim-to-real result. Oracle and perception stay separate. Phase 9 hardware stays closed.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
