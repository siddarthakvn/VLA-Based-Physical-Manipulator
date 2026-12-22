# Perception-aimed insert through MoveIt then N1

## Metadata

- **Experiment ID:** 2026-12-22-perception-seating
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** other
- **Engineering phase:** simulation seating and MoveIt planner

## Research Question

On the nominal fixture, can an accepted insert follow the MoveIt coarse plan, then seat with N1 when the jack and plug are localized by the camera rather than the true poses?

## Hypothesis

Label: HYPOTHESIS

M1 and same-image P1b can aim the same MoveIt approach and N1 path so that ADR 0005 succeeds on the nominal fixture. This is unmeasured until the run finishes. The oracle counterpart already seated and stays a separate record.

## Baseline

Nominal oracle MoveIt then N1 seated. Report: `robot/reports/data/sim_insert_moveit_n1_check.json`. Phase 5 perception-in-the-loop N1 remains 1 / 8 on the frozen shifted trials and is not rescored here.

## Variables

- **Independent:** camera estimates of jack and plug
- **Dependent:** ADR 0005 seating, M1/P1b validity, approach joint step
- **Controlled:** nominal fixture, zero written tip offset, saved MoveIt plan, 3 deg bound, safety supervisor

## Experiment Configuration

- Software: Isaac Sim 5.1.0, MoveIt 2.5.10, ROS 2 Humble
- Simulation: GUI
- Config: `robot/reports/data/sim_insert_moveit_n1_perception_config.json`
- Plan: `robot/reports/data/sim_insert_moveit_plan.json`
- Runner: `simulation/isaac/check_perception_seating.py`

## Metrics

ADR 0005: tip depth ≥ 14 mm, `|up|` and `|lateral|` ≤ 0.5 mm, 1 s hold, supervisor clean, penetration ≤ 0.1 mm. True `plug_tip` scores. Perception estimates aim.

## Results

Label: MEASUREMENT

**Status:** run

- Accept `connect the ethernet cable to the port`: `held_plug` / `port_1`
- Approach max step 2.424 deg
- Pre-insert look: M1 valid, P1b valid, port error `[-0.163, -0.049, 1.993]` mm, axis error 3.396 deg
- Align look: M1 valid, P1b valid, port error `[-0.076, 0.116, 0.785]` mm, axis error 1.469 deg
- Aim source: same-image
- Near true tip `[-0.373, 0.112, -0.608]` mm
- N1 probes 65
- Supervisor abort at penetration 0.182 mm
- Tip at abort `[-0.315, 0.073, 0.024]` mm
- success False

Report: `robot/reports/data/sim_insert_moveit_n1_perception_check.json`

## Interpretation

Label: INTERPRETATION

The camera found the jack and the plug, and the MoveIt approach reached pre-insert. N1 then searched from those estimates and did not enter the cavity. The trial stopped on the penetration budget. The oracle counterpart on the same nominal fixture seated. Perception seating is not demonstrated.

## Limits

Not a randomized insertion score. Not a Phase 5 or Phase 7 rescore. Not a sim-to-real result. Oracle and perception stay separate. Phase 9 hardware stays closed.

## Next Experiment

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
