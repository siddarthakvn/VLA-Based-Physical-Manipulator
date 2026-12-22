# Simulation seating check

## Metadata

- **Experiment ID:** 2026-12-22-sim-seating
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** other
- **Engineering phase:** simulation seating and MoveIt planner

## Research Question

Does the current command-path replay seat the plug under ADR 0005, and does the existing gravity-biased streamed path seat it on the nominal fixture?

## Hypothesis

Label: HYPOTHESIS

The current command-path replay does not meet ADR 0005. The gravity-biased streamed path may meet ADR 0005 on the nominal fixture. This is unmeasured until the run finishes.

## Baseline

Phase 3 fixture pose check: commanding seated joint targets under gravity left the tip outside the jack. Phase 5 perception baseline **1 / 8**. Those records stay unchanged.

## Variables

- **Independent:** command-path replay versus gravity-biased streamed path
- **Dependent:** ADR 0005 seating result, tip pose in the port frame, penetration
- **Controlled:** nominal fixture, recorded `path_q_deg`, 0.1 mm penetration budget, 3° step bound

## Experiment Configuration

- Software versions: Isaac Sim 5.1.0
- Simulation or real: simulation
- Config: `robot/reports/data/sim_seating_config.json`
- Contract: `docs/decisions/0011-simulation-seating-and-moveit-planner.md`

## Metrics

ADR 0005 success definition.

## Results

Label: MEASUREMENT  
**Status:** measured

**MEASUREMENT.** Command-path replay failed ADR 0005. Tip `[-3.939, 0.103, -0.289]` mm. End joints missed the seated targets. Max penetration 0.051 mm.

**MEASUREMENT.** Gravity-biased streamed path also failed ADR 0005. Tip `[-4.544, 0.046, -0.272]` mm. Seat bias measured as zeros after the seated teleport. Max penetration 0.045 mm.

Report: `robot/reports/data/sim_seating_check.json`.

**MEASUREMENT.** Nominal oracle N1 seated under ADR 0005. Tip after hold `[-0.077, 0.056, 14.997]` mm. Penetration 0.00024 mm. One probe. Report: `robot/reports/data/sim_seating_n1_check.json`. This is one aligned oracle case. It is not a Phase 5 or Phase 7 rescore.

## Conclusion

**INTERPRETATION.** Open-loop replay of the recorded joint path does not seat the plug. The existing N1 near-face method can seat the nominal aligned case in simulation. MoveIt is not required for that seating result and is still uninstalled pending approval.
