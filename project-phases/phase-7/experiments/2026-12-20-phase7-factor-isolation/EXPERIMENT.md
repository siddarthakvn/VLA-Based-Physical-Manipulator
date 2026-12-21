# Experiment: Phase 7 factor isolation

## Metadata

- **Experiment ID:** phase7-factor-isolation
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Engineering phase:** 7
- **Status:** definition written before the run

## Research question

On the frozen set-1 values, which factor group stops teacher v8 true-pose seating when that group is applied alone: jack translation, the three jack rotations together, or grasp offset?

## Hypothesis

Label: HYPOTHESIS

Set-1 teacher scored **0 / 16** with translation, rotation, and grasp together. Earlier diagnostics showed that some isolated translations and some single rotation axes already fail. Grasp alone has not been measured on the frozen set-1 grasp values. One group may already fail, or seating may fail only when groups are combined. Untested in this experiment.

## Baseline

- Zero-randomization teacher control: success (`phase7_oracle_zero_control.json`)
- Translation-only diagnostic on set-1 ids 0–3: teacher **0 / 4**. That record used ids 0–3 only.
- Rotation-only diagnostic: teacher **22 / 49**. Roll **7 / 16**, yaw **1 / 16**, pitch **13 / 16**. Axes were tested separately.
- Set-1 teacher: **0 / 16** with all three groups together. That score stays a separate record.

## Variables

- **Independent:** one frozen set-1 factor group, other groups held at zero
- **Dependent:** ADR 0005 success, depth, penetration, steps, abort reason, pose residual after reset, first loaded contact
- **Controlled:** teacher v8, true tip, ADR 0005, 0.1 mm budget, supervisor, sharp-box jack, gravity compensation

## Experiment configuration

Written before the run:

- Freeze script: `simulation/isaac/freeze_phase7_factor_isolation.py`
- Config: `robot/reports/data/phase7_factor_isolation_config.json`
- Dry check: `simulation/isaac/validate_phase7_factor_isolation.py`
- Runner: `simulation/isaac/eval_phase7_factor_isolation.py`

**DEFINITION.** 49 trials. Trial 0 is the zero control. Trials 1–16 apply only the set-1 jack translations. Trials 17–32 apply only the set-1 three-axis jack rotations. Trials 33–48 apply only the set-1 grasp shift and grasp rotation. Groups are not combined. No new random draw.

Pose-application bounds, reused from the Phase 7 pose-after-reset check: port origin 0.2 mm, port axis 0.2°, grasp tip 0.2 mm, grasp rotation 0.2°. A trial that misses those bounds stops the run. Those bounds are not an ADR 0005 change.

Command:

```bash
~/isaacsim-511-env/bin/python -u simulation/isaac/eval_phase7_factor_isolation.py \
  simulation/isaac/output/rj45_arm.urdf \
  robot/reports/data/phase7_factor_isolation_config.json
```

## Metrics

- Success count on each block: 1 zero, 16 translation, 16 rotation, 16 grasp
- Per trial: settle residual, aligned start tip, hold tip, depth, penetration, steps, abort reason
- First loaded plug-to-jack contact when one is recorded

## Results

**MEASUREMENT.** 49 trials completed. Diagnostic successes: **7 / 49**. Zero control **1 / 1**. Translation only **6 / 16**. Combined set-1 rotation only **0 / 16**. Grasp only **0 / 16**. Report: `REPORT.md`.

This is a diagnostic tally. It is not a Phase 7 set-1 score and not a robustness claim.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md after the measured run
