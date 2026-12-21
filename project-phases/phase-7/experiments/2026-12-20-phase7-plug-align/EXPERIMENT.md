# Experiment: Phase 7 plug-align diagnostic

## Metadata

- **Experiment ID:** phase7-plug-align
- **Date:** 2026-12-20
- **Engineering phase:** 7
- **Status:** definition written before the run

## Research question

On the frozen set-1 rotation values and grasp values, applied alone, does a plug-frame compromise controller seat teacher-style insertion under ADR 0005?

## Hypothesis

Label: HYPOTHESIS

Teacher v8 seated combined rotation **0 / 16** and grasp **0 / 16**. Offline IK showed that plug roll stays fixed when tip and approach are both constrained. A compromise aim may seat some of those poses. Untested in this run.

## Baseline

- Factor isolation, teacher v8: rotation **0 / 16**, grasp **0 / 16**, zero control success
- Set-1 scores stay unchanged

## Variables

- **Independent:** plug-frame compromise controller; frozen set-1 rotation or grasp
- **Dependent:** ADR 0005 success, depth, penetration, abort reason, start plug orientation
- **Controlled:** supervisor, ADR 0005, 0.1 mm budget, teacher v8 translation law, sharp-box jack

## Experiment configuration

- Config: `robot/reports/data/phase7_plug_align_config.json`
- Runner: `simulation/isaac/eval_phase7_plug_align.py`
- 33 trials: zero control, 16 rotation, 16 grasp
- Jack translation stays zero

## Results

**MEASUREMENT.** 33 trials completed. Successes: **0 / 33**. Zero control **0 / 1**. Rotation **0 / 16**. Grasp **0 / 16**. Report: `REPORT.md`.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [ ] Entry mirrored or linked from RESEARCH_LOG.md after the measured run
