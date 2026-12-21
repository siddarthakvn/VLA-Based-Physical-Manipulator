# Experiment: Phase 7 translation-only teacher diagnostic

## Metadata

- **Experiment ID:** phase7-translation-only
- **Date:** 2026-12-20
- **Owner:** Phase 7 investigation
- **Related research track:** paper-02
- **Engineering phase:** 7

## Research Question

With jack rotation and grasp randomization off, do the frozen set-1 jack translations cause scripted teacher v8 to fail on the Phase 7 oracle runner?

## Hypothesis

Label: HYPOTHESIS

The zero-randomization control seated. Phase 6 teacher seated small port-frame start offsets. Set-1 jack translations are larger, up to several millimetres. Translation alone may or may not cause failure. Untested in this experiment.

## Baseline

- Zero-randomization teacher control: success (`phase7_oracle_zero_control.json`)
- Phase 6 Lab teacher: **6 / 6** on port-frame start offsets, not jack translations
- Phase 7 set-1 teacher: **0 / 16** with translation, rotation, and grasp together

## Variables

- **Independent:** frozen set-1 jack translation; rotation and grasp held at zero
- **Dependent:** ADR 0005 success, depth, penetration, steps, abort reason, plug-port relative pose after settle
- **Controlled:** teacher v8, true tip, ADR 0005, 0.1 mm budget, supervisor, Phase 7 oracle runner

## Experiment Configuration

- Config written before the run: `robot/reports/data/phase7_translation_only_config.json`
- Diagnostic trials: frozen ids 0–3, translations copied exactly
- Command: `~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_translation_only.py simulation/isaac/output/rj45_arm.urdf`

## Metrics

- Success count on the 4 diagnostic trials
- Per trial: start tip in the true port, plug-port tilt, depth, penetration, steps, abort reason
- Pose residual after reset and physics

## Results

Label: MEASUREMENT

Report: `robot/reports/data/phase7_translation_only.json`. Teacher v8, rotation and grasp zero. **0 / 4**.

| id | jack shift mm | start tip mm | start tilt | steps | end tip mm | end tilt | pen mm | result |
|----|---------------|--------------|------------|-------|------------|----------|--------|--------|
| 0 | -2.723, -2.555, 4.9 | -0.108, 0.010, -6.013 | 0.026° | 16 | 0.155, -0.017, 0.055 | 1.158° | 0.132 | abort `penetration_0.113_mm` |
| 1 | -0.343, 3.314, 1.17 | -0.005, -0.010, -6.002 | 0.004° | 80 | -0.214, 0.001, -1.011 | 17.473° | 0.004 | `success_definition` |
| 2 | -2.035, -5.984, -2.334 | -0.095, 0.016, -5.991 | 0.021° | 80 | -0.208, -0.022, -1.035 | 18.211° | 0.007 | `success_definition` |
| 3 | -0.339, -2.731, 3.391 | -0.022, 0.010, -6.014 | 0.009° | 15 | 0.084, 0.087, 0.098 | 2.011° | 0.230 | abort `penetration_0.179_mm` |

After reset and physics, every trial had port origin error 0.0 mm, port axis error 0.0°, and grasp tip error about 0. The commanded translations were present: port origins matched face plus the frozen shift.

Zero-randomization control remains one success. Phase 6 Lab teacher remains **6 / 6** on port-frame start offsets, which are not these jack translations.

## Interpretation

Label: INTERPRETATION

All four frozen translations failed. The failures are not correlated with a lost jack or grasp pose: those residuals were about 0, and the align starts were near the axis with tilt under 0.03°. Trials 0 and 3 reached the face and aborted on penetration. Trials 1 and 2, with larger `|y|` shifts 3.314 mm and 5.984 mm, stalled near depth -1 mm and ended with plug-port tilt above 17°. Translation alone is enough to fail this diagnostic. Rotation-only was not started.

## Limitations

Simulation only. Four frozen translations, not the full 16. Not a robustness claim.

## Next Experiment

If this diagnostic fails, stop and correlate failures with pose. If it passes, rotation-only is a separate experiment.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
