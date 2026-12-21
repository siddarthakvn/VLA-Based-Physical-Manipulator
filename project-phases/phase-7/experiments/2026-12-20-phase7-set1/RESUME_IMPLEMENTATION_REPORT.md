# Phase 7 set-1 resume and output protection

**Date:** 2026-12-20  
**Scope:** implementation and dry validation only. No evaluation trial was executed. No policy was retrained. The frozen set-1 contract, teacher v8, learned checkpoint, safety supervisor, physics, collision geometry, and ADR 0005 scoring were left unchanged. Historical result files were left unchanged.

Labels: FACT / MEASUREMENT / COMPUTED / CONCLUSION.

`PROJECT_STATUS.md` and `ENGINEERING_LOG.md` are unchanged. This report does not claim set-1 robustness and does not score the unfinished N1 trials.

## 1. Files changed

| file | change |
|------|--------|
| `simulation/isaac/phase7_set1_guard.py` | New. Selects resume trials, checks the frozen list, rejects bad ranges and duplicate ids, and refuses to overwrite existing results. Does not start Isaac Sim. |
| `simulation/isaac/check_phase7_n1.py` | Adds `--resume-from`, `--resume-to`, `--preserved`, `--report`, and `--validate-only`. A full N1 rerun is refused. Resume writes a new report that starts with preserved trials 0–7. |
| `simulation/isaac/eval_phase7_oracle.py` | Adds `--report` and `--validate-only`. A scored run or smoke run must name a new output path. The historical oracle file is not overwritten. |
| `simulation/isaac/eval_phase7_policy_perception.py` | Same output protection for the learned perception-in-the-loop runner. |
| `simulation/isaac/validate_phase7_set1_resume.py` | New dry-validation script. It does not start Isaac Sim and does not launch episodes. |
| `experiments/2026-12-20-phase7-set1/RESUME_IMPLEMENTATION_REPORT.md` | This report. |

Unchanged on purpose: `robot/reports/data/phase7_set1_config.json`, `robot/reports/data/phase7_set1_eval_config.json`, the three historical scored result files, teacher v8, `safety_supervisor.py`, `phase7_scene.py`, ADR 0005, and ADR 0007.

## 2. Resume command for N1 trials 8–15

Do not run this command until review.

```bash
~/isaacsim-511-env/bin/python -u simulation/isaac/check_phase7_n1.py \
  simulation/isaac/output/rj45_arm.urdf \
  --resume-from 8 --resume-to 15 \
  --preserved robot/reports/data/phase7_n1_perception.json \
  --report experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json
```

**FACT.** Resume is accepted only for ids 8–15. The preserved source must be the historical partial N1 record. The output path must be new. Trials 0–7 are copied into the new report and are not executed again. The historical partial file is not written.

The old command without `--resume-from`, `--resume-to`, and a new `--report` now exits before Isaac Sim starts.

## 3. Output paths for all four evaluation modes

Existing scored files stay the recorded results. A runner writes only to an explicit new path, and that path must not already exist.

| mode | recorded result, protected | path required for a future write |
|------|----------------------------|----------------------------------|
| scripted oracle teacher | `robot/reports/data/phase7_oracle.json` | `experiments/2026-12-20-phase7-set1/results/phase7_oracle_repeat.json` |
| learned oracle policy | `robot/reports/data/phase7_oracle.json` | same oracle runner and same new path; teacher and learned oracle stay in one file, in separate blocks |
| scripted N1 perception | `robot/reports/data/phase7_n1_perception.json` | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json` |
| learned perception-in-the-loop | `robot/reports/data/phase7_policy_perception.json` | `experiments/2026-12-20-phase7-set1/results/phase7_policy_perception_repeat.json` |

**FACT.** The teacher and learned-oracle modes are already complete at 16 trials. Those repeat paths are protection only. This task does not authorize rerunning them.

Smoke files under `robot/reports/data/` are also protected. A smoke run must pass a new `--report` path.

## 4. Validation results

Command:

```bash
python3 simulation/isaac/validate_phase7_set1_resume.py
```

**MEASUREMENT.** The dry run selected N1 ids `[8, 9, 10, 11, 12, 13, 14, 15]` and preserved ids `[0, 1, 2, 3, 4, 5, 6, 7]`. Preserved rows matched the historical N1 file. Selected rows matched the frozen set-1 definitions.

**MEASUREMENT.** These arguments were rejected before any episode:

- full N1 rerun
- resume `0–15`, `8–14`, and `7–15`
- resume with `--resume-to` missing
- resume with no `--report`
- resume output set to the historical N1 file
- resume preserved source set to a non-N1 file
- oracle or learned-perception run with the default historical output
- oracle or learned-perception `--report` set to the existing historical file
- duplicate trial ids
- a resume range that overlaps a preserved id

**MEASUREMENT.** `--validate-only` on the N1 resume command printed `trial_ids` 8–15, `preserved_ids` 0–7, and `isaac_started: false`. The same flag on the old N1 command, the invalid N1 range, and the default oracle and learned-perception commands exited nonzero. Oracle and learned-perception `--validate-only` succeeded only with a new `--report` path, and still reported `isaac_started: false`.

**MEASUREMENT.** ADR 0005 `score()` text in all three runners is identical to the stopped-run snapshot in `experiments/2026-12-19-phase7-stopped-234434/scripts/`.

**MEASUREMENT.** SHA-256 after validation, unchanged from the readiness audit where the audit recorded a hash:

| file | SHA-256 |
|------|---------|
| `robot/reports/data/phase7_set1_config.json` | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` |
| `robot/reports/data/phase7_set1_eval_config.json` | `ee174c49448a8370cef39c5161a5c36674bd7471a9aec96458d03d212a067f2e` |
| `robot/reports/data/phase7_n1_perception.json` | `1208eb665d16ca8623a2fb5e92ba1b0d7fc965e0f1660134f0201df230f5c5bf` |
| `robot/reports/data/phase7_oracle.json` | `690d0ec9ea2e6e0a65f3b37eb614d0bc84553ffa12014cc217f778e4c57de46d` |
| `robot/reports/data/phase7_policy_perception.json` | `f245e4d63c7882bcfa2803a7652d4a3afb33ee23bc72d01640f9bdb5d680a39b` |
| `simulation/isaac/check_insert_teacher_v8.py` | `6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc` |
| `simulation/isaac/safety_supervisor.py` | `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca` |
| `docs/decisions/0005-baseline-insertion-contract.md` | `59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c` |
| `simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt` | `38fba8a0d3a20dec0f83ed5c6b9c4a8c246b3db626c49dd9a3be3a96c1bf5316` |
| `simulation/isaac/output/phase7_n1_perception.log` | `95b4d29cc3898dfdbcdc3b5a6f5ce73ccb9349d61b10d70c1e12ce2722a7d455` |

**MEASUREMENT.** Validation created none of the new result paths. `experiments/2026-12-20-phase7-set1/results/` does not exist. Watched historical files, frozen configs, teacher, supervisor, ADR 0005, checkpoint, cancelled N1 log, `PROJECT_STATUS.md`, and `ENGINEERING_LOG.md` kept the same hashes before and after the dry run.

## 5. Confirmation that no trials were executed

**FACT.** No Isaac Sim process was started for this task. No set-1 trial, smoke trial, or diagnostic episode was launched. N1 trials 8–15 remain unmeasured. The cancelled trial-8 log is still not a score. The partial N1 count remains 0 / 8 on ids 0–7 only. That partial count is not a 16-trial score.

## 6. Remaining blockers

1. Review of this implementation is required before any evaluation command is run.
2. N1 trials 8–15 are still unscored. Until those eight trials are measured, scripted N1 has no 16-trial set-1 score.
3. The completed oracle and learned-perception scores stay at their historical 0 / 16 records. Rerunning those modes is not part of this task.
4. `PROJECT_STATUS.md` and `ENGINEERING_LOG.md` were intentionally left unchanged pending review.

**CONCLUSION.** The runners can now resume N1 trials 8–15 into a new file and refuse to overwrite the existing set-1 results. Execution should wait for review.
