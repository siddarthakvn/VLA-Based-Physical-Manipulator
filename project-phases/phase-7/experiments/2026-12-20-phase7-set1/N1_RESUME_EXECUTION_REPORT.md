# Phase 7 set-1 N1 resume execution report

**Date:** 2026-12-20  
**Scope:** monitor and record the already-launched scripted N1 resume for frozen trials 8–15. This session did not start a new Isaac Sim run, did not rerun trials, and did not modify frozen configs, ADR 0005, teacher, policies, the safety supervisor, historical result JSON/logs, `PROJECT_STATUS.md`, or `ENGINEERING_LOG.md`.

Labels used here: VERIFIED / MEASURED / OBSERVED / ASSUMED / UNKNOWN.

This report does not claim Phase 7 is complete. Oracle scores remain separate from this perception-in-the-loop N1 record. The Phase 5 scripted baseline **1 / 8** and Phase 6 learned perception **0 / 8** are unchanged comparison records, not this set-1 score.

## 1. Objective

Complete the unfinished scripted N1 perception-in-the-loop evaluation on the frozen set-1 list by executing only the missing ids 8–15, preserving historical ids 0–7, and recording measured outcomes.

**VERIFIED.** Historical N1 file `robot/reports/data/phase7_n1_perception.json` still contains ids 0–7 only, `complete: false`, `n: 8`, `successes: 0`. The cancelled historical log ends during an unscored trial-8 fragment. Those historical files were left in place. The resume wrote a new report path.

## 2. Exact command

**OBSERVED.** PID 34581, shell metadata `249772`, started `2026-12-20T06:15:06.586Z` (`2026-12-20T11:45:06+05:30`). Working directory was the repository root.

```bash
~/isaacsim-511-env/bin/python -u simulation/isaac/check_phase7_n1.py \
  simulation/isaac/output/rj45_arm.urdf \
  --resume-from 8 --resume-to 15 \
  --preserved robot/reports/data/phase7_n1_perception.json \
  --report experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json
```

The launched wrapper also created the results directory, refused to overwrite an existing resume JSON or log, teed stdout to the live log, and recorded the exit code.

**MEASURED.** Process exit code **0**. Finished `2026-12-20T14:38:42+05:30`. Elapsed `10416137` ms. The runner printed `rates {'n': 16, 'successes': 0, 'success_fraction': 0.0}` and shut down normally. No crash, traceback, or restart occurred.

## 3. Pre-execution validation

**ASSUMED (launch-session record, restated here).** Before this scored launch: cwd was the repo root; preserved N1 had ids 0–7, `complete: false`, `n: 8`, `successes: 0`; the destination JSON did not exist; `--validate-only` printed `trial_ids` 8–15, `preserved_ids` 0–7, and `isaac_started: false`; hashes matched the readiness audit; the output path was empty.

**OBSERVED.** The launch wrapper itself ran `test ! -e` on the resume JSON and log before starting Isaac. Those guards passed, because the scored process started. This monitoring session did not re-run `--validate-only` and did not relaunch Isaac.

**VERIFIED after completion.** Historical hashes listed in section 10 still match the required values. The new JSON and log now exist at the resume paths.

## 4. Independent verification of the new JSON

File: `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json`  
SHA-256: `894c46387c86611f5ba0fd659986927fb1266151713128cc506c729ad2d0a4e4`

| check | result |
|-------|--------|
| eight new records ids 8–15 | **VERIFIED.** `ran_ids` `[8, 9, 10, 11, 12, 13, 14, 15]` |
| preserved records ids 0–7 match historical N1 JSON | **VERIFIED.** Each of ids 0–7 is identical to `robot/reports/data/phase7_n1_perception.json` |
| combined 16 unique ids, no duplicates | **VERIFIED.** ids `[0..15]`, 16 unique |
| poses match `robot/reports/data/phase7_set1_config.json` | **VERIFIED.** `jack_shift_mm`, `jack_rot_deg`, `grasp_shift_mm`, `grasp_rot_deg` match for all 16 ids |
| scoring is ADR 0005 as stored by the runner | **VERIFIED.** See below |
| `complete` / `n` / `successes` | **MEASURED.** `complete: true`, `n: 16`, `successes: 0`, `success_fraction: 0.0` |
| resume metadata | **VERIFIED.** `preserved_source` is the historical N1 file; `preserved_ids` 0–7 |

**VERIFIED.** Trials that exhausted the search and then scored, ids 5–9, store `depth_ok`, `centre_ok`, `held_ok`, `safe_ok`, and `success`. Recomputing ADR 0005 from `tip_before_hold_mm`, `tip_after_hold_mm`, `penetration_mm`, and `aborted` reproduces those stored flags. For ids 8 and 9: depth, centre, and hold all fail; `safe_ok` is true; `success` is false; reason `success_definition`. The live runner `score()` text is the ADR 0005 test: post-hold depth ≥ 14.0 mm, `|up|` and `|lateral|` ≤ 0.5 mm, hold backup ≤ 1.0 mm with depth still ≥ 14.0 mm, supervisor never aborted, penetration ≤ 0.1 mm.

**VERIFIED.** Trials that aborted, including new ids 10–15, follow the runner `fail()` path: `success: false`, stored reason equal to the abort reason, and no ADR flag fields. That is the unchanged runner record, not a rewritten score.

## 5. Trial-by-trial results, ids 8–15

All eight new trials completed. None is incomplete. None succeeded.

M1 and P1b were valid on both looks for every new trial. Aim source was `same_image` on every new trial.

| id | success | reason | probes | entered | penetration mm | aborted | notes |
|----|---------|--------|--------|---------|----------------|---------|-------|
| 8 | false | `success_definition` | 856 | false | 0.0 | false | hold tip ≈ `[2.303, -0.154, -6.270]` mm |
| 9 | false | `success_definition` | 856 | false | 0.0 | false | hold tip ≈ `[1.221, -0.209, -6.224]` mm |
| 10 | false | `penetration_0.108_mm` | — | — | 0.108004 | true | abort before any probe; no near-face diagnostic line |
| 11 | false | `tracking` | 1 | true | 0.000659 | true | entered on probe 1; seat aborted |
| 12 | false | `penetration_0.101_mm` | 291 | — | 0.101198 | true | search abort after probe 291 |
| 13 | false | `penetration_0.112_mm` | 18 | — | 0.112028 | true | probe 18 contact 0.112 mm, then abort |
| 14 | false | `tracking` | 1 | true | 0.002644 | true | entered on probe 1; seat aborted |
| 15 | false | `penetration_0.104_mm` | 411 | — | 0.103893 | true | search abort after probe 411 |

**MEASURED.** New trials: completed 8, success 0, fail 8, incomplete 0. New-trial rate **0 / 8**.

### 5.1 Trial 8

**OBSERVED.** look1/look2 valid. Near-face true tip `[0.679, -0.126, -1.274]` mm, tilt 4.395°, axis error 0.825°. Probe 1 stalled and trimmed. Later logged probes mostly stalled near the face; some contacts stayed at or below 0.088 mm. Last logged stall count 1699 at probe 850. Search ended at probe 856 without entry.

**MEASURED.** `stalls: 1711`. Post-hold tip `[2.303215, -0.154034, -6.270412]` mm. Depth, centre, and hold failed. Penetration 0.0 mm. Supervisor did not abort.

This resume executed frozen trial 8 from the start. It does not continue the cancelled historical trial-8 fragment.

### 5.2 Trial 9

**OBSERVED.** look1/look2 valid. Near-face true tip `[-0.508, -0.021, -1.265]` mm, tilt 2.584°, axis error 1.952°. Probe 1 stalled and trimmed. Logged search stayed outside the jack. Last logged stall count 1699 at probe 850. Ended at probe 856, entered false.

**MEASURED.** `stalls: 1711`. Post-hold tip `[1.220863, -0.208914, -6.224201]` mm. Depth, centre, and hold failed. Penetration 0.0 mm. Supervisor did not abort.

### 5.3 Trial 10

**OBSERVED.** look1, corr1, look2, and corr2 printed. No `near` line and no probe line followed. The next trial line is `trial 10 success False reason penetration_0.108_mm`.

**MEASURED.** True tip at abort `[0.246394, 0.586256, -0.376000]` mm. Penetration 0.108004 mm. `plug_tilt_near_deg` and `axis_err_deg` are null, which matches an abort before the near-face diagnostic print.

**UNKNOWN.** The live log does not print which `goto` step raised the penetration abort. The runner records the near-face move only after that move succeeds, so the abort occurred before a completed near-face diagnostic. The exact interpolation sample is not stored.

### 5.4 Trial 11

**OBSERVED.** Near-face true tip `[0.493, 0.239, -2.556]` mm, tilt 0.932°, axis error 2.174°. Probe 1 `push ok entered`, tip `[-0.614]` mm depth in the printed true-tip line, trim true. Seat then `{'status': 'abort', 'reason': 'tracking'}`.

**MEASURED.** `entered: true`, `probes: 1`. Abort tip `[0.579236, 0.100205, -0.011190]` mm. Penetration 0.000659 mm. Depth after abort is still about 0 mm, far short of 14 mm.

### 5.5 Trial 12

**OBSERVED.** Near-face true tip `[-0.418, 0.373, -0.991]` mm, tilt 1.926°, axis error 0.420°. Probe 1 stalled with penetration 0.033 mm and trim true. Search continued with stalls and some sub-budget contacts. Last logged probe 275, stall count 549. Then `goto abort penetration_0.101_mm s -0.57 pen 0.101`.

**MEASURED.** `probes: 291`. Abort tip `[0.393398, 1.000139, -0.109126]` mm. Penetration 0.101198 mm.

**UNKNOWN.** Probes after 275 are not printed unless they are multiples of 25 or abort. The exact probe-loop motion that raised the 0.101 mm abort is not fully logged.

### 5.6 Trial 13

**OBSERVED.** Near-face true tip `[-0.093, 0.289, -0.599]` mm, tilt 1.322°, axis error 0.434°. Probes 1–17 stalled. Probe 18 `push stall probe_contact_0.112`, true tip `[-0.135, -0.105, -0.041]` mm, penetration 0.112 mm. Then `goto abort penetration_0.112_mm`.

**MEASURED.** `probes: 18`. Abort tip `[-0.134658, -0.104863, -0.040751]` mm. Penetration 0.112028 mm.

### 5.7 Trial 14

**OBSERVED.** Near-face true tip `[1.027, 0.009, -2.886]` mm, tilt 2.509°, axis error 1.644°. Probe 1 entered, trim true. Seat aborted `tracking`.

**MEASURED.** `entered: true`, `probes: 1`. Abort tip `[0.654185, 0.064992, -0.209176]` mm. Penetration 0.002644 mm.

### 5.8 Trial 15

**OBSERVED.** Near-face true tip `[-0.756, 0.344, -0.743]` mm, tilt 3.628°, axis error 2.388°. Probe 1 stalled and trimmed. Search continued. Last logged probe 400, stall count 799. Then `goto abort penetration_0.104_mm s 0.378 pen 0.104`.

**MEASURED.** `probes: 411`. Abort tip `[0.049929, -0.191475, -0.293375]` mm. Penetration 0.103893 mm.

**UNKNOWN.** Motions between logged probe 400 and stored probe 411 are not printed.

## 6. Combined 16-trial N1 result

Completed trials only. Incomplete trials: **0**.

| id | source | success | reason | probes |
|----|--------|---------|--------|--------|
| 0 | preserved historical | false | `penetration_0.100_mm` | 84 |
| 1 | preserved historical | false | `tracking` | — |
| 2 | preserved historical | false | `penetration_0.112_mm` | — |
| 3 | preserved historical | false | `tracking` | 2 |
| 4 | preserved historical | false | `penetration_0.103_mm` | 328 |
| 5 | preserved historical | false | `success_definition` | 856 |
| 6 | preserved historical | false | `success_definition` | 856 |
| 7 | preserved historical | false | `success_definition` | 856 |
| 8 | this resume | false | `success_definition` | 856 |
| 9 | this resume | false | `success_definition` | 856 |
| 10 | this resume | false | `penetration_0.108_mm` | — |
| 11 | this resume | false | `tracking` | 1 |
| 12 | this resume | false | `penetration_0.101_mm` | 291 |
| 13 | this resume | false | `penetration_0.112_mm` | 18 |
| 14 | this resume | false | `tracking` | 1 |
| 15 | this resume | false | `penetration_0.104_mm` | 411 |

**MEASURED.** Combined scripted N1 perception-in-the-loop set-1 rate: **0 / 16**. Success fraction 0.0.

Failure classes on the 16 completed trials:

| class | count | ids |
|-------|-------|-----|
| penetration abort | 7 | 0, 2, 4, 10, 12, 13, 15 |
| tracking abort | 4 | 1, 3, 11, 14 |
| search budget exhausted, `success_definition` | 5 | 5, 6, 7, 8, 9 |

**ASSUMED.** A 0 / 16 count on this one frozen simulation set is a recorded measurement, not a robustness claim and not a sim-to-real result.

## 7. Failure analysis from logs

**OBSERVED.** Two repeated patterns appear in the new trials.

1. **Face search without seating.** Trials 8 and 9 reached the 856-probe budget, never entered, and held with the tip still about 6 mm outside the port. Logged pushes are almost all `probe_stall`. Occasional `probe_contact_*` values stayed within the 0.1 mm abort budget, so the supervisor did not abort. After hold, ADR 0005 depth, centre, and hold all failed.

2. **Contact or tracking abort.** Trial 10 aborted on penetration 0.108 mm before probing. Trials 12, 13, and 15 aborted on penetration 0.101–0.112 mm during search. Trials 11 and 14 entered on the first probe, then aborted `tracking` during seat, with the true tip still near depth 0 mm.

**OBSERVED.** No new trial printed an invalid M1 or P1b look. Failures in this resume are not missing detections.

**OBSERVED.** After probe 45 the runner prints every 25th probe, plus abort lines. Unprinted probes still count toward the stored `probes` field.

## 8. Supervisor interventions

**OBSERVED / MEASURED.**

| id | supervisor abort | abort reason | other logged interventions |
|----|------------------|--------------|----------------------------|
| 8 | no | — | probe 1 trim true; later logged probes trim false |
| 9 | no | — | probe 1 trim true; later logged probes trim false |
| 10 | yes | `penetration_0.108_mm` | abort before probing |
| 11 | yes | `tracking` | probe 1 trim true; seat abort |
| 12 | yes | `penetration_0.101_mm` | probe 1 trim true; `goto abort` |
| 13 | yes | `penetration_0.112_mm` | probe 1 trim true; probe 18 contact 0.112; `goto abort` |
| 14 | yes | `tracking` | probe 1 trim true; seat abort |
| 15 | yes | `penetration_0.104_mm` | probe 1 trim true; `goto abort` |

The 0.1 mm penetration budget was not raised. Trials whose stored penetration exceeded 0.1 mm were scored as failures by the runner.

## 9. Incomplete trials

**MEASURED.** None. All eight resume ids have stored completed rows. No trial was interrupted. No unfinished trial is counted as a failure.

The earlier cancelled historical trial-8 fragment remains unscored in the historical log and was not copied into the new JSON as a completed row. The completed trial 8 row in the resume JSON is the new execution.

## 10. Output paths

| artifact | path |
|----------|------|
| combined resume JSON | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json` |
| full captured stdout | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.log` |
| per-trial logs | `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_trial_08.log` … `_15.log` |
| start timestamp | `experiments/2026-12-20-phase7-set1/results/phase7_n1_resume_started_at.txt` |
| finish timestamp | `experiments/2026-12-20-phase7-set1/results/phase7_n1_resume_finished_at.txt` |
| exit code | `experiments/2026-12-20-phase7-set1/results/phase7_n1_resume_exit_code.txt` |
| this report | `experiments/2026-12-20-phase7-set1/N1_RESUME_EXECUTION_REPORT.md` |

Per-trial logs were split from the captured stdout. Historical logs were not overwritten.

Full captured log SHA-256: `b349fefea0b706f0a15e54d496ada715d5a6300ddda54384ea0fe8f37215da5c`

## 11. Historical integrity

**VERIFIED after the run.** Required hashes unchanged:

| file | SHA-256 |
|------|---------|
| `robot/reports/data/phase7_n1_perception.json` | `1208eb665d16ca8623a2fb5e92ba1b0d7fc965e0f1660134f0201df230f5c5bf` |
| `robot/reports/data/phase7_set1_config.json` | `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1` |
| `robot/reports/data/phase7_oracle.json` | `690d0ec9ea2e6e0a65f3b37eb614d0bc84553ffa12014cc217f778e4c57de46d` |
| `robot/reports/data/phase7_policy_perception.json` | `f245e4d63c7882bcfa2803a7652d4a3afb33ee23bc72d01640f9bdb5d680a39b` |
| `simulation/isaac/output/phase7_n1_perception.log` | `95b4d29cc3898dfdbcdc3b5a6f5ce73ccb9349d61b10d70c1e12ce2722a7d455` |

The historical N1 JSON still has `complete: false` and eight trials. The combined 16-trial N1 measurement lives only in the new resume JSON.

## 12. Limitations

- This is a simulation measurement on one frozen 16-trial list. It is not a hardware result and not a sim-to-real claim.
- Scripted N1 **0 / 16** is a perception-in-the-loop score. It is not the oracle teacher score and not the learned perception-in-the-loop score.
- Probe logs are subsampled after probe 45. Some abort details between printed probes are UNKNOWN.
- Trial 10 aborted before a near-face diagnostic line. The exact motion sample is UNKNOWN.
- Detector quality values are stored by the runner. This session did not re-run perception.
- `--validate-only` output from immediately before launch was not recaptured in this monitoring session.
- Phase 7 is not declared complete by this report. `PROJECT_STATUS.md` was left unchanged.
- No robustness claim is made beyond the measured 0 / 16 count on this frozen set.

## 13. Counts returned by this execution

| item | value |
|------|-------|
| run completed | yes |
| exit code | 0 |
| new completed / success / fail / incomplete | 8 / 0 / 8 / 0 |
| combined completed trials | 16 |
| combined N1 rate | **0 / 16** |
| historical hash check | all five required hashes match |
