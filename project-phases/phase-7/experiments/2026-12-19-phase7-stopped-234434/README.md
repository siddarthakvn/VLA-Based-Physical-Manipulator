# Phase 7 set 1 — cancelled experiment snapshot

**Snapshot time:** 2026-12-19 23:44:34 IST  
**Snapshot path:** `experiments/2026-12-19-phase7-stopped-234434/`  
**Git HEAD at snapshot:** see `git/HEAD.txt`

This directory is a **copy**. Original Phase 6 and Phase 7 files were left in place.

## Why this snapshot exists

The user stopped the Phase 7 robustness experiment and asked for a Phase 6 technical investigation. Phase 7 scoring did not finish. This snapshot preserves the cancelled run and the Phase 6 records used as the comparison baseline.

Phase 6 scores and Phase 7 scores stay separate.

## Cancelled experiment

- Contract: ADR 0007, copied here as `adrs/0007-domain-randomization-contract.md`
- Frozen list: `configs/phase7_set1_config.json` (seed `20261220`, 16 trials). Not edited.
- Eval definition: `configs/phase7_set1_eval_config.json`
- Experiment file at the time of the snapshot: `EXPERIMENT.md` (Results section still said "not run"; later measured files exist in `reports/`)

### Completed scored Phase 7 files (MEASUREMENT, simulation)

| File | Status | Count |
|------|--------|-------|
| `reports/phase7_oracle.json` | complete | teacher **0 / 16**, learned oracle **0 / 16** |
| `reports/phase7_policy_perception.json` | complete | learned perception-in-the-loop **0 / 16** |
| `reports/phase7_n1_perception.json` | **incomplete** | `complete: false`, `n: 8`, successes **0** |

Smoke reports are in `reports/` and are not scored-set results.

### N1 stop

- Parent record: scored N1 process SIGTERM at 2026-12-19 23:42:11 IST.
- Snapshot check: no `check_phase7` / `eval_phase7` / Isaac compute process.
- Log: `logs/phase7_n1_perception.log`. Trial 7 completed 856 probes. Trial 8 started and the log ends at trial 8 probe 50. Trials 8–15 are NOT RUN / CANCELLED.

## How the completed portion was produced

Commands recorded from the original runners (not re-run for this snapshot):

```text
~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_oracle.py simulation/isaac/output/rj45_arm.urdf
~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_policy_perception.py simulation/isaac/output/rj45_arm.urdf
~/isaacsim-511-env/bin/python -u simulation/isaac/check_phase7_n1.py simulation/isaac/output/rj45_arm.urdf
```

Controllers:

- Scripted N1: `scripts/check_phase7_n1.py`
- Learned perception: checkpoint `checkpoints/model_round_0.pt` (same bytes as `simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt`)
- Oracle teacher: `check_insert_teacher_v8.teacher_action` with true tip
- Learned oracle: same round-0 checkpoint, true tip

Safety supervisor source: `scripts/safety_supervisor.py`. Penetration budget 0.1 mm.

## Phase 6 records kept separate

Copied originals:

- `phase6_originals/insert_teacher_v8.json` — scripted teacher **6 / 6**
- `phase6_originals/insert_eval_v12_offsets.json` — learned oracle round 0 **5 / 6**
- `phase6_originals/insert_policy_perception.json` — learned perception **0 / 8**

Those Phase 6 scores are not Phase 7 results.

## Phase 6 revisit

The investigation report is `experiments/2026-12-19-phase6-revisit/REPORT.md`. That revisit reproduced Phase 6 on new output files. It did not resume Phase 7.

## What this snapshot does not claim

- Phase 7 did not complete.
- No robustness claim.
- No sim-to-real claim.
- N1 `0 / 8` on completed trials is a partial cancelled measurement, not a 16-trial score.
