# Phase 6-clone parallel-environment trial

## Metadata

- **Experiment ID:** 2026-12-21-phase6-clone
- **Date:** 2026-12-21
- **Engineering phase:** phase 6-clone
- **Contract:** `docs/decisions/0008-phase6-clone-parallel-envs.md`

## Research Question

Does PPO training with many parallel copies of the insertion scene beat the recorded learned scores on the frozen Phase 6 offsets and frozen set-1?

## Hypothesis

**HYPOTHESIS.** More parallel environments will raise the learned oracle scores above **5 / 6** and above **0 / 16**. This was untested when the contract was written. The scored result is in Results.

## Baseline

- Phase 6 learned oracle offsets: **5 / 6** (`insert_eval_v12_offsets.json`, round 0)
- Phase 7 set-1 learned oracle: **0 / 16** (`phase7_oracle.json`)

## Variables

- **Independent:** number of parallel environments, chosen by the written VRAM procedure
- **Dependent:** ADR 0005 successes on each frozen list, scored separately
- **Controlled:** ADR 0005, 0.1 mm penetration budget, safety supervisor, action set, frozen lists

## Experiment Configuration

- Simulation: Isaac Sim 5.1.0, Isaac Lab 2.3.0
- Seed: `20261221`
- Success: ADR 0005
- Keep rule: both lists strictly better than the recorded learned scores

## Metrics

- VRAM MiB and completed env count
- Phase 6 offset successes / 6
- Set-1 oracle successes / 16

## Results

**Status:** scored. Checkpoint not kept.

**MEASUREMENT.** Headless VRAM smokes completed for 1, 2, 4, and 8 environments. Process GPU memory after 8 steps was 2176 MiB for each count. Device memory was 2480, 2483, 2480, and 2483 MiB. All four counts stayed at or below 4500 MiB. The frozen train config chose 8 environments.

**MEASUREMENT.** Parallel PPO ran 400 iterations, 32 steps per environment, seed `20261221`, 8 environments. Elapsed 2598 s. Process GPU memory 2214 MiB. Checkpoint: `simulation/isaac/output/rl/phase6_clone/model_final.pt`. Training reward is not an insertion score.

**MEASUREMENT.** Frozen Phase 6 offsets, oracle aiming, ADR 0005: **0 / 6**. Five episodes aborted with penetration above 0.1 mm. One episode timed out. Report: `robot/reports/data/phase6_clone_eval_offsets.json`.

**MEASUREMENT.** Frozen set-1, oracle aiming, true poses: **0 / 16**. No trial reached tip depth 14 mm. Report: `robot/reports/data/phase6_clone_eval_set1.json`. This is not a perception score.

**CONCLUSION.** The keep rule required offsets greater than **5 / 6** and set-1 oracle greater than **0 / 16**. Both comparisons failed. The new checkpoint is discarded as a replacement. Recorded Phase 6 learned oracle offsets stay **5 / 6**. Recorded set-1 learned oracle stays **0 / 16**. No robustness claim. No sim-to-real claim. Phase 8 stays closed.
