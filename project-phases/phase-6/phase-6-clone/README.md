# Phase 6-clone: parallel-environment trial (scored 2026-12-21)

This folder sits inside Phase 6. It records the later trial of Isaac Lab parallel environments. The recorded Phase 6 scores stay in the parent folder.

**Contract:** [ADR 0008](docs/decisions/0008-phase6-clone-parallel-envs.md). Success definition: [ADR 0005](docs/decisions/0005-baseline-insertion-contract.md). Penetration budget stays 0.1 mm.

Every number below is a **simulation** result (Isaac Sim 5.1.0, Isaac Lab 2.3.0, RTX 4050 Laptop 6 GB). Oracle aiming used the true tip. These scores are not perception-in-the-loop results.

## Findings

| Item | Result | Label |
|------|--------|-------|
| VRAM smokes | Counts 1, 2, 4, and 8 completed. Process GPU memory after 8 steps was 2176 MiB for each count. Training used 8 environments. | MEASUREMENT |
| Parallel PPO | 400 iterations, 32 steps per environment, seed `20261221`, 8 environments. Elapsed 2598 s. Process GPU memory 2214 MiB. | MEASUREMENT |
| Frozen Phase 6 offsets | **0 / 6**. Recorded Phase 6 learned score stays **5 / 6**. | MEASUREMENT |
| Frozen set-1 oracle | **0 / 16**. Recorded set-1 learned oracle stays **0 / 16**. | MEASUREMENT |
| Keep rule | Keep only if offsets beat **5 / 6** and set-1 oracle beats **0 / 16**. Both comparisons failed. The checkpoint is not kept. | CONCLUSION |

No robustness claim. No sim-to-real claim. Phase 8 stays closed.

## Contents

| Path | What |
|------|------|
| `docs/decisions/0008-…` | Trial contract, VRAM procedure, keep rule, and measured result |
| `experiments/2026-12-21-phase6-clone/EXPERIMENT.md` | Question, baseline, and scored results |
| `simulation/isaac/insert_env_parallel.py` | Parallel copies of the near-face insertion scene |
| `simulation/isaac/check_phase6_clone_vram.py` | Headless VRAM smoke for one environment count |
| `simulation/isaac/train_phase6_clone.py` | PPO from the frozen train config |
| `simulation/isaac/eval_phase6_clone_offsets.py` | Frozen Phase 6 offset evaluation |
| `simulation/isaac/eval_phase6_clone_set1.py` | Frozen set-1 oracle evaluation |
| `simulation/isaac/view_phase6_clone.py` | Isaac Lab GUI playback. Visual only. |
| `robot/reports/data/` | Measured JSON, the train config written before training, and copies of the two frozen lists |

## Kept local

- Policy checkpoint `simulation/isaac/output/rl/phase6_clone/model_final.pt`
- Isaac USD scenes and the generated URDF
- Logs, GUI screenshots, and the mission dashboard

## Reproducing

Use this folder as the working tree. First build the Phase 4 scene: URDF at `simulation/isaac/output/rj45_arm.urdf`, scene at `simulation/isaac/usd/rj45_scene.usd`. Restore or retrain the local checkpoint. Do not edit the frozen offset list or the frozen set-1 list.

```bash
ISAAC=~/isaacsim-511-env/bin/python
URDF=simulation/isaac/output/rj45_arm.urdf
$ISAAC simulation/isaac/eval_phase6_clone_offsets.py
$ISAAC simulation/isaac/eval_phase6_clone_set1.py $URDF
```

The policy outputs bounded Cartesian deltas. The safety supervisor still gates every command. The language layer is outside this trial and never outputs raw PWM.
