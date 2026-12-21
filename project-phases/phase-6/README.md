# Phase 6: Isaac Lab learned insertion (complete 2026-12-19)

Goal: learn the final near-face alignment and insertion in simulation. The policy starts near the jack face. Coarse approach stays the Phase 5 scripted path.

**Exit criteria (met in simulation):** a training run whose metrics come from that run, plus an evaluation script. Contract: [ADR 0006](docs/decisions/0006-rl-insertion-contract.md). Success definition: [ADR 0005](docs/decisions/0005-baseline-insertion-contract.md).

Every number below is a **simulation** result (Isaac Sim 5.1.0, Isaac Lab 2.3.0, RTX 4050 Laptop 6 GB). True Isaac poses score ADR 0005. Oracle evaluations used the true tip. The perception evaluation fed the policy the perceived tip.

## Findings

| Item | Result | Label |
|------|--------|-------|
| Action set | Three port-frame Cartesian deltas (up, lateral, depth). Euclidean step capped at 1 mm. Approach locked. Roll is not an independent command. Every command still passes the Phase 5 safety supervisor. | MEASUREMENT (`near_face_reach.json`) and decision |
| First PPO runs | Oracle PPO `insert_oracle_v0` and `insert_oracle_v1`, aligned start: **0 / 4**. | MEASUREMENT |
| Aligned clone | Behavior clone `insert_oracle_v2` of scripted depth `[0, 0, 1]`: **4 / 4** on the aligned start. On the frozen offsets that clone scored **1 / 6**. | MEASUREMENT |
| Scripted teacher | Outside-only one-shot teacher `v8`: **6 / 6** on the frozen oracle offsets. This is a scripted controller. | MEASUREMENT |
| Best learned oracle policy | `insert_oracle_v12` round 0: **5 / 6** on the frozen offsets. Rounds 1, 2, and 3 scored **4 / 6**, **2 / 6**, and **3 / 6**. The miss was the aligned start, which aborted at the face. Later clones `v13` and `v14` each scored **1 / 6**. | MEASUREMENT |
| Perception-in-the-loop | Same checkpoint, perceived approach to align depth −6 mm, then the policy. Frozen Phase 5 jack shifts: **0 / 8**. Four trials aborted on penetration. Four trials used the 80-step budget with the tip still outside the seat. GPU **1717 MiB**. | MEASUREMENT |
| Phase 5 comparison | Scripted N1 with perception in the loop remains **1 / 8**. The learned perception score is below that baseline. | MEASUREMENT |
| GUI playback | Isaac Lab window of the same checkpoint on the +0.8 mm up offset aborted, penetration 1.701 mm. Visual record only. The headless oracle score for that offset stays with the **5 / 6** evaluation. | MEASUREMENT |

**Conclusion:** Phase 6 is closed. The best learned oracle offset score is **5 / 6**. The learned perception-in-the-loop score is **0 / 8**. The Phase 5 baseline remains **1 / 8**. No sim-to-real claim is made. Phase 7 stays closed.

Later trial, kept in this folder: [phase 6-clone](phase-6-clone/README.md). Parallel PPO scored **0 / 6** on the same frozen offsets and **0 / 16** on frozen set-1 oracle aiming. That checkpoint is not kept. The recorded Phase 6 scores above stay unchanged.

## Contents

| Path | What |
|------|------|
| `docs/decisions/0006-…` | Learned insertion contract, action set, and measured scores |
| `docs/decisions/0005-…` | ADR 0005 success definition used for every scored trial |
| `simulation/isaac/insert_env.py` | Oracle near-face insertion environment |
| `simulation/isaac/train_insert_*.py`, `eval_insert_*.py`, `check_insert_*.py`, `diagnose_*.py` | Training, evaluation, teacher checks, and diagnostics |
| `simulation/isaac/eval_insert_policy_perception.py` | Perception-in-the-loop evaluation of the learned policy |
| `simulation/isaac/view_insert_policy.py` | Isaac Lab GUI playback |
| `simulation/isaac/gravity_ff.py`, `safety_supervisor.py` | Gravity bias and safety checks used by the runners |
| `scripts/ik_solver.py`, `scripts/check_fk.py` | IK and URDF FK used by the runners |
| `perception/` | M1 and P1b code used by the perception evaluation. Weights are kept local. |
| `robot/reports/data/` | Measured JSON, configs written before runs, the frozen trial list, the Phase 5 **1 / 8** trial record, and the calibration / fixture / scene-check JSON the runners read |
| `phase-6-clone/` | Later parallel-environment trial. Offsets **0 / 6**. Set-1 oracle **0 / 16**. Checkpoint not kept. |

## Kept local

The public folder holds the findings, runners, and measured JSON. These artifacts stay on the local machine, same policy as Phase 5:

- Policy checkpoints under `simulation/isaac/output/rl/`, including `insert_oracle_v12/model_round_0.pt`
- P1b and M3 weights, and the Phase 4 dataset images
- Kit STL meshes and Isaac USD scenes
- Smoke JSON, logs, video, the GUI screenshot, and the mission dashboard

## Reproducing

Use this folder as the working tree. First build the Phase 4 scene ([Phase 4](../phase-4/README.md)): URDF at `simulation/isaac/output/rj45_arm.urdf`, scene at `simulation/isaac/usd/rj45_scene.usd`. Retrain the perception weights with the Phase 4 scripts. Retrain or restore the local checkpoint `simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt`. Then:

```bash
ISAAC=~/isaacsim-511-env/bin/python
URDF=simulation/isaac/output/rj45_arm.urdf
$ISAAC simulation/isaac/eval_insert_v12.py
$ISAAC simulation/isaac/eval_insert_policy_perception.py $URDF
```

Do not change `insert_policy_perception_config.json` or `insertion_trial_config.json` after seeing results. The policy outputs bounded Cartesian deltas. The safety supervisor still gates every command. The language layer is outside this phase and never outputs raw PWM.
