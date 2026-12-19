# Phase 5: conventional IK and baseline insertion (complete 2026-12-19)

Goal: a scripted coarse approach and fine insertion in simulation, with a written success definition. No learned insertion policy.

**Exit criteria (met in simulation):** one simulated insertion baseline scored against [ADR 0005](docs/decisions/0005-baseline-insertion-contract.md).

Every number below is a **simulation** result (Isaac Sim 5.1.0, RTX 4050 Laptop 6 GB). True Isaac poses score the trials. Online aiming used perception estimates only.

## Findings

| Item | Result | Label |
|------|--------|-------|
| Gravity feed-forward | Uncompensated pre-insert hold: tip 5.73 mm low. Iterative joint bias brings free holds to ≤ 0.014 mm. Slow stream with bias ends 0.24 mm off. | MEASUREMENT |
| Coarse approach | Displaced jack, open loop: 10.0 mm miss. With M1: 1.24 mm residual, matching 2.83° tilt over the 25 mm stand-off. | MEASUREMENT |
| Near-face choice | Oracle jack, six written offsets: N1 search 2/6, N2 compliance 1/6. Chosen method: **N1**. | MEASUREMENT |
| Perception-in-the-loop baseline | Frozen eight jack translations, M1 + P1b same-image aiming, N1: **1 / 8**. Only trial 7 seated (tip −0.021 / 0.089 / 14.963 mm). | MEASUREMENT |
| Failure modes | Face contact and the 0.1 mm penetration abort dominate. Trial 3 used all 856 probes without entry. | [PHASE5_FAILURE_MODES.md](robot/reports/PHASE5_FAILURE_MODES.md) |

**Conclusion:** this scripted baseline is recorded and is not a reliable inserter. Phase 6 may try to beat **1 / 8** under the same success definition.

![Gravity feed-forward](robot/reports/figures/gravity_ff.png)

![Coarse approach, displaced jack, perception](robot/reports/figures/coarse_approach_displaced_perception.png)

## Contents

| Path | What |
|------|------|
| `simulation/isaac/gravity_ff.py`, `check_gravity_ff.py` | Joint-bias gravity compensation and the measured check |
| `simulation/isaac/safety_supervisor.py` | Joint, step, workspace and penetration checks |
| `simulation/isaac/check_coarse_approach.py` | M1 coarse approach |
| `simulation/isaac/check_near_face.py` | Oracle N1 vs N2 comparison |
| `simulation/isaac/check_insertion_trials.py` | Frozen perception-in-the-loop trials |
| `scripts/ik_solver.py`, `scripts/check_fk.py` | IK and URDF FK used by the runners |
| `perception/` | M1 and P1b code used online. Weights are not published. |
| `docs/decisions/0005-…` | Insertion contract, success definition, N1 choice, step 5 rate |
| `robot/reports/data/` | Measured JSON results, the frozen trial list, and the Phase 4 calibration / fixture / scene-check JSON the runners read |
| `robot/reports/figures/` | Gravity and coarse-approach plots |

## Not published

- P1b weights (`p1_keypoints.pt`, about 7.6 MB) and the Phase 4 dataset (about 244 MB). The dataset images are renders of the kit meshes, and those meshes stay out of git. Retrain with the Phase 4 scripts, or keep the local `simulation/isaac/output/models/` files.
- Isaac USD scenes and kit STL meshes.
- Smoke JSON, logs, video, and the mission dashboard.

## Reproducing

Use this folder as the working tree, and first build the Phase 4 scene ([Phase 4](../phase-4/README.md)): URDF at `simulation/isaac/output/rj45_arm.urdf`, scene at `simulation/isaac/usd/rj45_scene.usd`. Retrain P1b from the Phase 4 dataset, then put the weights at `simulation/isaac/output/models/p1_keypoints.pt`. Then:

```bash
ISAAC=~/isaacsim-511-env/bin/python
URDF=simulation/isaac/output/rj45_arm.urdf
$ISAAC simulation/isaac/check_gravity_ff.py $URDF
$ISAAC simulation/isaac/check_coarse_approach.py $URDF
$ISAAC simulation/isaac/check_near_face.py $URDF
$ISAAC simulation/isaac/check_insertion_trials.py $URDF
```

The scored eight-trial run took about 88 min. Do not change `insertion_trial_config.json` after seeing results.

No RL, MoveIt, ros2_control, servo/PWM, or voice code is part of this phase. Perception outputs poses only. The language layer never outputs raw PWM.
