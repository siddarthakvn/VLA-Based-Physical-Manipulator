# Phase 4: visual perception and connector/socket localization (complete 2026-12-18)

Goal: a calibrated gripper camera, plus detection and pose of the RJ45 socket and the held plug in the robot frames, chosen only **after** evaluation against ground truth.

**Exit criteria (met in simulation):**
- a calibration procedure (simulated, and written for the real IMX219);
- a localization check with labelled error against ground truth on a held-out test set;
- the model choice recorded after evaluation ([ADR 0004](docs/decisions/0004-perception-contract-rj45-localization.md)).

Every number below is a **simulation** result (Isaac Sim 5.1.0 renders, RTX 4050 Laptop 6 GB), scored against exact simulated poses. The real camera has not been used yet. Targets were fixed in ADR 0004 before the test split was run, and each test split was run once.

## Findings

| Item | Result | Label |
|------|--------|-------|
| Camera calibration | Two stages: lens intrinsics off the arm (40 views), then hand-eye on the arm (Park, then a joint least-squares refinement). Focal error −0.05 %, principal point ≤ 0.24 px; hand-eye 0.28 mm, 0.065°. On-arm-only lens calibration missed the target, because the gripper hides 31 % of the image. | MEASUREMENT (simulation) |
| Dataset | 1,700 images at 640 × 480 (train / validation / test = 1,200 / 200 / 300). Randomized: jack ±10 mm, ±5°; grasp ±2 mm, ±5°; camera mount ±1 mm, ±1°; lighting; colours. Not published (contains kit-mesh renders); regenerate with `generate_dataset.py`. | DEFINITION + ASSUMPTION (ranges) |
| Socket, chosen: M1 ArUco marker | 16 mm marker 22 mm above the jack, with edge-refined corners. 99.3 % detected, no false detections. Camera-frame 95th percentiles 0.25 / 0.22 / 1.85 mm (up / lateral / depth): meets the targets. | MEASUREMENT (simulation) |
| Socket tilt | 7.0° at the 95th percentile against a 2° target; roll 0.49°. A 16 mm square at about 150 mm cannot resolve tilt. | MEASUREMENT; target **missed** |
| Marker corner bias | OpenCV sub-pixel corners sat 0.76 px inside the true ones (blur and gamma), giving a +2.2 mm depth bias. Fitting the edges at the 50 % crossing in linearised brightness fixed most of it (residual −0.17 px). | MEASUREMENT |
| Socket, markerless | Classical edge fit: 0.4 % detected under the no-false-detection gate. Small learned keypoint network: 12 % false detections and 13.5 mm depth error at the 95th percentile. The plug hides the opening's lower half on approach. | MEASUREMENT; not chosen |
| Held plug, chosen: P1b learned corners | Top-face corners from a small network trained from scratch (about 9 min), then a MAP pose. Camera frame: median 0.42 / 0.22 mm, 95th percentile 1.13 / 0.60 mm (up / lateral). Classical edge tracking failed (6 mm). | MEASUREMENT; 0.5 mm target **missed** |
| Plug tip in the jack frame | Same image, near contact: 1.07 / 0.75 mm (95th percentile), against 2.25 / 2.11 mm when assuming the nominal grasp. Far from the jack, the tilt error dominates (3–4 mm). | MEASUREMENT (simulation) |
| Failure modes | 27 items: calibration, dataset, socket, plug, integration | [PHASE4_FAILURE_MODES.md](robot/reports/PHASE4_FAILURE_MODES.md) |

**Main lesson for Phase 5:** perception gets the plug to within about 1 mm of the jack axis near contact, but the RJ45 clearance is about ±0.11 mm, so insertion still needs compliance, chamfer guidance or a local search. Measuring plug and jack in the same image matters: it cancels the camera-mount and hand-eye errors, which otherwise add about 2 mm.

![Socket localization comparison](robot/reports/figures/localization_eval.png)

![Plug tip relative to the jack, by distance](robot/reports/figures/plug_to_port_eval.png)

## Contents

| Path | What |
|------|------|
| `simulation/isaac/calibrate_camera.py` | Two-stage camera calibration in simulation, compared with the true values |
| `simulation/isaac/generate_dataset.py` | Randomized gripper-camera dataset with exact poses and keypoint visibility |
| `simulation/isaac/build_scene.py` | Phase 3 scene, now with a taller plate carrying the ArUco marker |
| `scripts/rj45_fixture_design.py` | Fixture design; plate height above the jack raised to 31 mm for the marker |
| `perception/` | Localizers (M1, M2, M3, P1a, P1b) and the evaluation scripts |
| `docs/decisions/0004-…` | Perception contract, targets, results and decisions |
| `docs/procedures/camera_calibration_imx219.md` | Calibration checklist for the real camera (not yet run) |
| `robot/reports/data/` | Calibration, dataset summary, test-split evaluations (per image), training curves |
| `robot/reports/figures/` | Calibration, dataset samples, evaluation plots |

## Reproducing

Follow [Phase 3 Reproducing](../phase-3/README.md#reproducing) to build the scene, but use this phase's `build_scene.py` and `rj45_fixture_design.py`. Expand the URDF into the repo (`simulation/isaac/output/rj45_arm.urdf`, which `perception/common.py` reads). Then, from the repo root:

```bash
ISAAC=~/isaacsim-511-env/bin/python
URDF=simulation/isaac/output/rj45_arm.urdf
$ISAAC simulation/isaac/calibrate_camera.py $URDF          # about 30 s
$ISAAC simulation/isaac/generate_dataset.py $URDF          # about 6 min, 244 MB
$ISAAC perception/keypoint_net.py train port               # M3, about 9 min on the GPU
$ISAAC perception/keypoint_net.py train plug               # P1b, about 9 min
$ISAAC perception/evaluate.py --split test                 # socket
$ISAAC perception/evaluate_plug.py --split test            # plug and plug-to-jack
```

Network weights and training are seeded but not bit-reproducible across GPUs. Only one training run per network was made.

No insertion controller, visual servoing, servo/PWM, voice, RL, MoveIt or ros2_control code exists in this phase by design. Perception outputs poses only; it never moves the arm. The language/VLA layer never outputs raw PWM.
