# Phase 4 failure modes: camera calibration, socket and held-plug localization

**Date:** 2026-12-18  
**Scope:**
- `simulation/isaac/calibrate_camera.py`
- `simulation/isaac/generate_dataset.py`
- the marker on the fixture (`build_scene.py`)
- `perception/` (`common.py`, `localizers.py`, `keypoint_net.py`, `evaluate.py`, `evaluate_plug.py`)
- the real-camera procedure `docs/procedures/camera_calibration_imx219.md`

**Purpose:** a Phase 4 exit record. It lists where perception can be wrong, how much that matters, and when each item gets fixed. Every number is a **simulation** result (Isaac Sim 5.1.0 renders of the Phase 3 scene), scored against exact simulated ground truth on held-out data. Nothing has been measured with the real IMX219. Phase 2 and Phase 3 failure modes still apply.

"Effect" is what goes wrong downstream if the item is ignored.

## 1. Camera and calibration

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| C1 | The simulated camera is an ideal pinhole: no lens distortion, noise, motion blur, rolling shutter, auto-exposure or ISP sharpening. The 77° diagonal field of view of the IMX219 module is an **ASSUMPTION** (f = 2.888 mm, fx = fy = 503.16 px at 640 × 480). | **FACT** (model) / ASSUMPTION | Calibration and localization accuracy are optimistic. The edge-based marker fix (S3) depends on the edge profile, which a real ISP changes. | Run the real procedure; re-measure every Phase 4 number on real images before relying on it. |
| C2 | Isaac reports cx, cy = 320, 240, while OpenCV's pixel-centre convention gives 319.5, 239.5 for the same camera. | **FACT** | A silent 0.5 px offset if the two conventions are mixed. | Handled (`K_true = K_isaac − 0.5`); keep one convention in any new code. |
| C3 | The calibrated principal point is (319.26, 239.32) against the true (319.5, 239.5). | **MEASUREMENT** | Shows up as a constant 0.25 px shift in every image (seen on the marker corners). Inside the 2 px target. | Left in the error budget. |
| C4 | The open gripper hides 11 % of the image and the closed grasp 31 % (the lower half). Lens calibration from on-arm views alone missed the target (+0.9 % focal, 2.4 px cy). | **MEASUREMENT** | Calibrating only on the arm biases the intrinsics. | The two-stage procedure is required: lens off the arm, then hand-eye on the arm. |
| C5 | Hand-eye in simulation: 0.28 mm, 0.065°. The dataset then injects a ±1 mm, ±1° camera-mount residual (**ASSUMPTION**: a mount that shifts after calibration). | MEASUREMENT / ASSUMPTION | Base-frame socket error is about 2 mm (S2), and the absolute plug estimate is worse than the jaw tolerance (P3). | Measure the real mount repeatability; re-run hand-eye after any bracket change; prefer the same-image relative measurement (R1). |
| C6 | The real IMX219 procedure has not been run (no Raspberry Pi yet). Sensor-mode scaling (1640 × 1232 binned to 640 × 480), focus lock and print accuracy of the board are unverified. | **FACT** | The real intrinsics and hand-eye are unknown. | Run the procedure when the Pi arrives (camera only, no motors). |

## 2. Synthetic dataset

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| D1 | Renders are clean: no sensor noise model, compression, dust or cable clutter. Plug and jack are idealised boxes; the plug is an opaque light-blue box, unlike a real translucent plug with gold contacts. | **FACT** (model) | Learned models (M3, P1b) may not transfer. This is the largest sim-to-real risk in this phase. | Before any real use: real images with measured poses, or domain randomization of textures and noise, then re-evaluate. |
| D2 | The randomization ranges are **ASSUMPTION**: jack ±5/10/10 mm and ±2/5/5°; grasp ±1/0.3/2 mm and ±3/3/5°; mount ±1 mm and ±1°. | ASSUMPTION | Several methods depend on these ranges: the M2 search box, the grasp prior (P1a, P1b-MAP), the fixed P1b crop, and the training distribution. Real errors outside them are untested. | Measure the real jack placement, grasp and mount scatter; widen the ranges and re-test. |
| D3 | The arm is placed kinematically (gravity off, positions set). Phase 3 measured 5.73 mm of gravity sag at pre-insert (Phase 3 V2). | **FACT** | Real views come from a sagged arm, so the FK-based prior and the crop centres are off by several mm more than in the dataset. | Phase 5: include sag in the prior (feed-forward) or widen the search; re-generate views with the sag model. |
| D4 | One fixture design, one port, one marker placement (DEFINITION), white plate. Lighting and colours are randomized in the generator but not listed in `dataset_summary.json`. | **FACT** | No test of multiple ports, other plates or a cluttered background. The summary under-reports the randomization (documentation gap). | Phase 8 (multiple ports); add the lighting and colour ranges to the summary when the dataset is next regenerated. |
| D5 | 1,700 images, one generation seed per split, one training run per network. | **FACT** | No variance across training runs; learned-model numbers carry unmeasured run-to-run spread. | Repeat training with several seeds if a learned model becomes load-bearing. |

## 3. Socket localization (M1 chosen)

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| S1 | **Tilt is unresolved.** M1's rotation error is 7.0° at the 95th percentile; the target is 2°. Roll is 0.49°. A 16 mm square at about 150 mm changes by only about 0.5 px for 5° of tilt. The nominal prior (6.3°) is no better. | **MEASUREMENT** | The jack's axis direction is uncertain, which tilts the approach. It also multiplies into the plug-to-port offset far from the jack (R2). | Options, none chosen: a larger marker or two markers around the jack; multi-view fusion along the approach; a tilt-tolerant Phase 5 insertion (chamfer tolerance TBD). |
| S2 | Base-frame errors are 2.03 / 2.05 / 2.28 mm (95th percentile, up / lateral / depth), dominated by the injected mount residual (C5). Camera-frame errors are 0.25 / 0.22 / 1.85 mm. | **MEASUREMENT** | A base-frame jack target alone is not good enough to approach the jack. | Use the same-image plug-to-port offset (R1). |
| S3 | Blur and gamma pull the marker's corners inward. OpenCV sub-pixel corners were 0.76 px short, a +2.2 mm depth bias. The edge-refinement fix assumes symmetric blur and a display gamma of 2.2 (a standard value, not tuned). The residual is −0.17 px, about a 0.37 mm median depth bias. | **MEASUREMENT** / ASSUMPTION | A real camera's gamma curve, sharpening or defocus changes the bias. | Check the bias on real images against a measured marker distance; refit the gamma or use a measured edge response. |
| S4 | Marker print scale, flatness and placement are DEFINITION, assumed exact (16.0 mm, centred 22 mm above the port, 0.1 mm proud). A 1 % print-scale error gives about 1.5 mm of depth error at 150 mm. | ASSUMPTION | A systematic depth or position offset on the real fixture. | Measure the printed marker and its offset from the jack with calipers; use matte, rigid stock. |
| S5 | Detection is 99.3 % (2 misses in 275 jack images). One miss: glare washed out the marker's top border. The other: at 2.2 mm from the face the plug hid the bottom corners. | **MEASUREMENT** | Glossy prints and the final millimetres of approach can lose the marker. | Matte print; hold the last good jack estimate during the final approach; Phase 5 must handle a missing detection. |
| S6 | **Markerless failed.** M2 (classical edge fit) detects 0.4 % with the no-false-detection gate (ROC AUC 0.89); ungated it reaches 18.5 mm. M3 (learned) falsely detects 12 % of no-jack frames and reaches 13.5 mm depth at the 95th percentile, because the plug hides the opening's lower corners. | **MEASUREMENT** | The real fixture must carry the marker, or a different markerless approach is needed. | Keep the marker; revisit markerless with real data or multi-view if required. |
| S7 | M1 picks between the two IPPE solutions by closeness to the nominal rotation. | **FACT** | If the real jack tilts more than the prior allows, the wrong solution can be chosen. | Check the IPPE ambiguity rate on real images; add a second marker (S1 also benefits). |

## 4. Held-plug localization (P1b chosen)

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| P1 | **The 0.5 mm target is missed.** The camera-frame 95th percentile is 1.13 mm up and 0.60 mm lateral (median 0.42 / 0.22 mm). Up and along-the-plug errors are coupled, because the camera looks down the plug at about 19°. | **MEASUREMENT** | Limits the near-contact plug-to-port offset to about 1 mm (R1). | More training data or a higher-resolution crop; a second view angle; contact sensing in Phase 5. |
| P2 | P1b uses a fixed crop at the nominal plug projection and was trained only on the simulated plug (D1). | **FACT** | A real plug looks different, and a grasp or mount offset outside the training range moves the plug out of what the network has seen. Expect the learned numbers to degrade on real images. | Real-image fine-tuning or validation before use. |
| P3 | Through the calibrated hand-eye, the absolute `T_tool0_plug_tip` (1.63 / 1.41 mm, 95th percentile) is worse than the nominal grasp (0.93 / 0.31 mm). | **MEASUREMENT** | Using the camera to "correct" the grasp in the `tool0` frame makes things worse while the mount residual exists. | Use only the same-image relative offset (R1). |
| P4 | P1a (classical edge tracking) fails: 6.3 / 1.4 / 15.4 mm at the 95th percentile. Started at the true pose it still drifts, because the finger and plate edges outcompete the plug outline. A weak grasp prior (**ASSUMPTION**: 1 / 0.5 / 2 mm, 3 / 3 / 5°) did not fix it. | **MEASUREMENT** | No classical fallback for the plug. | Accept for now; revisit with real images or a contrasting plug colour. |
| P5 | The plug's nose (front face) is never visible from the wrist camera. | **MEASUREMENT** (dataset: 0 %) | The contacts and latch orientation cannot be checked visually before insertion. | Accept; rely on the grasp procedure for latch-down, or add a check view in a later phase. |

## 5. Relative measurement and integration

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| R1 | Plug tip in the jack frame, M1 + P1b in the same image, near contact (2–12 mm): 1.07 / 0.75 / 2.35 mm (95th percentile), against 2.25 / 2.11 / 2.97 mm with the nominal grasp. The RJ45 clearance is about ±0.11 mm laterally. | **MEASUREMENT** / COMPUTED | About 10 times too coarse for blind insertion. | Phase 5: compliance, chamfer guidance or a local search, plus contact sensing (HYPOTHESIS, to be tested). |
| R2 | Far from the jack (25–50 mm), the plug-to-port offset is 3.6 / 3.4 mm at the 95th percentile, because M1's tilt error (S1) rotates the jack-to-tip vector. With that rotation removed, the error is 1.11 / 0.67 / 2.67 mm. | **MEASUREMENT** | Far-field guidance is coarse. | Approach in stages with re-measurement; fix S1. |
| R3 | Single-image estimates: no temporal filtering, multi-view fusion or uncertainty output. | **FACT** | Outliers pass straight through; downstream code cannot weigh confidence. | Phase 5: filter over the approach; add a covariance or gating to the perception output. |
| R4 | Runtime on this laptop, per image: M1 5.9 ms (CPU); P1b 7 ms on the RTX 4050 GPU and 30 ms on the laptop CPU (4 threads); M3 13 ms (GPU). Not measured on a Raspberry Pi. | **MEASUREMENT** | The real compute target may be much slower for P1b. | Measure on the Pi; run perception on the laptop if needed. |
| R5 | Datasets, network weights and crop caches are local (`simulation/isaac/output/`, gitignored). They contain renders of the kit meshes. | **FACT** | Results cannot be reproduced from the published files alone without regenerating (about 6 min for the dataset, about 9 min per network). | Keep the generation and training scripts versioned; regenerate when needed. |

## Exit criteria check (DEVELOPMENT_ROADMAP, Phase 4)

| Criterion | Status |
|-----------|--------|
| Calibration procedure | Done in simulation and written for the real IMX219 (`docs/procedures/camera_calibration_imx219.md`). Real run pending (C6). |
| Localization check with labelled error against ground truth | Done: socket (`localization_eval_test.json`) and plug (`plug_eval_test.json`), held-out test split run once, errors labelled MEASUREMENT (simulation). |
| Model choice recorded after evaluation | Done: M1 for the socket and P1b-MAP for the plug, recorded in ADR 0004 after the test numbers. |
| Targets met | Partly. Socket position (camera frame) and detection meet the targets. Socket rotation (S1) and plug position (P1) do not. |
