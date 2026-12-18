# ADR 0004: Perception contract for RJ45 socket and plug localization

**Status:** Accepted (2026-12-17).
- User choices: evaluate a fiducial-marker baseline and markerless jack detection, then choose. Calibration is simulation-only for now, because no Raspberry Pi is available yet.
- The error targets in section 4 are **proposed requirements**, to be revisited when Phase 5 measures the insertion's capture range.

**Context:**
- Phase 4 has to give later phases the socket's pose and the held plug's pose in robot frames, from the single RGB camera on the claw base (Phase 3, `link_5`).
- Phase 3 measured 5.7 mm of gravity sag and 0.2 mm of drive lag, against 0.11 mm of jack clearance per side (`PHASE3_FAILURE_MODES.md` V2, V3).
- The camera resolves about 0.28 mm per pixel at the port from pre-insert.

## Decisions

### 1. Perception outputs, not motion

Perception publishes estimates only. It never commands joints; Phase 5 decides how to use them. Every output carries:
- the method name;
- a `valid` flag;
- a quality number (marker or keypoint reprojection RMS in pixels);
- the image timestamp.

| Output | Frame | Meaning |
|--------|-------|---------|
| `T_base_port` | `base_link` → `rj45_port` | Socket pose. Same `rj45_port` frame as Phase 3: origin at the jack opening centre on the face; z into the jack (insertion direction); x = up (latch slot on −x); y = z × x. |
| `T_tool0_plug_tip` | `tool0` → `plug_tip` | Held plug pose in the gripper. Phase 3 nominal: 18.48 mm along `tool0` z, no rotation. Perception measures the actual offset (Phase 3 F3). |
| `T_link5_camera` | `link_5` → `camera_optical` | From hand-eye calibration. Uses the OpenCV optical convention: z forward, x right, y down in the image. |

`camera_optical` is defined here and set in the simulated scene by the Phase 3 mount (DEFINITION). It is **not** added to the URDF in Phase 4. Adding it needs an ADR 0003 amendment once the real bracket exists.

### 2. Calibration

- **Intrinsics:** OpenCV `calibrateCamera` on a planar checkerboard. The result is compared with the simulated pinhole values, which are known exactly.
  - *Amended 2026-12-17 after step 2:* done **off the arm**, with views covering the whole image. The fingers hide 11–31 % of the on-arm image, which biased an on-arm-only calibration beyond the targets.
- **Hand-eye:** OpenCV `calibrateHandEye` (eye-in-hand), using `link_5` poses from the arm's forward kinematics and the board poses from the camera. Jaws fully open, intrinsics fixed.
  - It is followed by a joint refinement of camera-in-`link_5` and board-in-base that minimizes corner reprojection.
  - The result is compared with the scene's camera mount.
- **Real camera:** the same procedure with a printed board, written in `docs/` as a checklist. The lens of the Waveshare IMX219 is still **TBD**. Capture happens only after the user has a Raspberry Pi and gives the go; camera only, no motors.

### 3. Methods to evaluate (choice after evaluation)

| ID | Method | Notes |
|----|--------|-------|
| M1 | ArUco marker on the wall plate (`DICT_4X4_50`, 16 mm black square, centred 22 mm above the port centre; DEFINITION), with marker → port from the fixture geometry | The plate is extended upward to hold it. Visibility from pre-insert to seated is checked before the dataset is made. |
| M2 | Markerless classical: detect the dark jack opening and plate edges, then planar PnP with the 47 CFR 68.500 opening (11.9126 × 6.8326 mm) | No training. Expected to be weak in depth and rotation, because the target is small and planar (HYPOTHESIS, to be measured). |
| M3 | Markerless learned: a small keypoint CNN trained from scratch on synthetic images (torch 2.7 in the Isaac env), then PnP | Only pretrained weights already on the machine may be used; downloading weights needs approval. |
| P1 | Held plug: the plug's outline in the gripper camera relative to the jaws, giving `T_tool0_plug_tip` | Marker-free (no marker on the plug). |

### 4. Evaluation and targets

- **Ground truth:** Isaac prim poses, which are exact in simulation.
- **Data:** a dataset of up to a few thousand 640 × 480 images, split into train, validation and test sets by randomization seed. The test set is used once, for the final numbers.
- **Randomized:**
  - jack placement ±10 mm and ±5° about the nominal port;
  - grasp offset ±2 mm and ±5°;
  - camera mount ±1 mm and ±1° (a calibration residual);
  - lighting and plate colour;
  - views along the approach, from pre-insert to just before contact.
- **Metrics:**
  - position error in the port frame (up, lateral, depth), in mm;
  - rotation error, in degrees;
  - detection rate;
  - false detections;
  - runtime on this laptop.

Results are reported as median and 95th percentile.

| Quantity | Proposed target (95th percentile, test set, pre-insert view) | Basis |
|----------|---------------------------------------------------------------|-------|
| Intrinsics | focal length error ≤ 1 %, principal point error ≤ 2 px, reprojection RMS ≤ 0.5 px | Standard checkerboard calibration quality (ASSUMPTION for simulation) |
| Hand-eye | ≤ 1 mm, ≤ 0.5° | Has to be smaller than the socket target below |
| Socket, up / lateral | ≤ 1.0 mm | Gets the plug to the face. The final 0.11 mm is left to Phase 5 compliance or feedback (HYPOTHESIS) |
| Socket, depth | ≤ 2.0 mm | Pre-insert stand-off is 25 mm; contact can be detected |
| Socket, rotation | ≤ 2° | Phase 2/3: the 5-joint arm cannot fix roll; yaw/pitch error tilts the plug |
| Held plug, up / lateral | ≤ 0.5 mm | Plug and socket errors add |
| Detection rate | ≥ 95 % (no false detection on frames without a jack) | |

A method that misses a target is reported as missing it. Targets are not changed after the test set has been seen.

### 5. Out of scope in Phase 4

- Visual servoing or any loop that moves the arm from perception output (Phase 5)
- Depth sensors
- Multiple ports and port numbering ("port 4") — Phase 8 grounding
- Real-camera capture before the user has a Raspberry Pi

## Result: socket localization (2026-12-17, Phase 4 step 4)

**Decision: M1 (marker, with edge-refined corners) is the socket localizer.** Neither markerless method met the detection or accuracy targets. No method meets the rotation target. Code is in `perception/`; full numbers are in `robot/reports/data/localization_eval_test.json`.

MEASUREMENT (simulation, test split, 300 images, run once after development on the validation split). 95th-percentile camera-frame errors:

| Method | Detected | False detections | Up / lateral | Depth | Rotation (roll) |
|--------|----------|------------------|--------------|-------|-----------------|
| No perception (nominal prior) | — | — | 9.45 / 9.51 mm | 5.23 mm | 6.3° (2.2°) |
| M1, OpenCV sub-pixel corners | 99.3 % | 0 % | 0.64 / 0.39 mm | 4.04 mm | 7.7° (0.5°) |
| **M1, edge-refined corners** | **99.3 %** | **0 %** | **0.25 / 0.22 mm** | **1.85 mm** | 7.0° (0.5°) |
| M2, edge fit (gated) | 0.4 % | 0 % | — | — | — |
| M2, edge fit (ungated) | 86 % | 36 % | 18.5 / 2.95 mm | 12.6 mm | 6.3° (prior) |
| M3, learned keypoints | 98.9 % | 12 % | 5.06 / 2.58 mm | 13.5 mm | 6.3° (prior) |

- **M1 meets the camera-frame position targets.** Robot-base-frame errors are 2.03 / 2.05 / 2.28 mm, because the dataset injects a ±1 mm, ±1° camera-mount residual that the localizer cannot see (1° at about 150 mm range is about 2.6 mm). This is why the plug-relative measurement (step 5) matters.
- **Corner bias (MEASUREMENT, then fix).** Blur and gamma pull the outer corners of a dark square inward: OpenCV sub-pixel corners sat 0.76 px inside on a 56 px marker, which gave a +2.2 mm median depth bias. The fix fits each border edge at its 50 % crossing in linearised brightness (gamma 2.2, a fixed standard value, not tuned to the renderer) and intersects the edges. That leaves about 0.17 px of shrink and a 0.37 mm median depth bias. The calibration checkerboard is not affected, because its corners are X-junctions.
- **Rotation (CONCLUSION).** M1 measures in-wall roll well (0.49° at the 95th percentile), but tilt is ill-conditioned for a 16 mm square at about 150 mm: 5° of tilt changes the image by about 0.5 px. M1's tilt error (7.0°) is worse than the prior (6.0°). The 2° target is unmet. Possible remedies, none chosen yet: a larger marker or two markers around the jack, several views fused along the approach, or a Phase 5 insertion that tolerates tilt (the RJ45 chamfer tolerance is TBD).
- **M2 changed from the plan.** Thresholding the dark opening found only the shadowed back of the jack. It was replaced by a model-based edge fit (opening outline, prior rotation, grid search over the prior's uncertainty). Lateral is good, but up and depth are confused by the second, deeper rectangle inside the jack. An edge score cannot separate jack from no-jack frames (ROC AUC 0.89 on the training split), so the no-false-detection gate rejects almost everything.
- **M3 detail.** U-Net-lite trained from scratch: 1200 images, photometric augmentation, 80 epochs, about 9 minutes on the RTX 4050. The marker is painted out wherever M1 detects it, so M3 stays markerless. It is close to target when all 4 opening corners are visible (95th percentiles 1.14 / 0.44 / 4.33 mm, 137 test images), but fails when the plug hides corners. Its full-pose solve was unusable (38° at the 95th percentile on validation).
- **Simulation-only.** These numbers come from clean renders of a DEFINITION geometry. Real blur, noise, print quality and marker flatness are unmeasured.

## Result: held plug and plug-to-port offset (2026-12-18, Phase 4 step 5)

**Decision: P1b (learned top-face corners, MAP pose with a weak grasp prior) is the held-plug localizer. The plug-to-port offset is measured in the same image (M1 plus P1b).** The 0.5 mm plug target is not met. Code: `perception/keypoint_net.py`, `perception/localizers.py`, `perception/evaluate_plug.py`. Numbers: `robot/reports/data/plug_eval_test.json`. Figure: `robot/reports/figures/plug_to_port_eval.png`.

MEASUREMENT (simulation, test split of 300 images, run once). Plug errors are in the true `plug_tip` axes (up, lateral, along the plug):

| Plug method | Camera frame, median | Camera frame, 95th pct | `tool0` frame, 95th pct |
|-------------|----------------------|------------------------|-------------------------|
| P0 nominal grasp (no perception) | 0.68 / 0.62 / 1.07 mm | 2.13 / 1.79 / 2.42 mm, 5.7° | 0.93 / 0.31 / 1.87 mm |
| P1a classical edge tracking | 1.47 / 0.35 / 3.26 mm | 6.29 / 1.36 / 15.4 mm, 13.8° | 6.44 / 2.04 / 15.6 mm |
| P1b learned corners + PnP | 0.42 / 0.19 / 0.83 mm | 1.15 / 0.51 / 2.53 mm, 3.6° | 1.81 / 1.56 / 2.64 mm |
| **P1b learned corners + MAP** | **0.42 / 0.22 / 0.80 mm** | **1.13 / 0.60 / 2.08 mm, 3.5°** | 1.63 / 1.41 / 2.32 mm |

Plug tip in the port frame (95th percentile, up / lateral / depth; 273 jack images):

| Estimate | All distances | Near (tip 2–12 mm out) |
|----------|---------------|------------------------|
| No perception | 10.5 / 10.4 / 5.9 mm | — |
| M1 jack + nominal grasp | 3.75 / 3.37 / 2.98 mm | 2.25 / 2.11 / 2.97 mm |
| **M1 jack + P1b plug, same image** | 3.13 / 3.02 / 2.78 mm | **1.07 / 0.75 / 2.35 mm** |

- **P1b misses the 0.5 mm target** at the 95th percentile (1.13 mm up, 0.60 mm lateral), although its median is 0.42 / 0.22 mm. Up and along-the-plug errors are coupled, because the camera looks down the plug at about 19°.
- **Use the relative measurement, not the `tool0` one.** In the `tool0` frame P1b is worse than assuming the nominal grasp (1.63 against 0.93 mm up). The injected ±1 mm, ±1° camera-mount residual is larger than the grasp offset itself. In the same image the residual cancels.
- **The jack's tilt error dominates far from the jack.** Expressing the tip in the port axes multiplies M1's ~7° tilt error by the jack-to-tip distance. Removing that rotation leaves a position-only error of 1.11 / 0.67 / 2.67 mm at all distances. Near contact, the same-image estimate is about 2–3 times better than the nominal grasp in up and lateral.
- **P1a fails.** Even when started at the true pose it drifts (validation: 1.3 mm median and 6 mm at the 95th percentile along the plug), because the fingers clamp the plug sides and the nose edge sits against the white plate. A weak grasp prior (MAP; GRASP_SIGMA 1 / 0.5 / 2 mm, 3 / 3 / 5°, an ASSUMPTION) did not rescue it. The same prior gave P1b a small gain on validation, so P1b-MAP was chosen before the test run.
- **Against the insertion clearance** (about ±0.11 mm laterally, from the 47 CFR 68.500 dimensions in `rj45_fixture_design.json`), even the best near-contact estimate (about 1 mm at the 95th percentile) is roughly 10 times too coarse for a blind insertion. Phase 5 needs compliance, chamfer guidance or a search, as ADR 0004 already assumed (HYPOTHESIS, Phase 5).

## Consequences

- The Phase 3 wall plate changes (taller, with a marker). Phase 3 path-clearance checks are re-run after the change.
- New frame `camera_optical`, outside the URDF for now.
- Perception results are simulation-only until the real procedure is run. Sim-to-real error is unknown, and Phase 3 failure modes C1 and C2 still apply.
