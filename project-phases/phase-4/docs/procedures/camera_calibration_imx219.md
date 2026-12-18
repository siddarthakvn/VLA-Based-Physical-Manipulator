# Procedure: calibrating the Waveshare IMX219 gripper camera

**Status:**
- Written 2026-12-17 (Phase 4, ADR 0004). The procedure has been validated in simulation only (`simulation/isaac/calibrate_camera.py`).
- Stage 1 needs a Raspberry Pi; the user does not have one yet.
- Stage 2 moves the arm, so it waits for the hardware phase.

**Why two stages:**

The fingers ride on the claw base with the camera and always cover the same pixels:
- 11 % of the image when the jaws are fully open (the bottom corners);
- 31 % at the plug grasp (the lower half).

In simulation, calibrating with the camera on the arm meant the board could only be in the upper image. This biased the focal length by +0.9 % and the principal point by 2.4 px. Calibrating the lens off the arm first gave −0.05 % and 0.24 px (MEASUREMENT, simulation, `robot/reports/data/camera_calibration_sim.json`).

## What you need

- Waveshare IMX219 module and a Raspberry Pi with its camera ribbon cable. **TBD:** the lens variant (the label on the board or box, e.g. IMX219-77 / -120 / -160).
- A printed checkerboard: **10 × 7 squares = 9 × 6 inner corners** (odd × even, so it has no 180° symmetry).
  - Print at 100 % scale, with no "fit to page".
  - Squares of 9 mm match the simulation. Anything from 9 to 20 mm works for stage 1; stage 2 needs the board fully in view from the arm poses.
- A flat, stiff backing (glass, acrylic or thick card) with the print glued down flat, with no bubbles or curl.
- A ruler. Measure across 9 squares and divide by 9. A 0.5 mm error over 81 mm is a 0.6 % scale error in every distance, so measure carefully and record it.

## Settings to fix before capturing (they invalidate the calibration if changed later)

1. **Sensor mode:** use a full field-of-view mode, binned 1640 × 1232, scaled to 640 × 480.
   - The IMX219's 1920 × 1080 mode and its native 640 × 480 mode crop the sensor, giving a different field of view (Raspberry Pi camera documentation, Camera Module v2 / IMX219 sensor mode table; re-check against the docs for your OS's camera stack).
   - The simulation assumes the full 3.6736 × 2.7597 mm sensor.
   - Use exactly the resolution and mode the robot will use.
2. **Focus:** the M12 lens is focused by hand. Focus at the working distance (about 10–15 cm, the jack distance from pre-insert), then lock the lens with its ring or a drop of glue.
3. Turn off any digital zoom, crop or lens-shading correction that changes the geometry.

## Stage 1: lens (intrinsics), camera off the arm or the board moved by hand

1. Take **30–40** still photos of the board, about 10–30 cm from the camera.
2. Over the set, the board must reach **every part of the image**, including the four corners and edges. Lens distortion is measured where the image is curved most.
3. Tilt the board up to about 45° in different directions. Keep the camera's roll relative to the board under about 30°; the corner ordering relies on it.
4. Avoid motion blur (good light, steady hold) and glare on the board.
5. Run OpenCV `findChessboardCornersSB` and `calibrateCamera` with the full model (k1, k2, p1, p2, k3). These are the same calls as `calibrate_camera.py`, stage 1.
6. **Accept if:**
   - the reprojection RMS is ≤ 0.5 px;
   - no single image is much worse than the rest (drop and retake outliers);
   - the focal length is consistent with the lens label (f ≈ W / (2 tan(HFOV / 2)) in pixels).

Record K, the distortion, the resolution, the sensor mode, the lens label, the focus and the date.

## Stage 2: camera position on the claw (hand-eye), hardware phase only

1. Mount the camera on its bracket, and do not move it afterwards.
2. Fix the board where the jack will be, facing the arm.
3. Move the arm to **24 or more** poses around pre-insert with the jaws fully open. Each view must see the whole board clear of the fingers. Vary the wrist roll and pitch as much as the limits allow.
4. For each pose, record the joint angles and the photo.
5. Solve with `calibrateHandEye` (Park), then refine the camera-in-`link_5` and board-in-base poses together by minimizing corner reprojection over all views. These are the same steps as the script.
6. Check on 8 or more held-out poses: the board position in `base_link` must agree within the ADR 0004 hand-eye target (≤ 1 mm, ≤ 0.5°).

**Important difference from simulation:** the hobby servos have no encoders. The joint angles are the commanded angles, which are off by backlash, deadband and horn spline offsets (Phase 2 G3, Phase 3 V1). Expect stage 2 to be noticeably worse than the simulated 0.28 mm. Per-joint calibration offsets may be needed first.

## Pixel convention

OpenCV puts pixel centres at integer coordinates. Isaac Sim's reported intrinsics put pixel i on [i, i+1), so the simulated principal point is (319.5, 239.5) in OpenCV terms, not (320, 240). This was measured as a −0.5 px offset before the correction (simulation).
