# Phase 3 failure modes: Isaac Sim robot, RJ45 fixture and camera

**Date:** 2026-12-17  
**Scope:**
- `simulation/isaac/` (`import_robot.py`, `build_scene.py`, `check_*.py`, `replay_insertion.py`)
- `scripts/rj45_fixture_design.py`
- `scripts/render_camera_mount.py`

**Purpose:** a Phase 3 exit record. It lists where the simulated scene can be wrong, how much that matters, and when each item gets fixed. Every number comes from the **simulation**, which runs Isaac Sim 5.1.0 on the Phase 2 URDF. Nothing has been measured on hardware, and the Phase 2 failure modes (`PHASE2_FAILURE_MODES.md`) still apply.

"Effect" is what goes wrong downstream if the item is ignored.

## 1. Import and articulation

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| I1 | The gripper is still the URDF's linear mimic. Isaac does not close the four-bar loops (Phase 2 P1). The grasp angle of 8.43° comes from that mimic, and the fingertip gap can be up to 3.8 mm off in this range. | **COMPUTED** | The real servo angle that holds an 11.684 mm plug may differ; grasp force is not modelled. | Measure the grasp angle on the printed gripper, or model the closed loop if grasping becomes part of the learned task. |
| I2 | Mimic followers are driven joints with a small margin (`fix_mimic_joints`), not rigid constraints. | **FACT** | Followers lag the gripper joint slightly under load. | Acceptable for Phase 3; revisit if grasp dynamics matter. |
| I3 | Frame-only links (`tool0`) are given 1e-5 kg because PhysX otherwise assigns 1 kg to a body with no mass. | **FACT** | Without the fix the arm sags and swings (seen and fixed in Phase 3). | `import_robot.py` applies it on every import; re-check after any URDF change. |
| I4 | Self-collision is off at import, and the collision meshes are the full visual meshes (Phase 2 L4). | **FACT** | Self-intersecting poses are not caught in simulation. | Simplified collision meshes and self-collision when planning starts. |

## 2. Drives (simulated servos)

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| V1 | Each drive is an ideal PD at datasheet stall torque. The gain is set so stall torque is reached at 2° error, with critical damping at the worst-case inertia. Real hobby servos have deadband, backlash, gear slack and a voltage-dependent speed. | **ASSUMPTION** | The simulated arm is stiffer and more repeatable than the MG995/SG90 servos. | Identify servo behaviour in the hardware phase; add deadband and noise to the simulation before sim-to-real. |
| V2 | **Gravity sag:** holding pre-insert under gravity leaves `plug_tip` 5.73 mm low. The jack allows 0.11 mm per side. | **MEASUREMENT** (simulation) | Open-loop joint targets cannot insert the plug. | Phase 5: gravity feed-forward, camera feedback or compliance. |
| V3 | **Drive lag along a path:** when targets are streamed along the straight IK line at 5 mm/s, the tip reaches the face 0.21 mm high and catches on the top edge. Sending one jump to the seated angles instead jams 9.3 to 19.8 mm off, because the joints move along an arc. | **MEASUREMENT** (simulation) | Insertion needs correction near the face, not just a good path. | Phase 5: Cartesian waypoints plus sensing; final approach slow or compliant. |
| V4 | The joint-velocity readback shows about 6°/s of noise even when the arm is still. Over the same second the positions move less than 5e-5°. | **MEASUREMENT** | Velocity-based checks or policy inputs read false motion. | Use position or filtered velocity; re-check whenever the physics settings change. |
| V5 | Mass is the Phase 2 estimate (0.806 kg), and the camera and bracket (about 8 g, ASSUMPTION) are not added to `link_5`. | **ESTIMATE** | Sag and drive errors are slightly underestimated. | Weigh the parts; add the camera mass when its model is fixed. |

## 3. RJ45 fixture and grasp

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| F1 | Plug and jack opening dimensions are from 47 CFR 68.500, Molex SD-44915 and EASE. The insertion depth (15 mm), latch slot height (8.2 mm), cable diameter (6 mm) and latch root position are **ASSUMPTION**. | mixed | Seated depth and latch engagement may differ for the user's real jack. | Measure the actual jack and plug with calipers. |
| F2 | The plug and jack are rigid boxes. The latch does not flex or click, and there are no contacts, chamfers or retention. | **FACT** (model) | No "click" signal, and no latch-related failure such as a missed or broken latch is simulated. | Add a compliant latch only if Phase 5/6 needs a seating signal. |
| F3 | The plug is fixed rigidly to `tool0` and held by its rear 4 mm (ASSUMPTION). It cannot slip or rotate in the jaws. | **ASSUMPTION** | Grasp variation, a main real-world error source, is absent. | Randomize the grasp offset in Phase 5/6; measure the real grasp. |
| F4 | At the chosen port the fingertips stop 3.66 mm short of the jack face. | **COMPUTED** | A shorter grasp length or deeper insertion could hit the fingers on the plate. | Keep the grasp length ≤ the value checked; recheck if F1 changes. |
| F5 | The port pose (face at (−310, −5.07, 100) mm, approach −X) is chosen for joint margin (18.9° on the path, 13.6° in the neighbourhood) and roll error (≤ 0.06°). The 5-joint arm cannot correct roll (Phase 2 K1), so the latch-down orientation works only near this placement. | **COMPUTED** | Moving the jack can make the latch orientation unreachable. | Re-run `rj45_fixture_design.py` for any new placement. |
| F6 | The fixture is unpowered, and no network signal is modelled. | **DEFINITION** (phase gate) | Link-up cannot be used as an insertion check. | Out of scope by design. |

## 4. Camera

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| C1 | The camera model and lens are not confirmed. The IMX219 sensor size is FACT; the 77° diagonal FOV is an **ASSUMPTION**. | **ASSUMPTION** | Pixel scale (0.276 mm/px at pre-insert; jack opening 43 px) changes with the real lens. | Confirm the camera module; calibrate intrinsics. |
| C2 | The camera is an ideal pinhole with no distortion, noise, blur or exposure effects. | **FACT** (model) | Simulated images are cleaner than real ones (sim-to-real gap for Phase 4). | Add distortion and noise, plus domain randomization, in Phase 4. |
| C3 | The bracket is visual only, with no mechanical design. The camera's envelope clears the wrist by 2.17 mm (`link_3` at `joint_5` −90°) and the gripper by 12.7 mm. | **COMPUTED** | A real bracket that is thicker than the envelope can collide at the `joint_5` extreme. | Design the bracket in the hardware phase; limit `joint_5` if needed. |
| C4 | At seated, the plug tip is inside the jack, and the camera's depth ray to it stops at the plate face (occluded). The plate and the plug body at the opening stay visible. | **MEASUREMENT** (rendered depth) | Insertion depth cannot be read from the camera alone. | Combine with joint/force signals or a second view in later phases. |

## 5. Performance and environment

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| P1 | The machine is below NVIDIA's minimum spec (6 GB VRAM, 15 GB RAM). The scene uses 1.8–2.0 GB per headless job and about 4.1 of 6.1 GB with the GUI open. | **MEASUREMENT** | Many parallel environments or high-resolution cameras (Phase 6 RL) will not fit. | Keep environments few and cameras small; use cloud GPUs for training if approved. |
| P2 | Kit exits with code 0 even when a script raises an exception. | **FACT** | A failed check can look successful. | Check logs for `Traceback`, and check output files exist (done in all Phase 3 runs). |
| P3 | Generated USD files contain the kit meshes and stay local (gitignored). | **FACT** | A fresh clone must regenerate them with `import_robot.py` and `build_scene.py`. | Documented in `simulation/README.md`. |

## Not failure modes, but limits of this phase

- The GUI insertion replay sets joint positions directly with gravity off. It is a visual check of the planned path, not a controller.
- No servo, PWM, voice, perception, RL, MoveIt or ros2_control code exists (phase gate). The LLM/VLA never commands joints directly.
