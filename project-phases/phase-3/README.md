# Phase 3: Isaac Sim robot and unpowered RJ45 fixture (complete 2026-12-17)

Goal: import the Phase 2 URDF into Isaac Sim with the same link and joint names, add an **unpowered** RJ45 plug and jack fixture and one camera, and check that articulation and contact behave sensibly within this machine's GPU budget.

**Exit criteria (all met):**
- The scene loads within the GPU budget.
- The articulation's names match the URDF, and there is no `joint_6`.
- The fixture is unpowered.

Every number below is a **simulation** result (Isaac Sim 5.1.0, Python 3.11, RTX 4050 Laptop 6 GB). Nothing was measured on hardware.

## Findings

| Item | Result | Label |
|------|--------|-------|
| Import | 13 rigid bodies and 11 DOFs, named as in the URDF. `tool0` in USD vs the URDF: 1e-5 mm, 8e-6°. Over 30 random arm poses, links are within 0.27 mm / 0.06° of the URDF forward kinematics. | MEASUREMENT (simulation) |
| Importer fixes | Mimic joints given finite limits and gearing. Frame-only links set to 1e-5 kg, because PhysX assigns 1 kg to a massless body, which made the arm sag and swing. | FACT (found and fixed) |
| Drives | Force drives capped at datasheet stall torque (MG995 0.834, SG90 0.177 N·m). Gain set so stall torque is reached at 2° error; critical damping at the worst-case inertia. Holding under gravity leaves errors of ≤ 0.55°. | ASSUMPTION (ideal servo) + MEASUREMENT |
| RJ45 fixture | Plug 11.684 mm wide; jack opening 11.9126 × 6.8326 mm (47 CFR 68.500). Clearance 0.114 mm per side. Insertion depth (15 mm) and latch slot height are assumed. | FACT (standard) + ASSUMPTION |
| Port placement | Jack face at (−310, −5.07, 100) mm in `base_link`, approach −X, latch down. Joint margin 18.9° along the path, roll error ≤ 0.06° (a 5-joint arm cannot set roll). | COMPUTED |
| Camera | IMX219 on the claw base (`link_5`): fixed, does not move with the jaws. 640 × 480 pinhole, 77° diagonal FOV. 0.276 mm/px at the port from pre-insert; the jack opening is 43 px wide. | DEFINITION + ASSUMPTION (lens) + MEASUREMENT |
| Gravity sag | At pre-insert under gravity, the plug tip is 5.73 mm low, against 0.11 mm clearance. | MEASUREMENT (simulation) |
| Contact | Seated plug held under gravity (14.98 mm deep, centred within 0.01 mm). A 2 mm miss stops on the plate. Penetration ≤ 0.058 mm; plug tip wobble ≤ 0.001 mm. | MEASUREMENT (simulation) |
| Drive-following push | Streaming joint targets along the straight IK line, the tip reaches the face 0.21 mm high and catches on the top edge. | MEASUREMENT (simulation) |
| GPU budget | 1.8–2.0 GB per headless check; about 4.1 of 6.1 GB with the GUI open; 72–118 FPS in the GUI. | MEASUREMENT |
| Failure modes | 22 items: import, drives, fixture and grasp, camera, performance | [PHASE3_FAILURE_MODES.md](robot/reports/PHASE3_FAILURE_MODES.md) |

**Main lesson for Phase 5:** a correct path is not enough. Gravity sag (5.7 mm) and drive lag (0.2 mm) both exceed the jack's 0.11 mm clearance, so a scripted insertion needs correction near the face: gravity feed-forward, camera feedback, or compliance.

![Gripper camera at pre-insert](robot/reports/figures/isaac_camera_preinsert.png)

![Camera mount, side view with dimensions](robot/reports/figures/camera_mount_side_view.png)

## Contents

| Path | What |
|------|------|
| `simulation/isaac/` | Isaac Sim scripts: import, scene build, checks, GUI replay |
| `scripts/rj45_fixture_design.py` | Fixture dimensions with sources, grasp, port placement search |
| `scripts/render_camera_mount.py` | Dimensioned camera mount drawing |
| `robot/reports/PHASE3_FAILURE_MODES.md` | Failure modes with labels, effects and mitigations |
| `robot/reports/data/` | JSON results of every check |
| `robot/reports/figures/` | Camera views at pre-insert and seated, mount drawing, mount render |

`robot/ROBOT_SPEC.md` and the URDF package are unchanged from [Phase 2](../phase-2/README.md).

## Reproducing

The kit meshes and the generated USD files (which contain them) are **not** published. To rebuild locally:

1. Build the Phase 2 description with the kit meshes. Follow [Phase 2 Reproducing](../phase-2/README.md#reproducing), then copy the Phase 1 and Phase 2 `scripts/*.py` into `scripts/` next to these.
2. Expand the URDF:
   ```bash
   xacro ros2_ws/src/rj45_arm_description/urdf/rj45_arm.urdf.xacro > /tmp/rj45_arm.urdf
   ```
3. Run with Isaac Sim 5.1.0 (pip install; Python 3.11), from the repo root:

```bash
ISAAC=~/isaacsim-511-env/bin/python
$ISAAC simulation/isaac/import_robot.py /tmp/rj45_arm.urdf
$ISAAC simulation/isaac/check_articulation.py /tmp/rj45_arm.urdf
$ISAAC simulation/isaac/check_drives.py
python3 scripts/rj45_fixture_design.py /tmp/rj45_arm.urdf     # about 11 min; --reuse-grid to re-select only
$ISAAC simulation/isaac/build_scene.py /tmp/rj45_arm.urdf
$ISAAC simulation/isaac/check_fixture_poses.py
$ISAAC simulation/isaac/check_camera.py
$ISAAC simulation/isaac/check_contacts.py /tmp/rj45_arm.urdf
python3 scripts/render_camera_mount.py
```

`replay_insertion.py` runs in the Isaac Sim GUI Script Editor with `simulation/isaac/usd/rj45_scene.usd` open. First set `ROOT` at the top of the script to your clone's path. It sets the joint positions along the IK path with gravity off: a kinematic replay for viewing, not a controller.

Kit exits with code 0 even when a script raises an exception, so check the log for `Traceback` and confirm the JSON was written.

No servo/PWM, voice, perception, RL, MoveIt or ros2_control code exists in this phase by design. The language/VLA layer never outputs raw PWM.
