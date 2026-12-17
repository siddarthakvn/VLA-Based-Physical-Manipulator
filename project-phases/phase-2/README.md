# Phase 2 — URDF/Xacro and kinematics (complete 2026-12-17)

Goal: encode the Phase 1 specification as a ROS 2 Humble URDF/Xacro with the same link, joint and frame names. Check forward kinematics against the spec. Add the gripper's open/close and a numerical inverse kinematics solver. Write down how the model can fail.

**Sources of truth:** [`robot/ROBOT_SPEC.md`](robot/ROBOT_SPEC.md) and [ADR 0003](docs/decisions/0003-urdf-conventions-rj45-arm-description.md) (URDF conventions). Every number carries a claim label. Everything is a model result; nothing was measured on hardware.

## Findings

| Item | Result | Label |
|------|--------|-------|
| Description package | `rj45_arm_description` (ROS 2 Humble, ament_cmake): builds with colcon, passes `check_urdf`, displays in RViz with joint sliders | MEASUREMENT (of the model) |
| Frames | Each link frame on its joint axis with the base orientation at home; joint origins are pure translations; zero = servo 90° home | DEFINITION (ADR 0003) |
| `tool0` | 130.6 mm forward of `joint_5`; z = approach direction, x = up at home | COMPUTED / DEFINITION |
| FK check | `scripts/check_fk.py` 46/46: names, home points and axes, link lengths, limits, `tool0`, inertia, gripper; URDF `tool0` vs independent Phase 1 model at 200 random poses, max 2.4e-5 mm | MEASUREMENT (of the model) |
| Velocity / effort | Datasheet at 4.8 V: MG995 5.236 rad/s, 0.834 N·m; SG90 10.472 rad/s, 0.177 N·m | ASSUMPTION |
| Inertia | From each closed link mesh at uniform density; total mass 0.806 kg (estimate; robot weighs about 1 kg or less) | COMPUTED + ESTIMATE |
| Gripper | `gripper_joint` = driven gear angle; 0 = jaws touching (9.09 mm tip-centre gap), 64.5° = widest (74.35 mm). Gears, bars and fingers follow as mimic joints | COMPUTED (1:1 gears ASSUMED) |
| Gripper approximation | URDF cannot close the four-bar loops: exact at closed and widest, up to 8.2 mm gap error mid-stroke (3.8 mm while the gap ≤ 20 mm) | COMPUTED |
| Inverse kinematics | `tool0` position + approach direction (5 constraints for 5 joints). 499/500 random reachable targets solved within 0.01 mm / 0.01°; median 25 ms | MEASUREMENT (of the solver) |
| Workspace | With the claw horizontal, reach about 40–360 mm in front of the base and 0–300 mm high (plane y = 0). Singular strip about 140 mm in front, where the wrist is over the base axis | COMPUTED |
| Failure modes | 24 items: geometry, limits and collisions, mass and dynamics, gripper, IK, environment | [PHASE2_FAILURE_MODES.md](robot/reports/PHASE2_FAILURE_MODES.md) |

The key open question for RJ45 insertion: with 5 joints, the arm cannot choose the plug's roll about the push direction, so the port must be placed and oriented to suit the arm (failure mode K1).

![Gripper from the URDF: closed, half, fully open](robot/reports/figures/urdf_gripper_check.png)

![Horizontal-approach workspace](robot/reports/figures/ik_workspace_horizontal.png)

## Contents

| Path | What |
|------|------|
| `ros2_ws/src/rj45_arm_description/` | URDF/Xacro, generated parameters (`rj45_arm_params.xacro`), launch file, RViz config. **Meshes are not included** (see below). |
| `robot/ROBOT_SPEC.md` | Specification, updated with the Phase 2 status |
| `robot/reports/PHASE2_FAILURE_MODES.md` | Failure modes with labels, effects and mitigations |
| `robot/reports/data/` | Gripper linkage sweep, IK round trip and workspace results (JSON) |
| `robot/reports/figures/` | URDF FK check, gripper openings, IK workspace |
| `docs/decisions/` | ADR 0001 (mission), ADR 0002 (joint acceptance), ADR 0003 (URDF conventions) |
| `scripts/` | Generator and checks ([scripts/README.md](scripts/README.md)) |

## Reproducing

The link meshes derive from the kit creator's print files and are **not** published. To rebuild locally:

1. Put the 21 kit STL files in `brazo-robotico-stls/` at the repo root.
2. Copy `../phase-1/scripts/*.py` next to these scripts, and `../phase-1/robot/reports/data/*.json` into `robot/reports/data/`. The Phase 2 scripts import the Phase 1 modules and read their results.
3. `python3 scripts/build_description.py brazo-robotico-stls ros2_ws/src/rj45_arm_description`
4. `colcon build --packages-select rj45_arm_description`, then `ros2 launch rj45_arm_description display.launch.py`.

Requires ROS 2 Humble with `xacro`, `joint_state_publisher_gui`, `robot_state_publisher` and `rviz2`; the scripts need numpy and Pillow only.

No Isaac assets, MoveIt, ros2_control, servo or voice code exist in this phase by design.
