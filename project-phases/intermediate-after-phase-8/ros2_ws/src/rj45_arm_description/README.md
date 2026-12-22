# rj45_arm_description

URDF/Xacro of the 5-DOF voice-guided RJ45 insertion arm, generated from `robot/ROBOT_SPEC.md` ([ADR 0003](../../../docs/decisions/0003-urdf-conventions-rj45-arm-description.md)).

| Item | Value |
|------|-------|
| Joints | `joint_1` … `joint_5` (revolute); zero = servo-90° home |
| End effector | `tool0` on `link_5`, z = approach, x = up at home |
| Gripper | `gripper_joint` slider: 0 = jaws touching (9.1 mm tip gap), 1.1257 rad = widest (74.4 mm). Gears, bars and fingers follow as mimic joints (approximate mid-stroke, ADR 0003 §6) |

## Build

The link meshes are generated from the kit STL files and are not in git:

```bash
python3 scripts/build_description.py brazo-robotico-stls ros2_ws/src/rj45_arm_description   # from the repo root
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select rj45_arm_description
```

## Check

```bash
source ros2_ws/install/setup.bash
xacro ros2_ws/src/rj45_arm_description/urdf/rj45_arm.urdf.xacro > /tmp/rj45_arm.urdf
check_urdf /tmp/rj45_arm.urdf
python3 scripts/check_fk.py /tmp/rj45_arm.urdf
```

## View

Needs `ros-humble-xacro`, `ros-humble-joint-state-publisher`, `ros-humble-joint-state-publisher-gui`:

```bash
ros2 launch rj45_arm_description display.launch.py
```
