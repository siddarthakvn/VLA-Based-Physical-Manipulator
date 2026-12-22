# rj45_arm_moveit_config

MoveIt 2 Humble config for the 5 DoF RJ45 arm.

- Planning group `arm`: `joint_1` … `joint_5`, chain `base_link` to `tool0`.
- Group `gripper`: `gripper_joint`. Five mimic joints are passive.
- No `joint_6`.
- Coarse plan check: `scripts/check_moveit_coarse_plan.py`. Plan only. Not an insertion score.

MoveIt runs on system ROS Python 3.10. Isaac Sim stays in `~/isaacsim-511-env`.
