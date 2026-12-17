# Scripts (Phase 2)

Model-only utilities. No robot control, servo, or hardware I/O lives here. They import the Phase 1 scripts (`stl_geometry_audit.py`, `stl_tool0_and_limits.py`, `home_pose_proposal.py`), which must sit in the same folder.

| Script | Purpose | Dependencies |
|--------|---------|--------------|
| `gripper_linkage.py` | Solves the gripper's two four-bar loops over the driven-gear angle (1:1 gears assumed), finds the closed and contact limits, records the fingertip gap. `python3 scripts/gripper_linkage.py brazo-robotico-stls --json robot/reports/data/gripper_linkage.json` (about 2.5 min). | numpy, Phase 1 scripts |
| `build_description.py` | Generates `rj45_arm_params.xacro` and the link meshes (in the link frame, metres) from the Phase 1 data and the linkage table. `python3 scripts/build_description.py brazo-robotico-stls ros2_ws/src/rj45_arm_description`. | numpy, Phase 1 scripts |
| `check_fk.py` | Checks an expanded URDF (`xacro ... > /tmp/rj45_arm.urdf`) against the spec and the independent Phase 1 model, including mimic joints and the gripper gap. Exit code 0 only if all pass. | numpy |
| `ik_solver.py` | Numerical IK for `tool0` (position + approach direction, or position only); limit-aware damped least squares with restarts. `solve --xyz X Y Z [--approach AX AY AZ]` (mm) or `check` (round trip + workspace map, about 5 min). No collision checking. | numpy, Pillow, `check_fk.py` |
