# MoveIt 2 Humble compatibility report

**Date:** 2026-12-22  
**Status:** Approved 2026-12-22 by the user: "approved". The user installed the approved nine-package list. Versions: `robot/reports/data/moveit_install.json`.  
**Gate:** A new package install needs this report and approval.

Recorded scores stay unchanged. Phase 9 hardware stays closed.

## Host facts

| Item | Result | Label |
|------|--------|-------|
| OS | Ubuntu 22.04.5 | FACT |
| ROS 2 | Humble | FACT |
| System Python | 3.10.12 | MEASUREMENT |
| Isaac Sim Python | 3.11 in `~/isaacsim-511-env` | FACT |
| GPU | RTX 4050 Laptop, 6141 MiB | FACT |
| Disk free on `/` | 32 GB | MEASUREMENT |
| RAM | 15 GiB total, about 10 GiB available during this check | MEASUREMENT |
| `ros-humble-xacro` | 2.1.1 installed | MEASUREMENT |
| MoveIt packages | approved nine-package list installed; MoveIt 2.5.10 | MEASUREMENT |

## Package facts

- Official Humble binaries are available from `packages.ros.org`. Candidate MoveIt version: `2.5.10`.
- Candidate `ros-humble-ros2-control`: `2.54.4`. Candidate controllers: `2.54.1`.
- Proposed first install is a small set, not the `ros-humble-moveit` meta package and not `ros-humble-ros2-controllers`.
- Dry run of the proposed set: **0 upgraded, 52 newly installed, 0 to remove**. Sum of those packages' `Installed-Size`: **70.7 MB**. Sum of download `Size`: **10.2 MB**.
- Dry run of the meta packages `ros-humble-moveit` and `ros-humble-ros2-controllers`: **0 upgraded, 83 newly installed, 0 to remove**. That wider set is not proposed.
- No distribution change. Humble stays the target.

## Proposed packages

```text
ros-humble-moveit-ros-move-group
ros-humble-moveit-kinematics
ros-humble-moveit-planners-ompl
ros-humble-moveit-ros-planning-interface
ros-humble-moveit-configs-utils
ros-humble-ros2-control
ros-humble-controller-manager
ros-humble-joint-trajectory-controller
ros-humble-joint-state-broadcaster
```

`ros2_control` here is for mock or simulation execution only. No hardware interface package is proposed.

## Compatibility notes

- MoveIt must run on system ROS Python 3.10. It must not be installed into `~/isaacsim-511-env`.
- The arm planning group is `joint_1` … `joint_5`. Setup Assistant templates that assume 6 arm joints must be reviewed by hand. `joint_6` stays unused.
- Default full 6-D pose goals overconstrain this 5 DoF arm. Planning uses position plus approach, matching `scripts/ik_solver.py`.
- Isaac GUI already used about 4.1 / 6.1 GB of the 6 GB GPU budget. A first MoveIt check should be RViz or mock execution, not a simultaneous Isaac GUI load, until a VRAM measurement exists.
- This host already has `ros-humble-desktop`. The dry run did not upgrade installed packages.
- MoveIt plans. It does not seat the plug. Seating stays on the ADR 0005 Isaac path.

## Recommendation

After approval, install the nine proposed Humble packages. Do not install the meta packages. Do not change the ROS distribution. Do not add a hardware interface.

The user runs `sudo apt install` for the approved list.

## Approval

Approved 2026-12-22: "approved".

The user runs:

```bash
sudo apt install ros-humble-moveit-ros-move-group ros-humble-moveit-kinematics ros-humble-moveit-planners-ompl ros-humble-moveit-ros-planning-interface ros-humble-moveit-configs-utils ros-humble-ros2-control ros-humble-controller-manager ros-humble-joint-trajectory-controller ros-humble-joint-state-broadcaster
```

Do not install `ros-humble-moveit` or `ros-humble-ros2-controllers`. Do not change Humble.

## Install result

**MEASUREMENT.** After the user said "done", all nine approved packages were present. `ros-humble-moveit` and `ros-humble-ros2-controllers` were absent. ROS_DISTRO stayed `humble`. System Python stayed 3.10.12. Versions are in `robot/reports/data/moveit_install.json`.
