#!/usr/bin/env python3
"""Plan the MoveIt coarse approach used by the accepted-insert seating watch.

Writes the joint trajectory, including waypoints. Plan only. Not an insertion score.
Refuses to overwrite an existing plan file.

  source /opt/ros/humble/setup.bash
  source ros2_ws/install/setup.bash
  python3 scripts/plan_moveit_insert_approach.py
"""

from __future__ import annotations

import json
import math
import subprocess
import time
from pathlib import Path

import rclpy
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan
from rclpy.node import Node
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "robot/reports/data/sim_insert_moveit_n1_config.json"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
PLAN = ROOT / "robot/reports/data/sim_insert_moveit_plan.json"
LAUNCH_LOG = Path("/tmp/moveit_insert_approach_launch.log")
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
GRASP_RAD = math.radians(8.430556483199325)


class PlanClient(Node):
    def __init__(self):
        super().__init__("moveit_insert_approach_plan")
        self.client = self.create_client(GetMotionPlan, "/plan_kinematic_path")

    def wait(self, timeout_s=40.0) -> bool:
        return self.client.wait_for_service(timeout_sec=timeout_s)

    def plan(self, goal_rad):
        req = GetMotionPlan.Request()
        req.motion_plan_request.group_name = "arm"
        req.motion_plan_request.num_planning_attempts = 5
        req.motion_plan_request.allowed_planning_time = 15.0
        start = JointState()
        start.name = ARM + ["gripper_joint"]
        start.position = [0.0, 0.0, 0.0, 0.0, 0.0, GRASP_RAD]
        req.motion_plan_request.start_state.joint_state = start
        req.motion_plan_request.start_state.is_diff = False
        req.motion_plan_request.pipeline_id = "ompl"
        req.motion_plan_request.planner_id = "RRTConnect"
        constraints = Constraints()
        for name, value in zip(ARM, goal_rad):
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(value)
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        req.motion_plan_request.goal_constraints.append(constraints)
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=40.0)
        return future.result()


def stop_move_group() -> None:
    subprocess.run(
        ["pkill", "-f", "moveit_ros_move_group/move_group"],
        check=False,
    )
    subprocess.run(
        ["pkill", "-f", "joint_state_publisher/joint_state_publisher"],
        check=False,
    )
    subprocess.run(
        ["pkill", "-f", "robot_state_publisher/robot_state_publisher"],
        check=False,
    )


def main() -> None:
    if PLAN.exists():
        raise SystemExit(f"refusing to overwrite {PLAN}")
    cfg = json.loads(CONFIG.read_text())
    design = json.loads(DESIGN.read_text())
    goal_deg = [float(v) for v in design["chosen"]["path_q_deg"][0]]
    goal_rad = [math.radians(v) for v in goal_deg]

    launch_log = LAUNCH_LOG.open("w")
    launch = subprocess.Popen(
        ["ros2", "launch", "rj45_arm_moveit_config", "move_group.launch.py"],
        stdout=launch_log,
        stderr=subprocess.STDOUT,
        text=True,
    )
    rclpy.init()
    node = PlanClient()
    try:
        if not node.wait(40.0):
            launch_log.flush()
            raise SystemExit(f"plan service not available; see {LAUNCH_LOG}")
        result = node.plan(goal_rad)
        if result is None:
            raise SystemExit("plan service timed out")
        response = result.motion_plan_response
        code = int(response.error_code.val)
        traj = response.trajectory.joint_trajectory
        names = list(traj.joint_names)
        points = []
        max_step = 0.0
        prev = None
        for point in traj.points:
            mapped = {n: math.degrees(v) for n, v in zip(names, point.positions)}
            q = [mapped[n] for n in ARM]
            points.append(q)
            if prev is not None:
                max_step = max(max_step, max(abs(a - b) for a, b in zip(q, prev)))
            prev = q
        success = code == MoveItErrorCodes.SUCCESS and len(points) >= 2 and "joint_6" not in names
        end = points[-1] if points else None
        end_err = None if end is None else max(abs(a - b) for a, b in zip(end, goal_deg))
        report = {
            "label": "MEASUREMENT: MoveIt coarse-approach trajectory for the insert watch. Not an insertion score.",
            "config": str(CONFIG.relative_to(ROOT)),
            "error_code": code,
            "success": bool(success),
            "joint_names": names,
            "n_points": len(points),
            "goal_deg": goal_deg,
            "start_deg": points[0] if points else None,
            "end_deg": end,
            "end_error_deg": end_err,
            "max_waypoint_step_deg": max_step,
            "planning_time_s": float(response.planning_time),
            "waypoints_deg": points,
            "has_joint_6": "joint_6" in names,
            "execution": "plan only",
            "note": "Waypoints are resampled to the 3 deg bound before Isaac execution.",
        }
        PLAN.write_text(json.dumps(report, indent=1))
        print(
            "success",
            report["success"],
            "points",
            report["n_points"],
            "end_error_deg",
            end_err,
            "max_step_deg",
            max_step,
            flush=True,
        )
        if not success:
            raise SystemExit("MoveIt coarse plan failed")
        if cfg["plan_file"] != str(PLAN.relative_to(ROOT)):
            raise SystemExit("plan file path does not match the written config")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        launch.terminate()
        try:
            launch.wait(timeout=5)
        except subprocess.TimeoutExpired:
            launch.kill()
        launch_log.close()
        stop_move_group()
        time.sleep(0.2)


if __name__ == "__main__":
    main()
