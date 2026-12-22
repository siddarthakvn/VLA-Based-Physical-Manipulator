import math

from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# Grasp angle from robot/reports/data/rj45_fixture_design.json. Planning only.
GRASP_RAD = math.radians(8.430556483199325)


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("rj45_arm", package_name="rj45_arm_moveit_config")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    return LaunchDescription(
        [
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                output="screen",
                parameters=[
                    moveit_config.robot_description,
                    {
                        "zeros": {
                            "joint_1": 0.0,
                            "joint_2": 0.0,
                            "joint_3": 0.0,
                            "joint_4": 0.0,
                            "joint_5": 0.0,
                            "gripper_joint": GRASP_RAD,
                        }
                    },
                ],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[moveit_config.robot_description],
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[moveit_config.to_dict(), {"use_sim_time": False}],
            ),
        ]
    )
