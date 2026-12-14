"""Start everything with one command:
  ros2 launch ros/arm.launch.py

robot_state_publisher  reads the URDF + /joint_states and works out where every part is
arm_sim_node.py        our simulation + PID controller
rviz2                  the 3D viewer (set rviz:=false to skip it)
"""

import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "src"  # so the node can import our motion_control package


def generate_launch_description():
    urdf = (HERE / "two_link_arm.urdf").read_text()
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": urdf}],
            ),
            ExecuteProcess(
                cmd=[sys.executable, str(HERE / "arm_sim_node.py")],
                additional_env={"PYTHONPATH": f"{SRC}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"},
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(HERE / "arm.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
        ]
    )
