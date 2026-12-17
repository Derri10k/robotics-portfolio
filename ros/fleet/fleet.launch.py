"""Start the live warehouse fleet with one command:
  ros2 launch ros/fleet/fleet.launch.py

fleet_node.py   the fleet manager + simulator, publishing the map, robots and routes
rviz2           the viewer (set rviz:=false to skip it)

Options, for example:  ros2 launch ros/fleet/fleet.launch.py robots:=8 drop_offs:=4 speed:=8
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
ROOT = HERE.parents[1]
SRC = ROOT / "src"  # so the node can import the fleet package
VENV_PYTHON = ROOT / ".venv" / "bin" / "python"  # has scipy; falls back to the system Python in CI
PYTHON = str(VENV_PYTHON) if VENV_PYTHON.exists() else sys.executable

ARGS = {
    "robots": "6",
    "drop_offs": "2",
    "traffic": "reserve",
    "speed": "4.0",
    "orders_per_hour": "300.0",
    "repair_time": "60",
}


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            *[DeclareLaunchArgument(name, default_value=value) for name, value in ARGS.items()],
            ExecuteProcess(
                cmd=[
                    PYTHON,
                    str(HERE / "fleet_node.py"),
                    "--ros-args",
                    *sum(
                        (["-p", [f"{name}:=", LaunchConfiguration(name)]] for name in ARGS),
                        [],
                    ),
                ],
                additional_env={"PYTHONPATH": f"{SRC}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"},
                output="screen",
            ),
            # RViz needs the "map" frame to exist: anchor it to the world.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--frame-id", "world", "--child-frame-id", "map"],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(HERE / "fleet.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
        ]
    )
