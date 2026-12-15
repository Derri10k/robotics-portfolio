"""Gazebo arm + our C++ PID controller + the safety supervisor:

    ros2 launch ros/six_dof/safety/safety.launch.py            (with the Gazebo window)
    ros2 launch ros/six_dof/safety/safety.launch.py gui:=false (no window)

Then run the fault-injection tests in another window:
    python3 ros/six_dof/safety/fault_injection.py
"""

import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent
SIX_DOF = HERE.parent


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(SIX_DOF / "gazebo.launch.py")),
                launch_arguments={"gui": LaunchConfiguration("gui"), "controller": "pid"}.items(),
            ),
            ExecuteProcess(
                cmd=[sys.executable, str(HERE / "safety_supervisor.py")],
                output="screen",
                additional_env={"PYTHONUNBUFFERED": "1", "PATH": os.environ.get("PATH", "")},
            ),
        ]
    )
