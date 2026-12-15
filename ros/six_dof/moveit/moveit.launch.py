"""Gazebo arm + MoveIt 2 motion planning in one command:

    ros2 launch ros/six_dof/moveit/moveit.launch.py              Gazebo window + RViz planning view
    ros2 launch ros/six_dof/moveit/moveit.launch.py gui:=false   no windows (uses much less memory)

Then, in another window, run the obstacle demo:
    python3 ros/six_dof/moveit/obstacle_demo.py
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
SIX_DOF = HERE.parent


def load_yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text())


def moveit_parameters() -> dict:
    urdf = (
        (SIX_DOF / "six_dof_arm.urdf")
        .read_text()
        .replace("__CONTROLLERS_YAML__", str(SIX_DOF / "controllers.yaml"))
    )
    defaults = Path(get_package_share_directory("moveit_configs_utils")) / "default_configs"
    ompl = load_yaml(defaults / "ompl_planning.yaml")
    ompl.update(load_yaml(defaults / "ompl_defaults.yaml"))
    params = {
        "robot_description": urdf,
        "robot_description_semantic": (HERE / "six_dof_arm.srdf").read_text(),
        "robot_description_kinematics": load_yaml(HERE / "kinematics.yaml"),
        "robot_description_planning": load_yaml(HERE / "joint_limits.yaml"),
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "use_sim_time": True,
    }
    params.update(load_yaml(HERE / "moveit_controllers.yaml"))
    return params


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    params = moveit_parameters()
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            # Gazebo + ros2_control with the standard trajectory controller (from step 10)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(SIX_DOF / "gazebo.launch.py")),
                launch_arguments={"gui": gui, "controller": "trajectory"}.items(),
            ),
            # MoveIt's planning server
            Node(
                package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[params]
            ),
            # RViz with the MotionPlanning panel
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(HERE / "moveit.rviz")],
                parameters=[
                    {
                        k: params[k]
                        for k in (
                            "robot_description",
                            "robot_description_semantic",
                            "robot_description_kinematics",
                            "robot_description_planning",
                        )
                    },
                    {"use_sim_time": True},
                ],
                condition=IfCondition(gui),
            ),
        ]
    )
