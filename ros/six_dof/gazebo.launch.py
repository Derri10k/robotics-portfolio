"""Start the 6-DOF arm in Gazebo with ros2_control:

    ros2 launch ros/six_dof/gazebo.launch.py                    standard trajectory controller
    ros2 launch ros/six_dof/gazebo.launch.py controller:=pid    OUR C++ PID torque controller
    add gui:=false to run without the Gazebo window (uses less memory)

What starts:
  Gazebo                  physics simulation (gravity, masses, joint friction)
  robot_state_publisher   publishes the robot description and where each link is
  create                  puts the robot into the Gazebo world
  clock bridge            shares Gazebo's clock with ROS
  controller spawner      starts joint_state_broadcaster and the chosen arm controller
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = Path(__file__).resolve().parent

# controller choice -> (robot description, controller config, controller name)
SETUPS = {
    "trajectory": ("six_dof_arm.urdf", "controllers.yaml", "arm_controller"),
    "pid": ("six_dof_arm_effort.urdf", "controllers_pid.yaml", "pid_controller"),
}


def launch_setup(context):
    choice = LaunchConfiguration("controller").perform(context)
    if choice not in SETUPS:
        raise ValueError(f"controller must be one of {list(SETUPS)}, got '{choice}'")
    urdf_file, yaml_file, controller = SETUPS[choice]
    urdf = (HERE / urdf_file).read_text().replace("__CONTROLLERS_YAML__", str(HERE / yaml_file))

    gui = LaunchConfiguration("gui").perform(context) == "true"
    gz_args = "-r -v 1 empty.sdf" if gui else "-r -s -v 1 empty.sdf"

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": urdf, "use_sim_time": True}],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-topic", "robot_description", "-name", "six_dof_arm"],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", controller, "--controller-manager-timeout", "60"],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("controller", default_value="trajectory", choices=list(SETUPS)),
            OpaqueFunction(function=launch_setup),
        ]
    )
