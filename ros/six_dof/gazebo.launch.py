"""Start the 6-DOF arm in Gazebo with ros2_control:

    ros2 launch ros/six_dof/gazebo.launch.py            (with the Gazebo window)
    ros2 launch ros/six_dof/gazebo.launch.py gui:=false (no window, uses less memory)

What starts:
  Gazebo                  physics simulation (gravity, masses, joint friction)
  robot_state_publisher   publishes the robot description and where each link is
  create                  puts the robot into the Gazebo world
  clock bridge            shares Gazebo's clock with ROS
  controller spawners     start joint_state_broadcaster and arm_controller
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = Path(__file__).resolve().parent


def generate_launch_description():
    urdf = (HERE / "six_dof_arm.urdf").read_text()
    urdf = urdf.replace("__CONTROLLERS_YAML__", str(HERE / "controllers.yaml"))

    gui = LaunchConfiguration("gui")
    gz_args = PythonExpression(["'-r -v 1 empty.sdf' if '", gui, "' == 'true' else '-r -s -v 1 empty.sdf'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            gazebo,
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
                arguments=["joint_state_broadcaster", "arm_controller", "--controller-manager-timeout", "60"],
            ),
        ]
    )
