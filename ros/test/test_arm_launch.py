"""ROS 2 launch test: start the real arm nodes and check how they behave over ROS.

The unit tests check the Python code. This test checks the robot as ROS sees it: the launch file
starts, the nodes talk to each other, the arm reaches a target sent on a topic, refuses one it
can't reach without falling over, and everything shuts down cleanly.

    source /opt/ros/jazzy/setup.bash
    launch_test ros/test/test_arm_launch.py
"""

import math
import time
import unittest
from pathlib import Path

import launch_testing
import launch_testing.asserts
import pytest
import rclpy
from geometry_msgs.msg import Point
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

LAUNCH_FILE = Path(__file__).resolve().parents[1] / "arm.launch.py"


@pytest.mark.launch_test
def generate_test_description():
    arm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(LAUNCH_FILE)), launch_arguments={"rviz": "false"}.items()
    )
    return LaunchDescription([arm, launch_testing.actions.ReadyToTest()])


class TestArmOverRos(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("arm_launch_test")
        cls.tf = Buffer()
        cls.tf_listener = TransformListener(cls.tf, cls.node)
        cls.joint_msgs, cls.errors = [], []
        cls.node.create_subscription(JointState, "joint_states", cls.joint_msgs.append, 50)
        cls.node.create_subscription(Float64, "tracking_error", lambda m: cls.errors.append(m.data), 50)
        cls.target_pub = cls.node.create_publisher(Point, "target_point", 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def spin_until(self, condition, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def send_target(self, x: float, y: float) -> None:
        self.assertTrue(
            self.spin_until(lambda: self.target_pub.get_subscription_count() > 0, 15),
            "the arm node never subscribed to /target_point",
        )
        self.target_pub.publish(Point(x=x, y=y))

    def tool_position(self):
        try:
            t = self.tf.lookup_transform("base_link", "tool", Time(), timeout=Duration(seconds=0))
        except Exception:  # noqa: BLE001 - not available yet
            return None
        return t.transform.translation.x, t.transform.translation.y

    def test_1_joint_states_stream_at_50_hz(self):
        self.assertTrue(self.spin_until(lambda: self.joint_msgs, 20), "no /joint_states received")
        before = len(self.joint_msgs)
        self.spin_for(2.0)
        rate = (len(self.joint_msgs) - before) / 2.0
        self.assertGreater(rate, 35, f"/joint_states at only {rate:.0f} Hz (expected about 50)")
        self.assertEqual(list(self.joint_msgs[-1].name), ["joint1", "joint2"])

    def test_2_arm_reaches_a_target_sent_over_ros(self):
        self.send_target(0.5, 1.2)
        self.errors.clear()

        def arrived():
            tool = self.tool_position()
            return tool is not None and math.dist(tool, (0.5, 1.2)) < 0.002

        self.assertTrue(self.spin_until(arrived, 15), f"tool ended at {self.tool_position()}, not (0.5, 1.2)")
        self.assertTrue(self.errors, "no /tracking_error published during the move")
        self.assertLess(max(self.errors), 0.05, "tracking error above 5 cm during the move")

    def test_3_unreachable_target_is_refused_and_the_arm_holds_still(self):
        self.spin_for(1.0)
        held = self.joint_msgs[-1].position
        self.send_target(5.0, 5.0)  # far outside the 2 m reach
        self.spin_for(2.0)
        moved = max(abs(a - b) for a, b in zip(self.joint_msgs[-1].position, held, strict=True))
        self.assertLess(moved, 0.01, "the arm moved after an unreachable target")

    def test_4_node_still_works_after_the_bad_target(self):
        self.send_target(1.2, 0.3)

        def arrived():
            tool = self.tool_position()
            return tool is not None and math.dist(tool, (1.2, 0.3)) < 0.002

        self.assertTrue(self.spin_until(arrived, 15), "the arm stopped responding after a bad target")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
