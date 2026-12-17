"""ROS 2 launch test: start the live fleet manager and check it over ROS.

It runs six robots and four drop-off stations at 20x real time, watches every /fleet/status message, breaks a robot through
the /fleet/breakdown topic, adds a burst of orders, and checks that the fleet stays safe and keeps
delivering throughout.

    source /opt/ros/jazzy/setup.bash
    launch_test ros/test/test_fleet_launch.py
"""

import json
import time
import unittest
from pathlib import Path

import launch_testing
import launch_testing.asserts
import pytest
import rclpy
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32, String

LAUNCH_FILE = Path(__file__).resolve().parents[1] / "fleet" / "fleet.launch.py"


@pytest.mark.launch_test
def generate_test_description():
    fleet = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(LAUNCH_FILE)),
        launch_arguments={"rviz": "false", "speed": "20.0", "repair_time": "600", "drop_offs": "4"}.items(),
    )
    return LaunchDescription([fleet, launch_testing.actions.ReadyToTest()])


class TestFleetOverRos(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("fleet_launch_test")
        cls.statuses, cls.maps = [], []
        cls.node.create_subscription(
            String, "/fleet/status", lambda m: cls.statuses.append(json.loads(m.data)), 50
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(OccupancyGrid, "/fleet/map", cls.maps.append, latched)
        cls.breakdown_pub = cls.node.create_publisher(Int32, "/fleet/breakdown", 10)
        cls.orders_pub = cls.node.create_publisher(Int32, "/fleet/add_orders", 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def publish(self, publisher, value: int) -> None:
        self.assertTrue(self.spin_until(lambda: publisher.get_subscription_count() > 0, 15))
        publisher.publish(Int32(data=value))

    def latest(self) -> dict:
        return self.statuses[-1]

    def test_1_map_is_published_for_late_joiners(self):
        self.assertTrue(self.spin_until(lambda: self.maps, 20), "no /fleet/map received")
        grid = self.maps[-1]
        self.assertGreater(grid.info.width * grid.info.height, 100)
        self.assertIn(100, grid.data, "the map has no shelves")
        self.assertIn(0, grid.data, "the map has no free floor")

    def test_2_fleet_runs_and_delivers(self):
        self.assertTrue(self.spin_until(lambda: self.statuses, 20), "no /fleet/status received")
        self.assertTrue(
            self.spin_until(lambda: self.latest()["delivered"] >= 3, 60),
            f"only {self.latest()['delivered']} orders delivered by t={self.latest()['time_s']} s",
        )
        self.assertEqual(len(self.latest()["robots"]), 6)

    def test_3_breakdown_over_ros_is_handled(self):
        self.publish(self.breakdown_pub, 0)
        self.assertTrue(
            self.spin_until(lambda: self.latest()["robots"][0]["activity"] == "broken", 15),
            "robot 0 never showed as broken",
        )
        delivered = self.latest()["delivered"]
        self.assertTrue(
            self.spin_until(lambda: self.latest()["delivered"] >= delivered + 3, 60),
            "the other robots stopped delivering after the breakdown",
        )

    def test_4_burst_of_orders_is_queued_and_worked_off(self):
        before = self.latest()["waiting"]
        self.publish(self.orders_pub, 30)
        self.assertTrue(
            self.spin_until(lambda: self.latest()["waiting"] >= before + 20, 15), "the orders never arrived"
        )
        peak = max(s["waiting"] for s in self.statuses[-20:])
        self.assertTrue(
            self.spin_until(lambda: self.latest()["waiting"] <= peak - 20, 60), "the queue is not going down"
        )

    def test_5_bad_robot_id_does_not_crash_the_node(self):
        self.publish(self.breakdown_pub, 99)
        count = len(self.statuses)
        self.assertTrue(self.spin_until(lambda: len(self.statuses) > count + 20, 15), "the node stopped")

    def test_6_no_collisions_in_any_status_message(self):
        self.assertGreater(len(self.statuses), 100)
        times = [s["time_s"] for s in self.statuses]
        self.assertEqual(times, sorted(times), "simulation time went backwards")
        self.assertEqual(max(s["collisions"] for s in self.statuses), 0, "robots collided")
        for s in self.statuses:
            for robot in s["robots"]:
                self.assertGreater(robot["battery"], 0, f"robot {robot['id']} ran flat at t={s['time_s']} s")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
