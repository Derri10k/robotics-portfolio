"""ROS 2 node: the warehouse fleet, live, with everything visible in RViz.

It runs the fleet manager and simulator from src/fleet in real time and
publishes on standard ROS 2 message types:

    /fleet/map        nav_msgs/OccupancyGrid       the warehouse floor (shelves = occupied)
    /fleet/markers    visualization_msgs/MarkerArray  robots, booked routes, loads, stations, labels
    /fleet/status     std_msgs/String              JSON summary: time, deliveries, queue, every robot

You can talk to it while it runs:

    /fleet/add_orders  std_msgs/Int32   add N random orders right now
    /fleet/breakdown   std_msgs/Int32   break robot N now (it is repaired after repair_time seconds)

Parameters: robots, drop_offs (2 or 4), traffic (reserve/none), strategy,
orders_per_hour, speed (simulated seconds per real second), repair_time, seed.
"""

import json
import random

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, Int32, String
from visualization_msgs.msg import Marker, MarkerArray

from fleet.manager import FleetManager
from fleet.simulator import FleetSimulator, make_fleet
from fleet.visual import COLORS, cell_center, occupancy_data, robot_activity, status
from fleet.warehouse import default_warehouse, four_drop_off_warehouse

FRAME = "map"


def color(rgb, alpha=1.0):
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(alpha))


class FleetNode(Node):
    def __init__(self):
        super().__init__("fleet_manager")
        self.declare_parameter("robots", 6)
        self.declare_parameter("drop_offs", 2)
        self.declare_parameter("traffic", "reserve")
        self.declare_parameter("strategy", "optimal")
        self.declare_parameter("orders_per_hour", 300.0)
        self.declare_parameter("speed", 4.0)
        self.declare_parameter("repair_time", 60)
        self.declare_parameter("seed", 0)
        p = {name: self.get_parameter(name).value for name in [
            "robots", "drop_offs", "traffic", "strategy", "orders_per_hour", "speed", "repair_time", "seed"
        ]}  # fmt: skip

        self.warehouse = four_drop_off_warehouse() if p["drop_offs"] == 4 else default_warehouse()
        self.sim = FleetSimulator(
            self.warehouse, make_fleet(self.warehouse, p["robots"]), charge_threshold=15,
            traffic=p["traffic"], reserve=15,
        )  # fmt: skip
        self.manager = FleetManager(self.sim, [], p["strategy"])
        self.rng = random.Random(p["seed"])
        self.order_rate = p["orders_per_hour"] / 3600  # orders per simulated second
        self.repair_time = p["repair_time"]
        self.picks = self.warehouse.pick_points()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "/fleet/map", latched)
        self.marker_pub = self.create_publisher(MarkerArray, "/fleet/markers", 10)
        self.status_pub = self.create_publisher(String, "/fleet/status", 10)
        self.create_subscription(Int32, "/fleet/add_orders", self.on_add_orders, 10)
        self.create_subscription(Int32, "/fleet/breakdown", self.on_breakdown, 10)

        self.publish_map()
        self.create_timer(1.0 / p["speed"], self.tick)
        self.get_logger().info(
            f"Fleet of {p['robots']} robots, {len(self.warehouse.drop_offs)} drop-offs, "
            f"traffic={p['traffic']}, {p['speed']}x real time"
        )

    # ----- inputs ---------------------------------------------------------------

    def add_random_order(self):
        self.manager.add_order(self.rng.choice(self.picks), self.rng.choice(self.warehouse.drop_offs))

    def on_add_orders(self, msg):
        for _ in range(max(0, msg.data)):
            self.add_random_order()
        self.get_logger().info(f"Added {msg.data} orders")

    def on_breakdown(self, msg):
        if not 0 <= msg.data < len(self.sim.robots):
            self.get_logger().warn(f"No robot {msg.data}")
            return
        if self.sim.break_robot(self.sim.robots[msg.data], self.repair_time):
            self.get_logger().warn(f"Robot {msg.data} broke down (repair in {self.repair_time} s)")

    # ----- the loop -------------------------------------------------------------

    def tick(self):
        if self.rng.random() < self.order_rate:
            self.add_random_order()
        events_before = len(self.sim.events)
        self.manager.step()
        for event in self.sim.events[events_before:]:
            if "BREAKDOWN" in event.text or "watchdog" in event.text or "re-planned" in event.text:
                self.get_logger().info(f"t={event.tick}s robot {event.robot_id}: {event.text}")
        self.publish_markers()
        self.status_pub.publish(String(data=json.dumps(status(self.manager))))

    # ----- outputs --------------------------------------------------------------

    def publish_map(self):
        grid = OccupancyGrid()
        grid.header.frame_id = FRAME
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = 1.0
        grid.info.width = self.warehouse.cols
        grid.info.height = self.warehouse.rows
        grid.info.origin.orientation.w = 1.0
        grid.data = occupancy_data(self.warehouse)
        self.map_pub.publish(grid)

    def marker(self, ns, mid, kind, cell=None, scale=(1.0, 1.0, 1.0), rgb=(1, 1, 1), z=0.0, alpha=1.0):
        m = Marker()
        m.header.frame_id = FRAME
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        if cell is not None:
            m.pose.position.x, m.pose.position.y = cell_center(cell, self.warehouse)
        m.pose.position.z = float(z)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
        m.color = color(rgb, alpha)
        return m

    def publish_markers(self):
        markers = MarkerArray()
        w = self.warehouse
        stations = [
            (w.chargers, COLORS["charging"]),
            (w.drop_offs, (1.0, 0.6, 0.0)),
            (w.parking, (0.85, 0.85, 0.85)),
        ]
        mid = 0
        for cells, rgb in stations:
            for cell in cells:
                markers.markers.append(self.marker("stations", mid, Marker.CUBE, cell, (0.9, 0.9, 0.02), rgb))
                mid += 1

        for robot in self.sim.robots:
            i = robot.robot_id
            activity = robot_activity(robot, self.manager)
            rgb = COLORS[activity]
            markers.markers.append(
                self.marker("robots", i, Marker.CYLINDER, robot.cell, (0.7, 0.7, 0.4), rgb, z=0.2)
            )

            load = self.marker(
                "loads", i, Marker.CUBE, robot.cell, (0.35, 0.35, 0.25), (1.0, 0.84, 0.0), z=0.55
            )
            if activity != "carrying":
                load.action = Marker.DELETE
            markers.markers.append(load)

            label = self.marker(
                "labels", i, Marker.TEXT_VIEW_FACING, robot.cell, (0.5, 0.5, 0.45), (1, 1, 1), z=1.0
            )
            label.pose.position.y += 0.7  # just above the robot, so the text doesn't hide it
            label.text = f"R{i} {robot.battery:.0f}%"
            markers.markers.append(label)

            route = self.marker(
                "routes", i, Marker.LINE_STRIP, None, (0.08, 0.0, 0.0), rgb, z=0.05, alpha=0.8
            )
            cells = [robot.cell, *robot.route]
            if len(cells) < 2:
                route.action = Marker.DELETE
            for cell in cells:
                x, y = cell_center(cell, w)
                route.points.append(Point(x=x, y=y, z=0.05))
            markers.markers.append(route)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = FleetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
