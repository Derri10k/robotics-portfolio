"""ROS 2 node: our simulated arm, controlled by PID, talking over ROS topics.

What it does, 50 times per second:
  1. Runs the motor simulation and PID controller (the same code from steps 3-5).
  2. Publishes the arm's joint angles on /joint_states, so RViz can draw it.
  3. Publishes the tip tracking error on /tracking_error.

It listens on /target_point: send it an (x, y) point and the arm plans a smooth
trajectory there and follows it. With no commands, it tours some waypoints.
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from motion_control import end_effector_position
from motion_control.inverse_kinematics import UnreachableError, inverse_kinematics_2link
from motion_control.pid import PIDController
from motion_control.robot_model import two_link_arm
from motion_control.tracking import default_arm_sim
from motion_control.trajectory import QuinticTrajectory

PUBLISH_RATE_HZ = 50
SIM_STEPS_PER_TICK = 20  # 20 physics steps of 1 ms per 20 ms tick
SIM_DT = 1.0 / (PUBLISH_RATE_HZ * SIM_STEPS_PER_TICK)
DEMO_WAYPOINTS = [(1.4, -0.4), (-0.3, 1.3), (-1.2, -0.6)]


class ArmSimNode(Node):
    def __init__(self):
        super().__init__("arm_sim")
        self.arm = two_link_arm()
        self.pid = PIDController(kp=160, ki=100, kd=16, output_limit=50)
        self.sim = default_arm_sim(inverse_kinematics_2link(self.arm, DEMO_WAYPOINTS[0]))
        self.demo_index = 0
        self.demo_mode = True
        self.trajectory = None
        self.sim_time = 0.0
        self.traj_start_time = 0.0
        self.idle_since = 0.0

        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.error_pub = self.create_publisher(Float64, "tracking_error", 10)
        self.create_subscription(Point, "target_point", self.on_target, 10)
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self.tick)
        self.get_logger().info("Arm simulation running. Send targets on /target_point.")

    def plan_to(self, x, y) -> bool:
        try:
            goal = inverse_kinematics_2link(self.arm, (x, y))
        except UnreachableError as err:
            self.get_logger().warn(str(err))
            return False
        self.trajectory = QuinticTrajectory(self.sim.position, goal, duration=2.0)
        self.traj_start_time = self.sim_time
        self.pid.reset()
        self.get_logger().info(f"Moving to ({x:.2f}, {y:.2f})")
        return True

    def on_target(self, msg: Point):
        self.demo_mode = False  # a human is in charge now
        self.plan_to(msg.x, msg.y)

    def tick(self):
        # In demo mode, pick the next waypoint once the last move has finished.
        if self.demo_mode and self.sim_time - self.idle_since > 0.5 and self.is_idle():
            self.demo_index = (self.demo_index + 1) % len(DEMO_WAYPOINTS)
            self.plan_to(*DEMO_WAYPOINTS[self.demo_index])

        for _ in range(SIM_STEPS_PER_TICK):
            if self.trajectory is None:
                desired_pos, desired_vel = self.sim.position.copy(), np.zeros(2)
            else:
                point = self.trajectory.sample(self.sim_time - self.traj_start_time)
                desired_pos, desired_vel = point.position, point.velocity
            torque = self.pid.update(desired_pos - self.sim.position, desired_vel - self.sim.velocity, SIM_DT)
            self.sim.step(torque, SIM_DT)
            self.sim_time += SIM_DT

        if self.trajectory is not None and self.is_idle() and self.idle_since < self.traj_start_time:
            self.idle_since = self.sim_time

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["joint1", "joint2"]
        msg.position = [float(v) for v in self.sim.position]
        msg.velocity = [float(v) for v in self.sim.velocity]
        self.joint_pub.publish(msg)

        if self.trajectory is not None:
            desired = self.trajectory.sample(self.sim_time - self.traj_start_time).position
            error = np.linalg.norm(
                end_effector_position(self.arm, desired) - end_effector_position(self.arm, self.sim.position)
            )
            self.error_pub.publish(Float64(data=float(error)))

    def is_idle(self) -> bool:
        if self.trajectory is None:
            return True
        return self.sim_time - self.traj_start_time > self.trajectory.duration + 0.3


def main():
    rclpy.init()
    node = ArmSimNode()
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
