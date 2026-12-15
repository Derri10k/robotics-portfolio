"""Safety supervisor: the only way commands reach the arm.

    you / planners --> /safe/joint_trajectory --> [safety supervisor] --> /pid_controller/joint_trajectory

Before motion: every trajectory is checked (joint limits, speed, acceleration,
jumps, NaN, tool above the table). Bad ones are rejected and never reach the arm.

During motion: the live controller state is watched. Over-speed, falling too far
behind the plan (e.g. a collision), NaN readings or missing data trigger a
controlled safe stop that LATCHES until someone calls /safety/reset.

Topics and services:
    /safe/joint_trajectory   (in)  trajectory_msgs/JointTrajectory
    /safety/events           (out) std_msgs/String, one line per decision
    /safety/state            (out) std_msgs/String, NORMAL or STOPPED: reason
    /safety/estop            std_srvs/Trigger   emergency stop
    /safety/reset            std_srvs/Trigger   clear a stop (only when the arm is still)
    /safety/inject_dropout   std_srvs/Trigger   TEST ONLY: ignore sensor data for 1 s
"""

import sys
from pathlib import Path

import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

from motion_control.safety import SafetyMonitor, State, default_limits, safe_stop_target, validate_trajectory  # noqa: E402
from motion_control.serial_arm import six_dof_arm  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 7)]
CONTROLLER = "pid_controller"


def to_seconds(duration) -> float:
    return duration.sec + duration.nanosec * 1e-9


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__(
            "safety_supervisor", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]
        )
        self.arm = six_dof_arm()
        self.limits = default_limits()
        self.monitor = SafetyMonitor(self.limits)
        self.position = None
        self.velocity = None
        self.dropout_until = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, "/safety/state", latched)
        self.events_pub = self.create_publisher(String, "/safety/events", 50)
        self.command_pub = self.create_publisher(JointTrajectory, f"/{CONTROLLER}/joint_trajectory", 10)
        self.create_subscription(JointTrajectory, "/safe/joint_trajectory", self.on_command, 10)
        self.create_subscription(
            JointTrajectoryControllerState, f"/{CONTROLLER}/controller_state", self.on_state, 20
        )
        self.create_service(Trigger, "/safety/estop", self.on_estop)
        self.create_service(Trigger, "/safety/reset", self.on_reset)
        self.create_service(Trigger, "/safety/inject_dropout", self.on_inject_dropout)
        self.create_timer(0.05, self.on_watchdog)
        self.publish_state()
        self.get_logger().info("Safety supervisor ready. Send commands to /safe/joint_trajectory")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, text: str):
        self.events_pub.publish(String(data=text))
        if text.startswith(("REJECTED", "STOPPED")):
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def publish_state(self):
        text = "NORMAL" if self.monitor.state is State.NORMAL else f"STOPPED: {self.monitor.reason}"
        self.state_pub.publish(String(data=text))

    # ---- commands ---------------------------------------------------------------
    def on_command(self, msg: JointTrajectory):
        if self.monitor.state is State.STOPPED:
            self.event(
                f"REJECTED latched: robot is stopped ({self.monitor.reason}); call /safety/reset first"
            )
            return
        if list(msg.joint_names) != JOINTS:
            self.event(f"REJECTED joint_names: expected {JOINTS}")
            return
        if self.position is None:
            self.event("REJECTED no_state: no joint data yet")
            return
        times = [to_seconds(p.time_from_start) for p in msg.points]
        positions = [list(p.positions) for p in msg.points]
        velocities = (
            [list(p.velocities) for p in msg.points]
            if all(len(p.velocities) == 6 for p in msg.points)
            else None
        )
        violations = validate_trajectory(
            self.arm, self.limits, times, positions, velocities, start=self.position
        )
        if violations:
            rules = ", ".join(sorted({v.rule for v in violations}))
            first = violations[0]
            self.event(
                f"REJECTED {rules}: {first.detail} (point {first.point}, {len(violations)} problems total)"
            )
            return
        self.command_pub.publish(msg)
        self.event(f"ACCEPTED {len(msg.points)} points, {times[-1]:.1f} s")

    # ---- monitoring -------------------------------------------------------------
    def on_state(self, msg: JointTrajectoryControllerState):
        now = self.now()
        if now < self.dropout_until:
            return  # injected fault: pretend the data never arrived
        self.position = np.array(msg.feedback.positions)
        self.velocity = np.array(msg.feedback.velocities)
        reason = self.monitor.check(now, self.position, self.velocity, np.array(msg.error.positions))
        if reason:
            self.safe_stop(reason)

    def on_watchdog(self):
        reason = self.monitor.check_watchdog(self.now())
        if reason:
            self.safe_stop(reason)

    def safe_stop(self, reason: str):
        """Brake every joint smoothly to a halt, then hold. Category 2 stop in industrial terms."""
        if self.position is not None:
            target, stop_time = safe_stop_target(self.position, self.velocity, self.limits.stop_deceleration)
            point = JointTrajectoryPoint(positions=target.tolist(), velocities=[0.0] * 6)
            point.time_from_start.sec = int(stop_time)
            point.time_from_start.nanosec = int((stop_time % 1) * 1e9)
            self.command_pub.publish(JointTrajectory(joint_names=JOINTS, points=[point]))
        self.event(f"STOPPED {reason}")
        self.publish_state()

    # ---- services ---------------------------------------------------------------
    def on_estop(self, request, response):
        if self.monitor.trigger(self.now(), "emergency stop requested"):
            self.safe_stop("emergency stop requested")
        response.success = True
        response.message = "stopped"
        return response

    def on_reset(self, request, response):
        if self.velocity is not None and np.any(np.abs(self.velocity) > 0.1):
            response.success = False
            response.message = "arm is still moving; wait until it stops"
            return response
        self.monitor.reset(self.now())
        self.event("RESET robot may move again")
        self.publish_state()
        response.success = True
        response.message = "reset"
        return response

    def on_inject_dropout(self, request, response):
        self.dropout_until = self.now() + 1.0
        self.event("FAULT_INJECTED sensor dropout for 1.0 s")
        response.success = True
        response.message = "ignoring sensor data for 1 s"
        return response


def main():
    rclpy.init()
    node = SafetySupervisor()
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
