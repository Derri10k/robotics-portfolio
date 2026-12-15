"""Fault-injection test campaign for the safety layer, on the live Gazebo arm.

Each scenario does something wrong on purpose and checks that the safety
supervisor responds correctly. Results go to results/fault_injection.md.

    1. normal move            accepted and completed
    2. joint limit            rejected before motion
    3. too fast               rejected before motion
    4. NaN in command         rejected before motion
    5. tool below table       rejected before motion
    6. sensor dropout         watchdog stops the arm
    7. emergency stop         arm brakes to a halt mid-move; new commands refused until reset
    8. collision              a box appears in the arm's path; the monitor stops the arm

Run it while safety.launch.py is running:
    python3 ros/six_dof/safety/fault_injection.py
"""

import subprocess
import sys
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from motion_control.numerical_ik import solve_ik  # noqa: E402
from motion_control.serial_arm import six_dof_arm  # noqa: E402
from motion_control.trajectory import QuinticTrajectory  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 7)]
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])


def tool_down_pose(x, y, z):
    T = np.eye(4)
    T[:3, :3] = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    T[:3, 3] = [x, y, z]
    return T


def make_trajectory(start, goal, duration, dt=0.05) -> JointTrajectory:
    traj = QuinticTrajectory(start, goal, duration)
    msg = JointTrajectory(joint_names=JOINTS)
    for t in np.arange(dt, duration + 1e-9, dt):
        s = traj.sample(t)
        p = JointTrajectoryPoint(positions=s.position.tolist(), velocities=s.velocity.tolist())
        p.time_from_start.sec = int(t)
        p.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        msg.points.append(p)
    return msg


class FaultInjector(Node):
    def __init__(self):
        super().__init__(
            "fault_injector", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]
        )
        self.events, self.state = [], "unknown"
        self.position = self.velocity = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/safety/events", lambda m: self.events.append(m.data), 50)
        self.create_subscription(String, "/safety/state", self.on_state, latched)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.command = self.create_publisher(JointTrajectory, "/safe/joint_trajectory", 10)
        self.estop = self.create_client(Trigger, "/safety/estop")
        self.reset_srv = self.create_client(Trigger, "/safety/reset")
        self.dropout = self.create_client(Trigger, "/safety/inject_dropout")

    def on_state(self, msg):
        self.state = msg.data

    def on_joints(self, msg):
        d = dict(zip(msg.name, zip(msg.position, msg.velocity)))
        if all(j in d for j in JOINTS):
            self.position = np.array([d[j][0] for j in JOINTS])
            self.velocity = np.array([d[j][1] for j in JOINTS])

    def sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sim_seconds: float):
        end = self.sim_now() + sim_seconds
        while self.sim_now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, condition, sim_timeout: float) -> bool:
        end = self.sim_now() + sim_timeout
        while self.sim_now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def call(self, client) -> Trigger.Response:
        client.wait_for_service(timeout_sec=30.0)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def send(self, msg) -> str:
        """Send a command and return the supervisor's answer (ACCEPTED/REJECTED ...)."""
        n = len(self.events)
        self.command.publish(msg)
        self.wait_until(lambda: len(self.events) > n, 5.0)
        return self.events[n] if len(self.events) > n else "no answer"

    def ensure_reset(self):
        """Wait for the arm to be still, then clear any stop. Tries a few times."""
        for _ in range(10):
            self.wait_until(lambda: self.velocity is not None and np.all(np.abs(self.velocity) < 0.05), 5.0)
            if self.call(self.reset_srv).success and self.wait_until(lambda: self.state == "NORMAL", 2.0):
                return
            self.spin_for(0.5)
        raise RuntimeError(f"Could not reset the safety supervisor: {self.state}")


def spawn_box(name, x, y, z, size):
    sdf = (
        f"<sdf version='1.9'><model name='{name}'><static>true</static><link name='link'>"
        f"<collision name='c'><geometry><box><size>{size} {size} {size}</size></box></geometry></collision>"
        f"<visual name='v'><geometry><box><size>{size} {size} {size}</size></box></geometry>"
        "<material><diffuse>0.9 0.6 0.1 1</diffuse><ambient>0.9 0.6 0.1 1</ambient></material></visual>"
        "</link></model></sdf>"
    )
    cmd = [
        "ros2",
        "run",
        "ros_gz_sim",
        "create",
        "-string",
        sdf,
        "-name",
        name,
        "-x",
        str(x),
        "-y",
        str(y),
        "-z",
        str(z),
    ]
    subprocess.run(cmd, check=False, capture_output=True, timeout=60)


def main():
    arm = six_dof_arm()
    above = solve_ik(arm, tool_down_pose(-0.50, -0.30, 0.30), initial_guess=HOME).q
    low = solve_ik(arm, tool_down_pose(-0.50, -0.30, 0.08), initial_guess=above).q

    rclpy.init()
    node = FaultInjector()
    results = []

    def record(name, expected, passed, observed):
        results.append((name, expected, passed, observed))
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {observed}")

    try:
        print("Waiting for the arm and the safety supervisor...")
        if not node.wait_until(lambda: node.position is not None and node.state != "unknown", 120.0):
            raise RuntimeError("No data. Is safety.launch.py running?")
        node.ensure_reset()

        # 1. Normal move
        answer = node.send(make_trajectory(node.position, above, 2.5))
        node.spin_for(3.5)
        err = np.degrees(np.abs(node.position - above).max())
        record(
            "1. normal move",
            "accepted, arrives",
            answer.startswith("ACCEPTED") and err < 1.0,
            f"{answer}; final error {err:.2f} deg",
        )

        # 2-5. Bad commands, rejected before any motion
        bad_limit = above.copy()
        bad_limit[1] = 0.5  # joint2 soft limit is 0
        bad_fast = above.copy()
        bad_fast[0] += 1.5
        nan_msg = make_trajectory(node.position, low, 2.0)
        nan_msg.points[10].positions[2] = float("nan")
        bad_floor = above.copy()
        bad_floor[1] = -0.35
        for name, msg, rule in [
            ("2. joint limit", make_trajectory(node.position, bad_limit, 6.0), "joint_limit"),
            ("3. too fast", make_trajectory(node.position, bad_fast, 0.4), "velocity"),
            ("4. NaN in command", nan_msg, "not_a_number"),
            ("5. tool below table", make_trajectory(node.position, bad_floor, 6.0), "tool_height"),
        ]:
            # Let the arm settle first, so small leftover wobble isn't counted as "moving".
            node.wait_until(lambda: np.all(np.abs(node.velocity) < 0.01), 3.0)
            before = node.position.copy()
            answer = node.send(msg)
            node.spin_for(0.5)
            moved = np.degrees(np.abs(node.position - before).max())
            # A command that got through would move the arm by tens of degrees; 2 deg allows for settling noise.
            ok = answer.startswith("REJECTED") and rule in answer.split(":")[0] and moved < 2.0
            record(name, f"rejected ({rule})", ok, f"{answer}; arm moved {moved:.2f} deg")

        # 6. Sensor dropout -> watchdog
        node.call(node.dropout)
        t0 = node.sim_now()
        stopped = node.wait_until(lambda: node.state.startswith("STOPPED: watchdog"), 3.0)
        record(
            "6. sensor dropout", "watchdog stop", stopped, f"{node.state} after {node.sim_now() - t0:.2f} s"
        )
        node.ensure_reset()

        # 7. Emergency stop mid-move (a big, fast swing of the base joint)
        swing = node.position.copy()
        swing[0] -= 1.2
        node.send(make_trajectory(node.position, swing, 3.0))
        node.spin_for(1.2)
        speed_before = float(np.abs(node.velocity).max())
        t0 = node.sim_now()
        node.call(node.estop)
        halted = node.wait_until(lambda: np.all(np.abs(node.velocity) < 0.02), 5.0)
        stop_time = node.sim_now() - t0
        refused = node.send(make_trajectory(node.position, above, 3.0)).startswith("REJECTED latched")
        record(
            "7. emergency stop",
            "halts, refuses new moves until reset",
            halted and refused and stop_time < 1.5,
            f"was moving at {speed_before:.2f} rad/s, halted in {stop_time:.2f} s; new command refused: {refused}",
        )
        node.ensure_reset()

        # 8. Collision: a box appears in the path of the next move
        node.send(make_trajectory(node.position, above, 3.0))
        node.spin_for(3.5)
        spawn_box("obstacle", -0.50, -0.30, 0.16, 0.12)
        node.spin_for(1.0)
        t0 = node.sim_now()
        node.send(make_trajectory(node.position, low, 2.5))
        # Hitting the box either drags the arm off its plan (tracking error) or knocks a joint (over-speed).
        detected = node.wait_until(
            lambda: node.state.startswith(("STOPPED: tracking error", "STOPPED: over-speed")), 5.0
        )
        detect_time = node.sim_now() - t0
        halted = node.wait_until(lambda: np.all(np.abs(node.velocity) < 0.02), 5.0)
        record(
            "8. collision",
            "monitor stops the arm",
            detected and halted,
            f"{node.state} ({detect_time:.2f} s after the move started)",
        )

    finally:
        passed = sum(r[2] for r in results)
        lines = [
            "# Fault Injection Results",
            "",
            "Live Gazebo arm, our C++ PID torque controller, and the safety supervisor.",
            "Each scenario does something wrong on purpose and checks the response.",
            "",
            f"**{passed} of {len(results)} scenarios passed.**",
            "",
            "| scenario | expected | result | observed |",
            "|---|---|---|---|",
        ]
        lines += [f"| {n} | {e} | {'PASS' if p else 'FAIL'} | {o} |" for n, e, p, o in results]
        (ROOT / "results").mkdir(exist_ok=True)
        (ROOT / "results" / "fault_injection.md").write_text("\n".join(lines) + "\n")
        print(f"\n{passed}/{len(results)} scenarios passed. Saved results/fault_injection.md")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if passed != len(results) or len(results) < 8:
            sys.exit(1)


if __name__ == "__main__":
    main()
