"""Plan a pick-and-place motion with the Python motion stack and run it on the Gazebo arm.

    1. Numerical IK turns each tool pose into joint angles.
    2. Quintic trajectories join them smoothly.
    3. The whole path is sent to the running controller:
         trajectory: ros2_control's standard joint_trajectory_controller (FollowJointTrajectory action)
         pid:        the C++ PidEffortController (a JointTrajectory message on a topic)
    4. While it runs, the script records the controller's tracking error and torques, then
       save a plot and a markdown table in results/.

Run it while gazebo.launch.py is running:
    python3 ros/six_dof/send_trajectory.py                    (standard trajectory controller)
    python3 ros/six_dof/send_trajectory.py --controller pid   (the C++ PID torque controller)
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from motion_control.numerical_ik import solve_ik  # noqa: E402
from motion_control.serial_arm import six_dof_arm  # noqa: E402
from motion_control.trajectory import QuinticTrajectory  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 7)]
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
SEGMENT_SECONDS = 2.5
SAMPLE_DT = 0.05
CONTROLLERS = {"trajectory": "arm_controller", "pid": "pid_controller"}


def tool_down_pose(x, y, z):
    """A 4x4 pose with the tool at (x, y, z) pointing straight down (same as at HOME)."""
    T = np.eye(4)
    T[:3, :3] = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    T[:3, 3] = [x, y, z]
    return T


# A pick-and-place routine: above pick, down, up, above place, down, up.
TASK = [
    ("above pick", tool_down_pose(-0.50, -0.30, 0.30)),
    ("pick", tool_down_pose(-0.50, -0.30, 0.10)),
    ("lift", tool_down_pose(-0.50, -0.30, 0.30)),
    ("above place", tool_down_pose(-0.35, 0.35, 0.30)),
    ("place", tool_down_pose(-0.35, 0.35, 0.12)),
    ("retreat", tool_down_pose(-0.35, 0.35, 0.30)),
]


def plan(arm):
    """Return the sampled trajectory (starting and ending at HOME) as JointTrajectoryPoints."""
    waypoints, q = [HOME], HOME
    for name, pose in TASK:
        result = solve_ik(arm, pose, initial_guess=q)  # warm start = smooth, nearby solutions
        if not result.success:
            raise RuntimeError(f"No IK solution for '{name}'")
        q = result.q
        waypoints.append(q)
    waypoints.append(HOME)

    points, t0 = [], 0.0
    for start, goal in zip(waypoints[:-1], waypoints[1:]):
        segment = QuinticTrajectory(start, goal, SEGMENT_SECONDS)
        for t in np.arange(SAMPLE_DT, SEGMENT_SECONDS + 1e-9, SAMPLE_DT):
            s = segment.sample(t)
            p = JointTrajectoryPoint()
            p.positions = s.position.tolist()
            p.velocities = s.velocity.tolist()
            p.accelerations = s.acceleration.tolist()
            total = t0 + t
            p.time_from_start.sec = int(total)
            p.time_from_start.nanosec = int(round((total - int(total)) * 1e9))
            points.append(p)
        t0 += SEGMENT_SECONDS
    return points


class TrajectorySender(Node):
    def __init__(self, controller: str):
        super().__init__(
            "trajectory_sender", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]
        )
        self.controller = controller
        self.times, self.errors, self.efforts = [], [], []
        self.create_subscription(
            JointTrajectoryControllerState, f"/{controller}/controller_state", self.on_state, 50
        )
        if controller == "arm_controller":
            self.client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        else:
            self.publisher = self.create_publisher(JointTrajectory, f"/{controller}/joint_trajectory", 10)

    def on_state(self, msg):
        if msg.error.positions:
            self.times.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            self.errors.append(list(msg.error.positions))
            self.efforts.append(list(msg.output.effort) if msg.output.effort else [np.nan] * len(JOINTS))

    def clear(self):
        self.times.clear()
        self.errors.clear()
        self.efforts.clear()

    def run(self, points) -> int:
        if self.controller == "arm_controller":
            return self.run_action(points)
        return self.run_topic(points)

    def run_action(self, points) -> int:
        """The standard controller takes the trajectory as an action and tells us when it's done."""
        self.get_logger().info("Waiting for arm_controller...")
        if not self.client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("arm_controller is not running. Is gazebo.launch.py running?")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = points
        self.get_logger().info(
            f"Sending {len(points)} waypoints ({points[-1].time_from_start.sec} s of motion)"
        )
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError("Trajectory was rejected")
        self.clear()
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().result.error_code

    def run_topic(self, points) -> int:
        """The C++ controller takes the trajectory on a topic; the script waits until it finishes."""
        self.get_logger().info(f"Waiting for {self.controller}...")
        deadline = time.monotonic() + 60
        while self.publisher.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError(f"{self.controller} is not running. Did you launch with controller:=pid?")
            rclpy.spin_once(self, timeout_sec=0.2)
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        msg.points = points
        duration = points[-1].time_from_start.sec + points[-1].time_from_start.nanosec * 1e-9
        self.get_logger().info(f"Sending {len(points)} waypoints ({duration:.0f} s of motion)")
        self.clear()
        self.publisher.publish(msg)
        # Watch, in simulation time, until the motion is over plus 1 s to settle.
        while not self.times or self.times[-1] - self.times[0] < duration + 1.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        return 0


def report(times, errors, efforts, controller):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    stem = "gazebo_tracking" if controller == "arm_controller" else f"gazebo_tracking_{controller}"
    times = np.array(times) - times[0]
    errors = np.degrees(np.array(errors))
    out = ROOT / "results"
    out.mkdir(exist_ok=True)

    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, name in enumerate(JOINTS):
        ax.plot(times, errors[:, i], label=name)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("tracking error (degrees)")
    ax.set_title(f"Gazebo, {controller}: tracking error during pick-and-place")
    ax.grid(True)
    ax.legend(ncol=6, fontsize=8)
    fig.tight_layout()
    fig.savefig(out / f"{stem}.png", dpi=110)

    max_err = np.abs(errors).max(axis=0)
    rms_err = np.sqrt((errors**2).mean(axis=0))
    peak_effort = np.abs(np.array(efforts, dtype=float)).max(axis=0)
    executor = (
        "ros2_control's standard joint_trajectory_controller (position commands)"
        if controller == "arm_controller"
        else "the C++ PidEffortController (torque commands, one PID per joint)"
    )
    lines = [
        f"# Gazebo Tracking Results: {controller}",
        "",
        "Pick-and-place routine planned with the numerical IK and quintic trajectories,",
        f"executed by {executor} in Gazebo with gravity and joint friction.",
        "",
        "| joint | max error (deg) | RMS error (deg) | peak torque (N·m) |",
        "|---|---|---|---|",
    ]
    for name, m, r, e in zip(JOINTS, max_err, rms_err, peak_effort):
        torque = "n/a" if np.isnan(e) else f"{e:.1f}"
        lines.append(f"| {name} | {m:.3f} | {r:.3f} | {torque} |")
    lines += ["", f"![Tracking error]({stem}.png)"]
    (out / f"{stem}.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[5:-2]))
    print(f"Saved results/{stem}.png and results/{stem}.md")


def main():
    parser = argparse.ArgumentParser(description="Run the pick-and-place routine on the Gazebo arm")
    parser.add_argument("--controller", choices=list(CONTROLLERS), default="trajectory")
    controller = CONTROLLERS[parser.parse_args().controller]

    points = plan(six_dof_arm())
    rclpy.init()
    node = TrajectorySender(controller)
    try:
        error_code = node.run(points)
        print(f"Trajectory finished: {'SUCCESS' if error_code == 0 else f'error code {error_code}'}")
        if len(node.errors) > 10:
            report(node.times, node.errors, node.efforts, controller)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
