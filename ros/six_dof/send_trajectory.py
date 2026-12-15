"""Plan a pick-and-place motion with OUR code and run it on the Gazebo arm.

    1. Numerical IK (step 9) turns each tool pose into joint angles.
    2. Quintic trajectories (step 3) join them smoothly.
    3. The whole path is sent to ros2_control's arm_controller as a standard
       FollowJointTrajectory action, exactly how real ROS arms are commanded.
    4. While it runs we record the controller's own tracking error, then save
       results/gazebo_tracking.png and results/gazebo_tracking.md.

Run it while gazebo.launch.py is running:
    python3 ros/six_dof/send_trajectory.py
"""

import sys
from pathlib import Path

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from motion_control.numerical_ik import solve_ik  # noqa: E402
from motion_control.serial_arm import six_dof_arm  # noqa: E402
from motion_control.trajectory import QuinticTrajectory  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 7)]
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
SEGMENT_SECONDS = 2.5
SAMPLE_DT = 0.05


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
    """Return joint waypoints (starting from HOME) and the full sampled trajectory."""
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
    def __init__(self):
        super().__init__(
            "trajectory_sender", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]
        )
        self.client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.errors, self.times = [], []
        self.create_subscription(
            JointTrajectoryControllerState, "/arm_controller/controller_state", self.on_state, 50
        )

    def on_state(self, msg):
        if msg.error.positions:
            self.times.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            self.errors.append(list(msg.error.positions))

    def run(self, points):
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
        self.errors.clear()
        self.times.clear()
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().result


def report(times, errors):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    times = np.array(times) - times[0]
    errors = np.degrees(np.array(errors))
    out = ROOT / "results"
    out.mkdir(exist_ok=True)

    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, name in enumerate(JOINTS):
        ax.plot(times, errors[:, i], label=name)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("tracking error (degrees)")
    ax.set_title("Gazebo + ros2_control: tracking error during pick-and-place")
    ax.grid(True)
    ax.legend(ncol=6, fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "gazebo_tracking.png", dpi=110)

    max_err = np.abs(errors).max(axis=0)
    rms_err = np.sqrt((errors**2).mean(axis=0))
    lines = [
        "# Gazebo Tracking Results",
        "",
        "Pick-and-place routine planned with our numerical IK and quintic trajectories,",
        "executed by ros2_control's joint_trajectory_controller in Gazebo with gravity and joint friction.",
        "",
        "| joint | max error (deg) | RMS error (deg) |",
        "|---|---|---|",
    ]
    lines += [f"| {n} | {m:.3f} | {r:.3f} |" for n, m, r in zip(JOINTS, max_err, rms_err)]
    lines += ["", "![Tracking error](gazebo_tracking.png)"]
    (out / "gazebo_tracking.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[5:-2]))
    print("Saved results/gazebo_tracking.png and results/gazebo_tracking.md")


def main():
    arm = six_dof_arm()
    points = plan(arm)
    rclpy.init()
    node = TrajectorySender()
    try:
        result = node.run(points)
        status = (
            "SUCCESS" if result.error_code == 0 else f"error code {result.error_code}: {result.error_string}"
        )
        print(f"Trajectory finished: {status}")
        if len(node.errors) > 10:
            report(node.times, node.errors)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
