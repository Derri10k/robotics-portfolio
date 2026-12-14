"""Plan a smooth move between two points the tip should reach, and plot it.

Uses IK to find joint angles for the start and goal points, then a quintic
trajectory between them. Saves trajectory.png.
"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motion_control import forward_kinematics
from motion_control.inverse_kinematics import inverse_kinematics_2link
from motion_control.robot_model import two_link_arm
from motion_control.trajectory import QuinticTrajectory

arm = two_link_arm()
start_q = inverse_kinematics_2link(arm, (1.4, -0.4))
goal_q = inverse_kinematics_2link(arm, (-0.3, 1.3))
traj = QuinticTrajectory(start_q, goal_q, duration=3.0)
times, pos, vel, acc = traj.sample_many(dt=0.01)

fig, axes = plt.subplots(2, 2, figsize=(11, 8))
for data, ax, label in zip(
    (pos, vel, acc), axes.flat, ("position (rad)", "velocity (rad/s)", "acceleration (rad/s²)")
):
    ax.plot(times, data[:, 0], label="joint 1")
    ax.plot(times, data[:, 1], label="joint 2")
    ax.set_xlabel("time (s)")
    ax.set_ylabel(label)
    ax.grid(True)
    ax.legend()

ax = axes[1, 1]
for i in range(0, len(times), 30):
    points = forward_kinematics(arm, pos[i])
    ax.plot(points[:, 0], points[:, 1], "-o", color="tab:blue", alpha=0.25 + 0.75 * i / len(times))
tip_path = [forward_kinematics(arm, q)[-1] for q in pos]
ax.plot(*zip(*tip_path), "r--", label="tip path")
ax.set_aspect("equal")
ax.grid(True)
ax.legend()
ax.set_title("Arm snapshots (darker = later)")

fig.suptitle("Quintic trajectory: smooth start, smooth stop")
fig.tight_layout()
fig.savefig("trajectory.png", dpi=110)
print("Saved trajectory.png")
print(f"Peak joint speeds: {traj.peak_velocity().round(3)} rad/s")
