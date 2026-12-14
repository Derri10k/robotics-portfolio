"""Draw the arm in a few poses and save the picture as arm_poses.png."""

import matplotlib

matplotlib.use("Agg")  # save to a file instead of opening a window
import matplotlib.pyplot as plt
import numpy as np

from motion_control import forward_kinematics
from motion_control.robot_model import two_link_arm

arm = two_link_arm()
poses = {
    "straight": [0.0, 0.0],
    "elbow up": [np.pi / 6, np.pi / 2],
    "reaching left": [2.5, -0.8],
}

fig, ax = plt.subplots(figsize=(6, 6))
for name, angles in poses.items():
    points = forward_kinematics(arm, angles)
    ax.plot(points[:, 0], points[:, 1], "-o", linewidth=3, label=name)

reach = sum(arm.link_lengths)
ax.add_patch(plt.Circle((0, 0), reach, fill=False, linestyle="--", color="grey"))
ax.set_xlim(-reach - 0.2, reach + 0.2)
ax.set_ylim(-reach - 0.2, reach + 0.2)
ax.set_aspect("equal")
ax.grid(True)
ax.legend()
ax.set_title("Two-link arm: forward kinematics")
fig.savefig("arm_poses.png", dpi=120)
print("Saved arm_poses.png")
