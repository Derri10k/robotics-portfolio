"""Pick a target, solve IK, and draw both arm solutions. Saves ik_solutions.png."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motion_control import forward_kinematics
from motion_control.inverse_kinematics import all_solutions_2link
from motion_control.robot_model import two_link_arm

arm = two_link_arm()
target = (1.0, 0.8)

fig, ax = plt.subplots(figsize=(6, 6))
for q, name in zip(all_solutions_2link(arm, target), ("elbow up", "elbow down")):
    points = forward_kinematics(arm, q)
    ax.plot(points[:, 0], points[:, 1], "-o", linewidth=3, label=f"{name}: {q.round(2)} rad")
ax.plot(*target, "r*", markersize=18, label="target")

reach = sum(arm.link_lengths)
ax.add_patch(plt.Circle((0, 0), reach, fill=False, linestyle="--", color="grey"))
ax.set_xlim(-reach - 0.2, reach + 0.2)
ax.set_ylim(-reach - 0.2, reach + 0.2)
ax.set_aspect("equal")
ax.grid(True)
ax.legend(loc="lower left")
ax.set_title("Inverse kinematics: two ways to reach the same point")
fig.savefig("ik_solutions.png", dpi=120)
print("Saved ik_solutions.png")
