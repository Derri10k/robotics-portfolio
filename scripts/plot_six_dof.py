"""Draw the 6-joint arm in 3D reaching a target pose found by numerical IK. Saves docs/six_dof_arm.png"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from motion_control.numerical_ik import solve_ik
from motion_control.serial_arm import six_dof_arm

arm = six_dof_arm()

# Target: tool 0.5 m in front, 0.3 m up, pointing straight down.
target = np.eye(4)
target[:3, :3] = np.diag([1.0, -1.0, -1.0])
target[:3, 3] = [0.5, 0.2, 0.3]

home = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
result = solve_ik(arm, target, initial_guess=home)
print(
    f"IK success: {result.success}, iterations: {result.iterations}, error: {result.position_error * 1000:.4f} mm"
)
print(f"Joint angles (rad): {np.round(result.q, 3)}")

fig = plt.figure(figsize=(7, 7))
ax = fig.add_subplot(projection="3d")
for q, style, label in ((home, "o--", "home pose"), (result.q, "o-", "IK solution")):
    pts = arm.joint_positions(q)
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], style, linewidth=3, markersize=6, label=label)

# Draw the target's position and its axes (red = x, green = y, blue = z)
p = target[:3, 3]
for axis, colour in zip(target[:3, :3].T, ("r", "g", "b")):
    ax.quiver(*p, *(0.1 * axis), color=colour)
ax.scatter(*p, color="k", s=40, label="target")

ax.set_xlim(-0.8, 0.8)
ax.set_ylim(-0.8, 0.8)
ax.set_zlim(0, 1.0)
ax.set_box_aspect((1.6, 1.6, 1.0))
ax.set_xlabel("x (m)")
ax.set_ylabel("y (m)")
ax.set_zlabel("z (m)")
ax.set_title("6-DOF arm: numerical IK to a full 3D pose")
ax.legend()
Path("docs").mkdir(exist_ok=True)
fig.savefig("docs/six_dof_arm.png", dpi=110)
print("Saved docs/six_dof_arm.png")
