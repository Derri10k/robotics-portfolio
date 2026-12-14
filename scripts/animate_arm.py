"""Animate the arm following a smooth trajectory with a PID controller.

The faint dashed arm is where the arm SHOULD be; the solid arm is where it IS.
Saves docs/arm_demo.gif (or the file given with --out).

Try different gains, for example:
    python scripts/animate_arm.py --kp 20 --ki 0 --kd 0 --out wobbly.gif
"""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from motion_control import forward_kinematics
from motion_control.inverse_kinematics import inverse_kinematics_2link
from motion_control.pid import PIDController
from motion_control.robot_model import two_link_arm
from motion_control.tracking import default_arm_sim, track_trajectory
from motion_control.trajectory import QuinticTrajectory

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--kp", type=float, default=160)
parser.add_argument("--ki", type=float, default=100)
parser.add_argument("--kd", type=float, default=16)
parser.add_argument("--out", default="docs/arm_demo.gif")
args = parser.parse_args()

arm = two_link_arm()
waypoints = [(1.4, -0.4), (-0.3, 1.3), (-1.2, -0.6), (1.4, -0.4)]  # tip positions to visit
pid = PIDController(kp=args.kp, ki=args.ki, kd=args.kd, output_limit=50)

# Plan and run each leg of the journey, carrying the arm's state over between legs.
desired_all, actual_all = [], []
sim = default_arm_sim(inverse_kinematics_2link(arm, waypoints[0]))
for a, b in zip(waypoints, waypoints[1:]):
    traj = QuinticTrajectory(sim.position, inverse_kinematics_2link(arm, b), duration=2.0)
    result = track_trajectory(traj, pid, sim, dt=0.001, settle_time=0.3)
    desired_all.extend(result.desired[::40])  # keep every 40th step = 25 frames per second
    actual_all.extend(result.actual[::40])

reach = sum(arm.link_lengths)
fig, ax = plt.subplots(figsize=(5, 5))
ax.set_xlim(-reach - 0.2, reach + 0.2)
ax.set_ylim(-reach - 0.2, reach + 0.2)
ax.set_aspect("equal")
ax.grid(True, alpha=0.3)
ax.add_patch(plt.Circle((0, 0), reach, fill=False, linestyle=":", color="grey"))
ax.plot(*zip(*waypoints), "r*", markersize=12, label="waypoints")
(ghost,) = ax.plot([], [], "--o", color="grey", alpha=0.6, label="desired")
(body,) = ax.plot([], [], "-o", color="tab:blue", linewidth=4, label="actual")
(trail,) = ax.plot([], [], "-", color="tab:orange", linewidth=1, alpha=0.7)
label = ax.text(-reach, reach + 0.05, "", fontsize=9)
ax.legend(loc="lower right", fontsize=8)
ax.set_title(f"PID kp={args.kp:g} ki={args.ki:g} kd={args.kd:g}")
tip_trail = []


def draw(i):
    want = forward_kinematics(arm, desired_all[i])
    have = forward_kinematics(arm, actual_all[i])
    ghost.set_data(want[:, 0], want[:, 1])
    body.set_data(have[:, 0], have[:, 1])
    if i == 0:
        tip_trail.clear()
    tip_trail.append(have[-1])
    trail.set_data(*zip(*tip_trail))
    error_mm = 1000 * ((want[-1] - have[-1]) ** 2).sum() ** 0.5
    label.set_text(f"t = {i / 25:.2f} s   tip error = {error_mm:.0f} mm")
    return ghost, body, trail, label


Path(args.out).parent.mkdir(parents=True, exist_ok=True)
FuncAnimation(fig, draw, frames=len(actual_all), blit=True).save(args.out, writer=PillowWriter(fps=25), dpi=60)
print(f"Saved {args.out} ({len(actual_all)} frames)")
