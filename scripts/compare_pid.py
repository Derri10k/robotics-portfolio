"""Try three controller tunings on the same move and compare them. Saves pid_comparison.png."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motion_control.inverse_kinematics import inverse_kinematics_2link
from motion_control.pid import PIDController
from motion_control.robot_model import two_link_arm
from motion_control.tracking import default_arm_sim, track_trajectory
from motion_control.trajectory import QuinticTrajectory

arm = two_link_arm()
start_q = inverse_kinematics_2link(arm, (1.4, -0.4))
goal_q = inverse_kinematics_2link(arm, (-0.3, 1.3))
traj = QuinticTrajectory(start_q, goal_q, duration=3.0)

tunings = {
    "P only (kp=20)": PIDController(kp=20, ki=0, kd=0, output_limit=20),
    "PD (kp=60, kd=8)": PIDController(kp=60, ki=0, kd=8, output_limit=20),
    "PID (kp=60, ki=100, kd=8)": PIDController(kp=60, ki=100, kd=8, output_limit=20),
}

fig, (ax_pos, ax_err) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
first = True
for name, pid in tunings.items():
    result = track_trajectory(traj, pid, default_arm_sim(traj.start), settle_time=3.0)
    if first:
        ax_pos.plot(result.times, result.desired[:, 0], "k--", linewidth=2, label="desired")
        first = False
    ax_pos.plot(result.times, result.actual[:, 0], label=name)
    ax_err.plot(result.times, result.error[:, 0], label=name)
    print(
        f"{name:28s} max error {result.max_error[0]:.4f} rad, "
        f"RMS {result.rms_error[0]:.4f} rad, final {result.final_error[0]:.5f} rad"
    )

ax_pos.set_ylabel("joint 1 position (rad)")
ax_pos.set_title("Same move, three controllers (shoulder joint)")
ax_pos.grid(True)
ax_pos.legend()
ax_err.axhline(0, color="black", linewidth=0.8)
ax_err.set_xlabel("time (s)")
ax_err.set_ylabel("tracking error (rad)")
ax_err.grid(True)
ax_err.legend()
fig.tight_layout()
fig.savefig("pid_comparison.png", dpi=110)
print("Saved pid_comparison.png")
