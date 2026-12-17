"""Robustness experiment: how do PD and PID cope with sensor noise and heavier payloads?

Same 2-link arm, motors and 3-second move as the tuning experiment. Two sweeps:
    sensor noise:  random error added to every joint reading (0 to 0.02 rad)
    payload:       the constant load (gravity stand-in) scaled from 0.5x to 4x

Each setting is run 5 times with different random seeds and averaged.
Saves results/robustness.png and results/robustness.md
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from motion_control.joint_sim import JointMotorSim
from motion_control.pid import PIDController
from motion_control.trajectory import QuinticTrajectory

DT = 0.001
START, GOAL = np.array([0.2, -1.1]), np.array([2.3, -1.4])
BASE_LOAD = np.array([-1.5, -0.5])
CONTROLLERS = {"PD (kp=60, kd=8)": (60, 0, 8), "PID (kp=60, ki=100, kd=8)": (60, 100, 8)}
NOISE_LEVELS = [0.0, 0.001, 0.002, 0.005, 0.01, 0.02]
LOAD_SCALES = [0.5, 1.0, 2.0, 3.0, 4.0]
SEEDS = range(5)


def run(gains, noise_std, load_scale, seed):
    """Track the move with noisy sensors; return (RMS error, final error) of the shoulder in radians."""
    rng = np.random.default_rng(seed)
    kp, ki, kd = gains
    pid = PIDController(kp=kp, ki=ki, kd=kd, output_limit=20)
    sim = JointMotorSim(
        inertia=[0.5, 0.2], damping=[0.1, 0.1], load=BASE_LOAD * load_scale, initial_position=START
    )
    traj = QuinticTrajectory(START, GOAL, 3.0)
    errors = []
    for t in np.arange(0, 6.0, DT):
        ref = traj.sample(t)
        measured_pos = sim.position + rng.normal(0, noise_std, 2)
        # A real velocity estimate comes from differencing noisy positions, so noise hurts it more.
        measured_vel = sim.velocity + rng.normal(0, noise_std / DT * 0.05, 2)
        torque = pid.update(ref.position - measured_pos, ref.velocity - measured_vel, DT)
        sim.step(torque, DT)
        errors.append(ref.position[0] - sim.position[0])
    errors = np.array(errors)
    return float(np.sqrt(np.mean(errors**2))), float(abs(errors[-1]))


def sweep(values, make_args):
    out = {}
    for name, gains in CONTROLLERS.items():
        rows = []
        for v in values:
            results = [run(gains, *make_args(v), seed) for seed in SEEDS]
            rows.append(np.mean(results, axis=0))
        out[name] = np.array(rows)
    return out


noise = sweep(NOISE_LEVELS, lambda v: (v, 1.0))
load = sweep(LOAD_SCALES, lambda v: (0.0, v))

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
for name in CONTROLLERS:
    ax1.plot(NOISE_LEVELS, np.degrees(noise[name][:, 0]), "o-", label=name)
    ax2.plot(LOAD_SCALES, np.degrees(load[name][:, 1]), "o-", label=name)
ax1.set_xlabel("sensor noise, standard deviation (rad)")
ax1.set_ylabel("RMS tracking error (deg)")
ax1.set_title("Sensitivity to sensor noise")
ax2.set_xlabel("payload / load (x normal)")
ax2.set_ylabel("final error after settling (deg)")
ax2.set_title("Sensitivity to payload")
for ax in (ax1, ax2):
    ax.grid(True)
    ax.legend()
fig.tight_layout()
out_dir = Path("results")
out_dir.mkdir(exist_ok=True)
fig.savefig(out_dir / "robustness.png", dpi=110)

lines = [
    "# Robustness Experiment",
    "",
    "2-link arm, 3 s move, shoulder joint, mean of 5 random seeds per setting.",
    "",
    "## Sensor noise (RMS tracking error, degrees)",
    "",
    "| noise (rad) | " + " | ".join(CONTROLLERS) + " |",
    "|---|" + "---|" * len(CONTROLLERS),
]
for i, v in enumerate(NOISE_LEVELS):
    lines.append(f"| {v:g} | " + " | ".join(f"{np.degrees(noise[n][i, 0]):.3f}" for n in CONTROLLERS) + " |")
lines += [
    "",
    "## Payload (final error after settling, degrees)",
    "",
    "| load (x normal) | " + " | ".join(CONTROLLERS) + " |",
    "|---|" + "---|" * len(CONTROLLERS),
]
for i, v in enumerate(LOAD_SCALES):
    lines.append(f"| {v:g} | " + " | ".join(f"{np.degrees(load[n][i, 1]):.3f}" for n in CONTROLLERS) + " |")
lines += ["", "![Robustness](robustness.png)"]
(out_dir / "robustness.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines[4:-2]))
print("Saved results/robustness.png and results/robustness.md")
