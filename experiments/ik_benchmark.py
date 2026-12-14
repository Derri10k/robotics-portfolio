"""Benchmark numerical IK on the 6-joint arm.

Two scenarios:
    cold start: no idea where to start (random guesses), the hardest case
    warm start: start from a nearby configuration, as when tracking a moving target

Saves results/ik_benchmark.md and results/ik_benchmark.png
"""

import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from motion_control.numerical_ik import solve_ik
from motion_control.serial_arm import six_dof_arm

N = 300
arm = six_dof_arm()
rng = np.random.default_rng(2026)
out_dir = Path("results")
out_dir.mkdir(exist_ok=True)

stats = {}
for scenario in ("cold start", "warm start"):
    times, iterations, pos_errors, successes = [], [], [], 0
    for i in range(N):
        q_true = rng.uniform(-np.pi, np.pi, 6)
        target = arm.forward_kinematics(q_true)
        guess = None if scenario == "cold start" else q_true + rng.normal(0, 0.1, 6)
        start = time.perf_counter()
        result = solve_ik(arm, target, initial_guess=guess, seed=i)
        times.append((time.perf_counter() - start) * 1000)
        iterations.append(result.iterations)
        pos_errors.append(result.position_error)
        successes += result.success
    stats[scenario] = {
        "success_rate": 100 * successes / N,
        "median_ms": float(np.median(times)),
        "p95_ms": float(np.percentile(times, 95)),
        "median_iterations": float(np.median(iterations)),
        "median_error_mm": 1000 * float(np.median(pos_errors)),
        "times": times,
    }

fig, ax = plt.subplots(figsize=(8, 4.5))
for scenario, s in stats.items():
    ax.hist(s["times"], bins=40, alpha=0.6, label=f"{scenario} (median {s['median_ms']:.1f} ms)")
ax.set_xscale("log")
ax.set_xlabel("solve time (ms, log scale)")
ax.set_ylabel("number of targets")
ax.set_title(f"Numerical IK solve time, 6-DOF arm, {N} random poses each")
ax.legend()
fig.tight_layout()
fig.savefig(out_dir / "ik_benchmark.png", dpi=110)

lines = [
    "# Numerical IK Benchmark",
    "",
    f"6-DOF arm, damped least squares, {N} random reachable poses per scenario.",
    "Tolerances: 0.1 mm position, 0.001 rad orientation. Up to 10 random restarts.",
    "",
    "| scenario | success rate | median time | 95th percentile time | median iterations | median position error |",
    "|---|---|---|---|---|---|",
]
for scenario, s in stats.items():
    lines.append(
        f"| {scenario} | {s['success_rate']:.1f} % | {s['median_ms']:.2f} ms | {s['p95_ms']:.2f} ms "
        f"| {s['median_iterations']:.0f} | {s['median_error_mm']:.4f} mm |"
    )
lines += [
    "",
    "Warm starting is what a real controller does when the target moves a little each cycle,",
    "which is why it is far faster than solving from scratch.",
    "",
    "![IK solve time histogram](ik_benchmark.png)",
]
(out_dir / "ik_benchmark.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines[6:9]))
print("Saved results/ik_benchmark.md and results/ik_benchmark.png")
