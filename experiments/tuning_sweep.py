"""Tuning experiment: try many PID gain combinations and record how each performs.

For every (kp, kd) pair, the shoulder joint gets a 1-radian step command.
We measure rise time, overshoot, settling time and steady-state error,
then save:
    results/tuning_results.csv   every run, one row each
    results/tuning_heatmaps.png  colour maps of overshoot and settling time
    results/tuning_report.md     a short written summary with the best gains
"""

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from motion_control.metrics import StepCommand, step_metrics
from motion_control.pid import PIDController
from motion_control.tracking import default_arm_sim, track_trajectory

KP_VALUES = [20, 40, 60, 80, 120, 160]
KD_VALUES = [2, 4, 6, 8, 12, 16]
KI = 100  # integral gain stays fixed, so we only vary two things
START, GOAL = 0.0, 1.0
TORQUE_LIMIT = 50.0

out_dir = Path("results")
out_dir.mkdir(exist_ok=True)

rows = []
for kp in KP_VALUES:
    for kd in KD_VALUES:
        cmd = StepCommand([START, START], [GOAL, GOAL])
        pid = PIDController(kp=kp, ki=KI, kd=kd, output_limit=TORQUE_LIMIT)
        result = track_trajectory(cmd, pid, default_arm_sim([START, START]), settle_time=4.0)
        m = step_metrics(result.times, result.actual[:, 0], START, GOAL)
        rows.append({"kp": kp, "ki": KI, "kd": kd, **m.as_row()})

with open(out_dir / "tuning_results.csv", "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)


def grid(key):
    table = np.full((len(KP_VALUES), len(KD_VALUES)), np.nan)
    for r in rows:
        table[KP_VALUES.index(r["kp"]), KD_VALUES.index(r["kd"])] = r[key]
    return table


fig, axes = plt.subplots(1, 2, figsize=(13, 5))
for ax, key, title in zip(
    axes, ("overshoot_pct", "settling_time_s"), ("Overshoot (%)", "Settling time (s), blank = never settled")
):
    data = grid(key)
    image = ax.imshow(data, origin="lower", cmap="viridis_r", aspect="auto")
    ax.set_xticks(range(len(KD_VALUES)), KD_VALUES)
    ax.set_yticks(range(len(KP_VALUES)), KP_VALUES)
    ax.set_xlabel("kd (damping)")
    ax.set_ylabel("kp (stiffness)")
    ax.set_title(title)
    low, high = np.nanmin(data), np.nanmax(data)
    for i in range(len(KP_VALUES)):
        for j in range(len(KD_VALUES)):
            if not np.isnan(data[i, j]):
                ax.text(
                    j,
                    i,
                    f"{data[i, j]:.1f}" if key == "overshoot_pct" else f"{data[i, j]:.2f}",
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="black" if (data[i, j] - low) < 0.5 * (high - low) else "white",
                )
    fig.colorbar(image, ax=ax)
fig.suptitle(f"PID tuning sweep, shoulder joint, 1 rad step, ki = {KI}")
fig.tight_layout()
fig.savefig(out_dir / "tuning_heatmaps.png", dpi=110)

# Best = settles fastest while overshooting less than 5%.
acceptable = [r for r in rows if r["overshoot_pct"] < 5 and not np.isnan(r["settling_time_s"])]
best = min(acceptable, key=lambda r: r["settling_time_s"]) if acceptable else None

lines = [
    "# PID Tuning Report",
    "",
    f"Shoulder joint, 1 rad step command, ki fixed at {KI}, torque limit {TORQUE_LIMIT} N·m.",
    f"Tested {len(rows)} combinations of kp {KP_VALUES} and kd {KD_VALUES}.",
    "",
    "Selection rule: fastest settling time (2% band) with overshoot below 5%.",
    "",
]
if best:
    lines += [
        f"**Best gains:** kp = {best['kp']}, ki = {best['ki']}, kd = {best['kd']}",
        "",
        "| metric | value |",
        "|---|---|",
        f"| rise time | {best['rise_time_s']:.3f} s |",
        f"| overshoot | {best['overshoot_pct']:.2f} % |",
        f"| settling time | {best['settling_time_s']:.3f} s |",
        f"| steady-state error | {best['steady_state_error_rad']:.5f} rad |",
    ]
else:
    lines.append("No combination met the selection rule.")
lines += [
    "",
    "## Observations",
    "",
    "- Higher kp makes the joint respond faster, but with too little kd it overshoots and rings.",
    "- Higher kd reduces overshoot, but too much makes the response sluggish.",
    "- ki removes the steady-state error caused by the constant load (gravity stand-in).",
    "",
    "![Tuning heatmaps](tuning_heatmaps.png)",
    "",
    "Full data: [tuning_results.csv](tuning_results.csv)",
]
(out_dir / "tuning_report.md").write_text("\n".join(lines) + "\n")

print(f"Ran {len(rows)} experiments.")
if best:
    print(
        f"Best gains: kp={best['kp']}, ki={best['ki']}, kd={best['kd']}  "
        f"(settles in {best['settling_time_s']:.3f} s, overshoot {best['overshoot_pct']:.2f} %)"
    )
print("Saved results/tuning_results.csv, results/tuning_heatmaps.png, results/tuning_report.md")
