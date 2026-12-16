"""Fault tolerance limits: turn each fault up step by step until a requirement breaks.

For eight faults (four on the arm, two on its actuators and timing, two on the fleet), this
runs a verification scenario at increasing severity and finds:

    tolerance limit   the worst setting at which every requirement still held
    breaking point    the first setting at which one failed, and which requirement broke

"Requirement usage" is how much of a requirement's allowance is used up: 50% means the worst
value is half the limit, 100% means exactly at the limit, above 100% means broken.

Writes results/fault_tolerance.md and results/fault_tolerance.png
"""

import matplotlib

matplotlib.use("Agg")
from pathlib import Path

import matplotlib.pyplot as plt

from verify.scenario import load_scenario
from verify.sweep import USAGE_CAP, sweep, sweep_table

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"

# title, scenario, fault, parameter, values (mildest first), unit
SWEEPS = [
    ("Encoder noise", "arm_sensor_noise", "sensor_noise", "std", [0, 0.002, 0.005, 0.0075, 0.01, 0.015, 0.02], "rad"),
    ("Control latency", "arm_control_delay", "control_delay", "delay_ms", [0, 5, 10, 14, 16, 18, 20, 25], "ms"),
    ("Sensor freeze", "arm_sensor_dropout", "sensor_freeze", "duration", [0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.1], "s"),
    ("Motor cut-out (joint 2)", "arm_motor_dropout", "motor_dropout", "duration", [0, 0.05, 0.1, 0.15, 0.2, 0.3], "s"),
    ("Payload", "arm_heavy_payload", "payload", "scale", [1, 2, 3, 4, 5, 6, 8], "x normal"),
    ("Motor strength", "arm_weak_motor", "weak_motor", "factor", [1, 0.5, 0.3, 0.2, 0.1, 0.05], "of normal"),
    ("Robot breakdowns", "fleet_breakdowns_recovery", "breakdowns", "mtbf", [3600, 1800, 1200, 900, 600, 300], "s MTBF"),
    ("Demand surge (10 min)", "fleet_demand_surge", "demand_surge", "factor", [1, 1.5, 2, 2.5, 3, 4], "x demand"),
]  # fmt: skip


def main():
    RESULTS.mkdir(exist_ok=True)
    rows, details, results = [], [], []
    for title, name, fault, param, values, unit in SWEEPS:
        scenario = load_scenario(ROOT / "scenarios" / f"{name}.yaml")
        result = sweep(scenario, fault, param, values)
        results.append((title, unit, result))
        limit, breaking = result.tolerance_limit, result.breaking_point
        limit_text = "-" if limit is None else f"{limit:g} {unit}"
        if breaking is None:
            breaks, broken = f"beyond {values[-1]:g} {unit}", "none in range"
        else:
            breaks, broken = f"{breaking.value:g} {unit}", ", ".join(f"`{b}`" for b in breaking.broken)
        rows.append(f"| {title} | `{fault}.{param}` | {limit_text} | {breaks} | {broken} |")
        details += [f"### {title}", "", f"Scenario: `{name}` ({scenario.seeds} seeds per step).", ""]
        details += [sweep_table(result), ""]
        print(f"{title:26} tolerated up to {limit_text:14} breaks at {breaks}")

    report = [
        "# Fault tolerance limits",
        "",
        "_Written by `python experiments/fault_tolerance.py`._",
        "",
        "Each fault is turned up step by step on a verification scenario until one of the scenario's "
        "requirements fails. The **tolerance limit** is the worst setting where every requirement still held. "
        "The **breaking point** is the first setting where one failed. Faults come from the "
        "[fault catalogue](../docs/FAULT_CATALOG.md).",
        "",
        "| Fault | Parameter | Tolerated up to | Breaks at | First broken requirement |",
        "|---|---|---|---|---|",
        *rows,
        "",
        "![Requirement usage as each fault gets worse](fault_tolerance.png)",
        "",
        "## Sweeps",
        "",
        *details,
    ]
    (RESULTS / "fault_tolerance.md").write_text("\n".join(report))

    fig, axes = plt.subplots(2, 4, figsize=(16, 7))
    for ax, (title, unit, result) in zip(axes.flat, results):
        xs = list(range(len(result.points)))
        ys = [p.usage for p in result.points]
        ax.plot(xs, ys, color="#888", zorder=1)
        ax.scatter(xs, ys, c=["#2a9d8f" if p.passed else "#e63946" for p in result.points], zorder=2, s=40)
        ax.axhline(1.0, color="#e63946", linestyle="--", linewidth=1)
        ax.set_xticks(xs, [f"{p.value:g}" for p in result.points], fontsize=8)
        ax.set_ylim(0, USAGE_CAP * 1.05)
        ax.set_title(title, fontsize=11)
        ax.set_xlabel(f"{result.param} ({unit})", fontsize=9)
        ax.yaxis.set_major_formatter(lambda v, _: f"{v:.0%}")
    for ax in axes[:, 0]:
        ax.set_ylabel("Worst requirement usage")
    fig.suptitle("How far each fault can go before a requirement breaks (dashed line = limit, red = broken)")
    fig.tight_layout()
    fig.savefig(RESULTS / "fault_tolerance.png", dpi=110)
    print("Wrote results/fault_tolerance.md and results/fault_tolerance.png")


if __name__ == "__main__":
    main()
