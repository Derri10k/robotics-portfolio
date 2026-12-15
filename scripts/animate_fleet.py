"""Animate four robots doing errands, going to charge when their battery gets low.

Saves docs/fleet_demo.gif
"""

import matplotlib

matplotlib.use("Agg")
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import ListedColormap

from fleet.robot import Robot, RobotState
from fleet.simulator import FleetSimulator, run_random_errands
from fleet.warehouse import default_warehouse

OUT = Path(__file__).resolve().parents[1] / "docs" / "fleet_demo.gif"
TICKS = 240
COLORS = ["#1f77b4", "#d62728", "#9467bd", "#8c564b"]
STATE_LABEL = {
    RobotState.IDLE: "idle",
    RobotState.MOVING: "moving",
    RobotState.CHARGING: "charging",
    RobotState.STRANDED: "STRANDED",
}


def main():
    w = default_warehouse()
    # Different starting charge levels so charging happens early in the clip.
    robots = [
        Robot(0, w.chargers[0], battery=95),
        Robot(1, w.chargers[1], battery=60),
        Robot(2, w.chargers[2], battery=40),
        Robot(3, (2, 2), battery=33),
    ]
    sim = FleetSimulator(w, robots, policy="energy-aware", charge_threshold=25)
    run_random_errands(sim, TICKS, seed=3)

    fig, (ax, bars) = plt.subplots(1, 2, figsize=(10, 4), gridspec_kw={"width_ratios": [3.2, 1]})
    image = np.array([[0 if w.is_free((r, c)) else 1 for c in range(w.cols)] for r in range(w.rows)])
    ax.imshow(image, cmap=ListedColormap(["#f4f4f4", "#3b3b3b"]))
    for r, c in w.chargers:
        ax.scatter(c, r, marker="s", s=110, color="#2ca02c", alpha=0.5)
    for r, c in w.drop_offs:
        ax.scatter(c, r, marker="*", s=220, color="#ff7f0e")
    ax.set_xticks([])
    ax.set_yticks([])
    dots = [ax.scatter([], [], s=150, color=col, edgecolor="black", zorder=3) for col in COLORS]
    labels = [
        ax.text(0, 0, str(i), ha="center", va="center", color="white", fontsize=8, zorder=4) for i in range(4)
    ]
    title = ax.set_title("Energy-aware fleet   t = 0 s")

    bar_rects = bars.barh(range(4), [0] * 4, color=COLORS)
    bars.set_xlim(0, 100)
    bars.set_yticks(range(4), [f"robot {i}" for i in range(4)])
    bars.invert_yaxis()
    bars.axvline(sim.charge_threshold, color="grey", linestyle="--", linewidth=1)
    bars.set_xlabel("battery (%)")
    state_texts = [bars.text(2, i, "", va="center", fontsize=8) for i in range(4)]

    def draw(frame):
        snapshot = sim.history[frame]
        for i, (cell, battery, state) in enumerate(snapshot):
            dots[i].set_offsets([[cell[1], cell[0]]])
            labels[i].set_position((cell[1], cell[0]))
            bar_rects[i].set_width(battery)
            state_texts[i].set_text(f"{battery:.0f}% {STATE_LABEL[state]}")
        title.set_text(f"Energy-aware fleet   t = {frame} s")
        return [*dots, *labels, *bar_rects, *state_texts, title]

    fig.tight_layout()
    OUT.parent.mkdir(exist_ok=True)
    FuncAnimation(fig, draw, frames=len(sim.history), blit=False).save(
        OUT, writer=PillowWriter(fps=12), dpi=70
    )
    print(f"Saved {OUT} ({len(sim.history)} frames, {sim.errands_done} errands done)")


if __name__ == "__main__":
    main()
