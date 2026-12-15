"""Animate six robots handling orders with space-time reservations (no collisions).

Each robot's booked route for the next few seconds is drawn as a thin line.
A yellow centre means the robot is carrying an item. Saves docs/fleet_traffic.gif
"""

import matplotlib

matplotlib.use("Agg")
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import ListedColormap

from fleet.jobs import JobStatus, generate_orders
from fleet.manager import FleetManager
from fleet.simulator import FleetSimulator, make_fleet
from fleet.warehouse import default_warehouse

OUT = Path(__file__).resolve().parents[1] / "docs" / "fleet_traffic.gif"
ROBOTS = 6
TICKS = 240
LOOKAHEAD = 8
COLORS = ["#1f77b4", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#17becf"]


def main():
    w = default_warehouse()
    sim = FleetSimulator(w, make_fleet(w, ROBOTS), charge_threshold=15, traffic="reserve", reserve=15)
    manager = FleetManager(sim, generate_orders(w, 400, TICKS, seed=5), "optimal")

    frames = []
    for _ in range(TICKS):
        manager.step()
        frames.append(
            [
                (
                    r.cell,
                    [r.cell, *r.route[:LOOKAHEAD]],
                    r.job is not None and manager.jobs[r.job].status == JobStatus.CARRYING,
                )
                for r in sim.robots
            ]
        )
    delivered_by = [
        sum(1 for j in manager.orders if j.done is not None and j.done <= t) for t in range(TICKS)
    ]

    fig, ax = plt.subplots(figsize=(8, 4.6))
    image = np.array([[0 if w.is_free((r, c)) else 1 for c in range(w.cols)] for r in range(w.rows)])
    ax.imshow(image, cmap=ListedColormap(["#f4f4f4", "#3b3b3b"]))
    for r, c in w.chargers:
        ax.scatter(c, r, marker="s", s=110, color="#2ca02c", alpha=0.5)
    for r, c in w.drop_offs:
        ax.scatter(c, r, marker="*", s=220, color="#ff7f0e")
    for r, c in w.parking:
        ax.scatter(c, r, marker="s", s=60, facecolor="none", edgecolor="#999999")
    ax.set_xticks([])
    ax.set_yticks([])
    lines = [ax.plot([], [], color=col, linewidth=2, alpha=0.5)[0] for col in COLORS]
    dots = [ax.scatter([], [], s=170, color=col, edgecolor="black", zorder=3) for col in COLORS]
    loads = [ax.scatter([], [], s=35, color="#ffd700", zorder=4) for _ in COLORS]
    title = ax.set_title("Reservation-based traffic control   t = 0 s")

    def draw(frame):
        for i, (cell, route, carrying) in enumerate(frames[frame]):
            dots[i].set_offsets([[cell[1], cell[0]]])
            loads[i].set_offsets([[cell[1], cell[0]]] if carrying else np.empty((0, 2)))
            lines[i].set_data([c for _, c in route], [r for r, _ in route])
        title.set_text(
            f"Reservation-based traffic control   t = {frame} s   "
            f"delivered: {delivered_by[frame]}   collisions: {sim.conflicts}"
        )
        return [*lines, *dots, *loads, title]

    fig.tight_layout()
    OUT.parent.mkdir(exist_ok=True)
    FuncAnimation(fig, draw, frames=len(frames), blit=False).save(OUT, writer=PillowWriter(fps=8), dpi=70)
    print(f"Saved {OUT} ({len(frames)} frames, {sim.conflicts} collisions)")


if __name__ == "__main__":
    main()
