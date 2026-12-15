"""Draw the warehouse map and compare how much of it A* and Dijkstra search.

Saves docs/fleet_planner.png
"""

import matplotlib

matplotlib.use("Agg")
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

from fleet.planner import astar, dijkstra
from fleet.warehouse import default_warehouse

OUT = Path(__file__).resolve().parents[1] / "docs" / "fleet_planner.png"


def draw(ax, w, result, title):
    image = np.zeros((w.rows, w.cols))
    for r in range(w.rows):
        for c in range(w.cols):
            image[r, c] = 0 if w.is_free((r, c)) else 2
    for r, c in result.explored:
        image[r, c] = 1
    cmap = ListedColormap(["#f4f4f4", "#c9dcf2", "#3b3b3b"])
    ax.imshow(image, cmap=cmap, vmin=0, vmax=2)

    rows, cols = zip(*result.path)
    ax.plot(cols, rows, color="#d62728", linewidth=2.5, label=f"path ({result.cost} moves)")
    for r, c in w.chargers:
        ax.scatter(c, r, marker="s", s=90, color="#2ca02c", zorder=3)
    for r, c in w.drop_offs:
        ax.scatter(c, r, marker="*", s=220, color="#ff7f0e", zorder=3)
    ax.scatter(cols[0], rows[0], s=80, color="black", zorder=4)

    ax.set_title(f"{title}: looked at {result.expanded} cells")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.legend(loc="lower left", fontsize=8)


def main():
    w = default_warehouse()
    start = w.chargers[0]
    goal = (8, 14)  # a pick point in the middle of the shelves
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.2))
    draw(axes[0], w, dijkstra(w, start, goal), "Dijkstra")
    draw(axes[1], w, astar(w, start, goal), "A* (Manhattan heuristic)")
    fig.suptitle("Warehouse map: shelves (dark), chargers (green), drop-offs (orange), searched cells (blue)")
    fig.tight_layout()
    OUT.parent.mkdir(exist_ok=True)
    fig.savefig(OUT, dpi=120)
    print(f"Saved {OUT}")


if __name__ == "__main__":
    main()
