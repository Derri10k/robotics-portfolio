"""Shortest paths on the warehouse grid.

A* search explores the map outwards from the start, always expanding the
cell with the lowest  f = g + h, where
    g = steps taken so far from the start
    h = a guess of the steps still needed (the heuristic)

With h = Manhattan distance (|dr| + |dc|) the guess never overestimates,
because a robot that only moves up/down/left/right can never do better.
That guarantees A* returns a shortest path. With h = 0 the same code becomes
Dijkstra's algorithm: still optimal, but it explores far more cells.
"""

from __future__ import annotations

import heapq
import itertools
from collections.abc import Callable
from dataclasses import dataclass

from fleet.warehouse import Cell, Warehouse


def manhattan(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def zero(a: Cell, b: Cell) -> int:
    return 0


@dataclass
class PlanResult:
    path: list[Cell]  # start ... goal, empty if no path exists
    explored: set[Cell]  # every cell the search had to look at

    @property
    def found(self) -> bool:
        return bool(self.path)

    @property
    def expanded(self) -> int:
        """How many cells the search looked at: a measure of the work done."""
        return len(self.explored)

    @property
    def cost(self) -> int:
        """Number of moves (one per step between cells)."""
        return max(len(self.path) - 1, 0)


def astar(
    warehouse: Warehouse,
    start: Cell,
    goal: Cell,
    heuristic: Callable[[Cell, Cell], int] = manhattan,
) -> PlanResult:
    """Shortest 4-connected path from start to goal, or an empty path if none exists."""
    if not warehouse.is_free(start) or not warehouse.is_free(goal):
        raise ValueError(f"start {start} and goal {goal} must both be free cells")

    # Heap entries are (f, h, counter, cell). When two cells have the same f, the one
    # with the smaller h (closer to the goal) goes first, which saves a lot of work
    # on open floors with many equally short paths. The counter keeps results repeatable.
    tie = itertools.count()
    open_heap = [(heuristic(start, goal), heuristic(start, goal), next(tie), start)]
    g_cost = {start: 0}
    came_from: dict[Cell, Cell] = {}
    closed: set[Cell] = set()

    while open_heap:
        *_, cell = heapq.heappop(open_heap)
        if cell in closed:
            continue  # an older, worse copy of a cell we already finished
        closed.add(cell)
        if cell == goal:
            return PlanResult(_rebuild(came_from, goal), closed)
        for nxt in warehouse.neighbors(cell):
            new_g = g_cost[cell] + 1
            if new_g < g_cost.get(nxt, 1_000_000_000):
                g_cost[nxt] = new_g
                came_from[nxt] = cell
                h = heuristic(nxt, goal)
                heapq.heappush(open_heap, (new_g + h, h, next(tie), nxt))

    return PlanResult([], closed)


def dijkstra(warehouse: Warehouse, start: Cell, goal: Cell) -> PlanResult:
    """A* with no heuristic: the baseline for comparison."""
    return astar(warehouse, start, goal, heuristic=zero)


def _rebuild(came_from: dict[Cell, Cell], goal: Cell) -> list[Cell]:
    path = [goal]
    while path[-1] in came_from:
        path.append(came_from[path[-1]])
    path.reverse()
    return path
