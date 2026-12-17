"""Traffic control: keeping robots from colliding, with a space-time reservation table.

The idea, in plain words: before a robot drives, it books every cell on its
route for the exact second it will be there, like booking seats on a train.
Another robot planning later must avoid booked cells at booked times. Since
the planner can also choose to *wait* in place for a second, it will often
let another robot pass first instead of taking a long detour.

Two kinds of collision are prevented:
    vertex conflict  two robots in the same cell at the same second
    swap conflict    two robots swapping cells (they would crash head-on)

When a robot reaches the end of its route it stays parked there, so its last
cell stays booked from then on, until it plans a new route.

This is "prioritised planning": robots plan one after another, and each new
plan respects every booking made before it. It is simple, fast and used in
real warehouse systems. It is not guaranteed to find a plan in every case,
so a robot that can't find one simply waits and tries again next second.
"""

from __future__ import annotations

import heapq
import itertools
from collections import deque
from dataclasses import dataclass, field

from fleet.warehouse import Cell, Warehouse

MAX_DETOUR = 4  # extra cells a route may drive beyond the shortest path; otherwise it waits


@dataclass
class ReservationTable:
    cells: dict[tuple[Cell, int], int] = field(default_factory=dict)  # (cell, time) -> robot id
    moves: dict[tuple[Cell, Cell, int], int] = field(
        default_factory=dict
    )  # (from, to, start time) -> robot id
    parked: dict[Cell, tuple[int, int]] = field(default_factory=dict)  # cell -> (robot id, from time)
    _owned: dict[int, list] = field(default_factory=dict)  # robot id -> its bookings, for release
    _last_use: dict[Cell, int] = field(default_factory=dict)  # latest booked time of each cell

    def is_free(self, cell: Cell, t: int, robot_id: int) -> bool:
        owner = self.cells.get((cell, t))
        if owner is not None and owner != robot_id:
            return False
        park = self.parked.get(cell)
        return park is None or park[0] == robot_id or t < park[1]

    def can_move(self, a: Cell, b: Cell, t: int, robot_id: int) -> bool:
        """Can the robot drive from a (at time t) to b (at time t+1)?"""
        if not self.is_free(b, t + 1, robot_id):
            return False
        swapper = self.moves.get((b, a, t))  # someone driving the other way at the same time
        return swapper is None or swapper == robot_id

    def can_park(self, cell: Cell, t: int, robot_id: int) -> bool:
        """Can the robot stay in cell from time t onwards, forever?"""
        if not self.is_free(cell, t, robot_id):
            return False
        last = self._last_use.get(cell, -1)
        if last < t:
            return True
        return all(
            self.cells.get((cell, s)) in (None, robot_id) for s in range(t, last + 1)
        )  # rare: only when someone has booked this cell for later

    def reserve(self, robot_id: int, path: list[Cell], start_time: int) -> None:
        """Book a route: path[i] at time start_time + i, then park at the last cell."""
        self.release(robot_id)
        owned = []
        for i, cell in enumerate(path):
            t = start_time + i
            self.cells[(cell, t)] = robot_id
            self._last_use[cell] = max(self._last_use.get(cell, -1), t)
            owned.append(("cell", (cell, t)))
            if i + 1 < len(path):
                key = (cell, path[i + 1], t)
                self.moves[key] = robot_id
                owned.append(("move", key))
        self.parked[path[-1]] = (robot_id, start_time + len(path) - 1)
        owned.append(("park", path[-1]))
        self._owned[robot_id] = owned

    def release(self, robot_id: int) -> None:
        """Cancel every booking this robot holds."""
        for kind, key in self._owned.pop(robot_id, []):
            table = {"cell": self.cells, "move": self.moves, "park": self.parked}[kind]
            if kind == "park":
                if table.get(key, (None,))[0] == robot_id:
                    del table[key]
            elif table.get(key) == robot_id:
                del table[key]


def distances_to(warehouse: Warehouse, goal: Cell) -> dict[Cell, int]:
    """True driving distance from every cell to the goal (breadth-first search, cached).

    The cache is stored on the warehouse itself. (It used to be a global dict keyed by
    id(warehouse), but Python reuses the id of a deleted object, so a new map could get
    an old map's distances. Property-based testing found this; see docs/PROPERTY_TESTING.md.)
    """
    _distance_maps = warehouse.__dict__.setdefault("_distance_cache", {})
    key = goal
    if key not in _distance_maps:
        dist = {goal: 0}
        frontier = deque([goal])
        while frontier:
            cell = frontier.popleft()
            for nxt in warehouse.neighbors(cell):
                if nxt not in dist:
                    dist[nxt] = dist[cell] + 1
                    frontier.append(nxt)
        _distance_maps[key] = dist
    return _distance_maps[key]


def space_time_astar(
    warehouse: Warehouse,
    table: ReservationTable,
    robot_id: int,
    start: Cell,
    goal: Cell,
    start_time: int,
    horizon: int | None = None,
    max_detour: int | None = MAX_DETOUR,
) -> list[Cell] | None:
    """Shortest collision-free route, where waiting in place is allowed.

    Returns one cell per second (a repeated cell means "wait"), or None if no
    route can be found within the horizon.

    Waiting costs almost no battery but driving does, so by default a route may
    drive at most MAX_DETOUR cells more than the shortest path; beyond that, it
    waits. max_detour=None removes the limit.
    """
    park = table.parked.get(goal)
    if park is not None and park[0] != robot_id:
        return None  # another robot is parked on the goal: no point searching
    dist = distances_to(warehouse, goal)  # exact distances: a perfect A* heuristic
    if start not in dist:
        return None
    if horizon is None:
        horizon = 2 * dist[start] + 30
    limit = start_time + horizon
    budget = dist[start] + max_detour if max_detour is not None else 10**9  # most cells it may drive
    tie = itertools.count()
    open_heap = [(dist[start], next(tie), start, start_time, 0)]
    came_from: dict[tuple[Cell, int], tuple[Cell, int]] = {}
    seen = {(start, start_time)}

    while open_heap:
        _, _, cell, t, moves = heapq.heappop(open_heap)
        if cell == goal and table.can_park(cell, t, robot_id):
            path = [cell]
            state = (cell, t)
            while state in came_from:
                state = came_from[state]
                path.append(state[0])
            return path[::-1]
        if t >= limit:
            continue
        for nxt in [cell, *warehouse.neighbors(cell)]:  # staying put = waiting one second
            state = (nxt, t + 1)
            new_moves = moves + (nxt != cell)
            if new_moves + dist[nxt] > budget:
                continue  # too long a detour: better to wait
            if state in seen or not table.can_move(cell, nxt, t, robot_id):
                continue
            seen.add(state)
            came_from[state] = (cell, t)
            g = t + 1 - start_time
            heapq.heappush(open_heap, (g + dist[nxt], next(tie), nxt, t + 1, new_moves))
    return None


def count_conflicts(before: list[Cell], after: list[Cell]) -> int:
    """New collisions in one second: robot pairs that end up in the same cell
    (and weren't already sharing it), plus pairs that swap cells head-on."""
    conflicts = 0
    for i in range(len(after)):
        for j in range(i + 1, len(after)):
            if after[i] == after[j] and before[i] != before[j]:
                conflicts += 1
            elif after[i] == before[j] and after[j] == before[i] and before[i] != before[j]:
                conflicts += 1
    return conflicts
