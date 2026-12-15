import random

import pytest

from fleet.planner import astar, dijkstra, manhattan
from fleet.warehouse import Warehouse, default_warehouse


def is_valid_path(w, path, start, goal):
    if path[0] != start or path[-1] != goal:
        return False
    for a, b in zip(path, path[1:]):
        if manhattan(a, b) != 1 or not w.is_free(b):
            return False
    return True


def test_straight_line_in_open_corridor():
    w = default_warehouse()
    result = astar(w, (1, 1), (1, 10))
    assert result.cost == 9
    assert all(r == 1 for r, _ in result.path)


def test_path_goes_around_a_shelf():
    w = default_warehouse()
    start, goal = (2, 4), (5, 4)  # shelf block in between
    result = astar(w, start, goal)
    assert result.found
    assert result.cost > manhattan(start, goal)
    assert is_valid_path(w, result.path, start, goal)


def test_start_equals_goal():
    w = default_warehouse()
    result = astar(w, (2, 2), (2, 2))
    assert result.path == [(2, 2)]
    assert result.cost == 0


def test_unreachable_goal_returns_empty_path():
    w = Warehouse.from_layout("#####\n#.#.#\n#####")
    result = astar(w, (1, 1), (1, 3))
    assert not result.found
    assert result.cost == 0


def test_blocked_start_or_goal_is_an_error():
    w = default_warehouse()
    with pytest.raises(ValueError):
        astar(w, (0, 0), (2, 2))


def test_astar_matches_dijkstra_and_expands_fewer_cells():
    w = default_warehouse()
    rng = random.Random(0)
    free = w.free_cells()
    total_a = total_d = 0
    for _ in range(100):
        start, goal = rng.sample(free, 2)
        a = astar(w, start, goal)
        d = dijkstra(w, start, goal)
        assert a.cost == d.cost  # both optimal
        assert is_valid_path(w, a.path, start, goal)
        total_a += a.expanded
        total_d += d.expanded
    assert total_a < total_d
