"""The C++ planner core must give exactly the same answers as the Python code.

Skipped if the C++ core hasn't been built (see 'C++ planner core' in the README).
"""

import random

import pytest

fleet_core = pytest.importorskip("fleet.fleet_core")

from fleet.jobs import generate_orders  # noqa: E402
from fleet.manager import FleetManager  # noqa: E402
from fleet.planner import astar  # noqa: E402
from fleet.simulator import FleetSimulator, make_fleet  # noqa: E402
from fleet.traffic import ReservationTable, space_time_astar  # noqa: E402
from fleet.warehouse import default_warehouse  # noqa: E402


def core_grid(w):
    return fleet_core.Grid(
        w.rows, w.cols, [1 if w.is_free((r, c)) else 0 for r in range(w.rows) for c in range(w.cols)]
    )


def test_grid_astar_matches_python():
    w = default_warehouse()
    grid = core_grid(w)
    rng = random.Random(1)
    for _ in range(300):
        a, b = rng.sample(w.free_cells(), 2)
        py = astar(w, a, b)
        path, expanded = fleet_core.astar(grid, a, b)
        assert path == py.path
        assert expanded == py.expanded


def test_reservation_table_matches_python():
    w = default_warehouse()
    rng = random.Random(2)
    py, cc = ReservationTable(), fleet_core.ReservationTable()
    for robot_id in range(6):
        a, b = rng.sample(w.free_cells(), 2)
        path = astar(w, a, b).path
        py.reserve(robot_id, path, robot_id)
        cc.reserve(robot_id, path, robot_id)
    py.release(3)
    cc.release(3)
    for _ in range(2000):
        cell, other = rng.sample(w.free_cells(), 2)
        t, rid = rng.randint(0, 40), rng.randint(0, 7)
        assert cc.is_free(cell, t, rid) == py.is_free(cell, t, rid)
        assert cc.can_park(cell, t, rid) == py.can_park(cell, t, rid)
        assert cc.can_move(cell, other, t, rid) == py.can_move(cell, other, t, rid)


def test_space_time_astar_matches_python():
    w = default_warehouse()
    grid = core_grid(w)
    rng = random.Random(3)
    py, cc = ReservationTable(), fleet_core.ReservationTable()
    for robot_id in range(8):
        a, b = rng.sample(w.free_cells(), 2)
        path = astar(w, a, b).path
        py.reserve(robot_id, path, 0)
        cc.reserve(robot_id, path, 0)
    for _ in range(300):
        a, b = rng.sample(w.free_cells(), 2)
        t = rng.randint(0, 15)
        assert fleet_core.space_time_astar(grid, cc, 99, a, b, t) == space_time_astar(w, py, 99, a, b, t)
        assert fleet_core.space_time_astar(grid, cc, 99, a, b, t, max_detour=-1) == space_time_astar(
            w, py, 99, a, b, t, max_detour=None
        )


def test_whole_simulation_is_identical_with_either_backend():
    w = default_warehouse()

    def run(backend):
        sim = FleetSimulator(
            w, make_fleet(w, 6), charge_threshold=15, traffic="reserve", reserve=15, backend=backend
        )
        manager = FleetManager(sim, generate_orders(w, 400, 1200, seed=2), "optimal")
        manager.run(1200)
        return manager.report(), [r.cell for r in sim.robots], [e.text for e in sim.events]

    assert run("python") == run("cpp")
