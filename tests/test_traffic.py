from fleet.jobs import generate_orders
from fleet.manager import FleetManager
from fleet.robot import Robot
from fleet.simulator import FleetSimulator, make_fleet
from fleet.traffic import ReservationTable, count_conflicts, space_time_astar
from fleet.warehouse import Warehouse, default_warehouse

CORRIDOR = Warehouse.from_layout("#######\n#.....#\n###.###\n#######")  # a T-junction


def test_reservations_block_other_robots_only():
    table = ReservationTable()
    table.reserve(0, [(1, 1), (1, 2), (1, 3)], start_time=0)
    assert not table.is_free((1, 2), 1, robot_id=1)
    assert table.is_free((1, 2), 1, robot_id=0)  # a robot never blocks itself
    assert table.is_free((1, 2), 5, robot_id=1)  # robot 0 has moved on by then
    assert not table.is_free((1, 3), 50, robot_id=1)  # robot 0 stays parked at the end
    table.release(0)
    assert table.is_free((1, 3), 50, robot_id=1)


def test_head_on_swap_is_not_allowed():
    table = ReservationTable()
    table.reserve(0, [(1, 1), (1, 2)], start_time=0)  # robot 0 drives right at t=0
    assert not table.can_move((1, 2), (1, 1), 0, robot_id=1)  # robot 1 can't drive left through it


def test_planner_waits_for_a_crossing_robot():
    table = ReservationTable()
    # Robot 0 drives along the corridor and passes the junction cell (1, 3) at t=2.
    table.reserve(0, [(1, 1), (1, 2), (1, 3), (1, 4), (1, 5)], start_time=0)
    # Robot 1 comes up from the junction stem and wants (1, 3)... at t=1 the cell
    # in front of it is free, but at t=2 robot 0 is there, so it must time its move.
    path = space_time_astar(CORRIDOR, table, 1, (2, 3), (1, 3), start_time=0)
    assert path is not None and path[-1] == (1, 3)
    arrival = len(path) - 1
    assert arrival != 2
    for t, cell in enumerate(path):
        assert table.is_free(cell, t, robot_id=1)


def test_no_route_when_the_goal_is_occupied_forever():
    table = ReservationTable()
    table.reserve(0, [(1, 5)], start_time=0)  # parked on the goal
    assert space_time_astar(CORRIDOR, table, 1, (1, 1), (1, 5), start_time=0) is None


def test_conflict_counter():
    assert count_conflicts([(1, 1), (1, 3)], [(1, 2), (1, 2)]) == 1  # same cell
    assert count_conflicts([(1, 1), (1, 2)], [(1, 2), (1, 1)]) == 1  # head-on swap
    assert count_conflicts([(1, 1), (1, 3)], [(1, 2), (1, 4)]) == 0


def test_two_robots_crossing_paths():
    w = default_warehouse()
    a, b = Robot(0, (2, 2)), Robot(1, (2, 12))
    free = FleetSimulator(w, [a, b], traffic="none")
    free.send(a, (2, 14), check=False)
    free.send(b, (2, 1), check=False)
    free.run(15)
    assert free.conflicts > 0  # they drive straight through each other

    a, b = Robot(0, (2, 2)), Robot(1, (2, 12))
    safe = FleetSimulator(w, [a, b], traffic="reserve")
    assert safe.send(a, (2, 14), check=False)
    assert safe.send(b, (2, 1), check=False)
    safe.run(30)
    assert safe.conflicts == 0
    assert (a.cell, b.cell) == ((2, 14), (2, 1))  # both still arrive


def test_busy_fleet_with_reservations_never_collides():
    w = default_warehouse()
    sim = FleetSimulator(w, make_fleet(w, 6), charge_threshold=15, traffic="reserve", reserve=15)
    manager = FleetManager(sim, generate_orders(w, 400, 1800, seed=3), "optimal")
    manager.run(1800)
    report = manager.report()
    assert report["collisions"] == 0
    assert report["stranded"] == 0
    assert report["delivered"] > 100


def test_parking_spots_are_on_the_map():
    w = default_warehouse()
    assert len(w.parking) == 8
    assert all(w.is_free(p) and p not in w.pick_points() for p in w.parking)
