import pytest

from fleet.allocation import first_free, greedy, optimal
from fleet.jobs import Job, JobStatus, generate_orders
from fleet.manager import FleetManager
from fleet.robot import Robot
from fleet.simulator import FleetSimulator, make_fleet
from fleet.warehouse import default_warehouse


def test_orders_arrive_at_roughly_the_requested_rate():
    w = default_warehouse()
    orders = generate_orders(w, per_hour=360, ticks=36000, seed=1)  # 10 hours
    assert 3200 < len(orders) < 4000
    assert [o.created for o in orders] == sorted(o.created for o in orders)
    picks = set(w.pick_points())
    assert all(o.pick in picks and o.drop in w.drop_offs for o in orders)


def two_robots_two_jobs():
    """Greedy gives the oldest job to the nearest robot; optimal finds a shorter total."""
    w = default_warehouse()
    robots = [Robot(0, (1, 12)), Robot(1, (1, 20))]
    sim = FleetSimulator(w, robots)
    drop = w.drop_offs[0]
    jobs = [Job(0, (1, 14), drop, created=0), Job(1, (1, 10), drop, created=1)]
    return sim, jobs, robots


def total_empty(sim, pairs):
    return sum(sim.distance(r.cell, j.pick) for r, j in pairs)


def test_greedy_vs_optimal_on_a_classic_case():
    sim, jobs, robots = two_robots_two_jobs()
    g = greedy(sim, jobs, robots)
    o = optimal(sim, jobs, robots)
    assert {(r.robot_id, j.job_id) for r, j in g} == {(0, 0), (1, 1)}
    assert {(r.robot_id, j.job_id) for r, j in o} == {(0, 1), (1, 0)}
    assert total_empty(sim, o) == 8 < total_empty(sim, g) == 12


def test_first_free_ignores_distance():
    sim, jobs, robots = two_robots_two_jobs()
    pairs = first_free(sim, jobs, list(reversed(robots)))
    assert (pairs[0][0].robot_id, pairs[0][1].job_id) == (0, 0)


def test_allocators_respect_the_battery_check():
    sim, jobs, robots = two_robots_two_jobs()
    robots[1].battery = 8  # cannot do any job and still reach a charger
    for allocate in (first_free, greedy, optimal):
        pairs = allocate(sim, jobs, robots)
        assert [r.robot_id for r, _ in pairs] == [0]


def test_manager_delivers_every_order_at_light_load():
    w = default_warehouse()
    orders = generate_orders(w, per_hour=100, ticks=1800, seed=2)
    sim = FleetSimulator(w, make_fleet(w, 4), charge_threshold=15)
    manager = FleetManager(sim, orders, "optimal")
    manager.run(2400)  # 10 extra minutes to finish the last orders
    assert all(j.status == JobStatus.DONE for j in orders)
    for j in orders:
        assert j.created <= j.assigned <= j.picked <= j.done
    report = manager.report()
    assert report["stranded"] == 0
    assert report["backlog"] == 0
    assert report["delivered"] == len(orders)


def test_unknown_strategy_is_rejected():
    w = default_warehouse()
    with pytest.raises(ValueError):
        FleetManager(FleetSimulator(w, make_fleet(w, 1)), [], "random")
