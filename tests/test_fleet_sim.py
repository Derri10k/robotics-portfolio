import pytest

from fleet.robot import CHARGE_RATE, MOVE_COST, Robot, RobotState
from fleet.simulator import FleetSimulator, make_fleet, run_random_errands
from fleet.warehouse import default_warehouse


def test_robot_drives_one_cell_per_tick_and_uses_battery():
    robot = Robot(0, (1, 1))
    robot.assign_route([(1, 1), (1, 2), (1, 3)])
    assert robot.state == RobotState.MOVING
    robot.step()
    assert robot.cell == (1, 2)
    assert robot.battery == pytest.approx(100 - MOVE_COST)
    assert robot.step() == "arrived"
    assert robot.state == RobotState.IDLE
    assert robot.distance == 2


def test_route_must_start_where_the_robot_is():
    robot = Robot(0, (1, 1))
    with pytest.raises(ValueError):
        robot.assign_route([(2, 2), (2, 3)])


def test_charging_fills_the_battery_then_stops():
    robot = Robot(0, (1, 1), battery=100 - 2 * CHARGE_RATE + 0.5)
    robot.start_charging()
    robot.step()
    assert robot.state == RobotState.CHARGING
    assert robot.step() == "fully charged"
    assert robot.battery == 100
    assert robot.state == RobotState.IDLE


def test_empty_battery_strands_the_robot():
    robot = Robot(0, (1, 1), battery=MOVE_COST * 1.5)
    robot.assign_route([(1, 1), (1, 2), (1, 3)])
    robot.step()
    assert "STRANDED" in robot.step()
    assert robot.state == RobotState.STRANDED
    with pytest.raises(RuntimeError):
        robot.assign_route([(1, 2), (1, 3)])


def test_energy_aware_policy_refuses_a_trip_it_cannot_return_from():
    w = default_warehouse()
    far_corner = w.drop_offs[-1]
    low = Robot(0, w.chargers[0], battery=30)
    sim = FleetSimulator(w, [low], policy="energy-aware", charge_threshold=10)
    assert not sim.send(low, far_corner)
    naive = FleetSimulator(w, [Robot(0, w.chargers[0], battery=30)], policy="naive", charge_threshold=10)
    assert naive.send(naive.robots[0], far_corner)


def test_low_robot_goes_to_charge_and_recovers():
    w = default_warehouse()
    robot = Robot(0, (2, 8), battery=20)
    sim = FleetSimulator(w, [robot], charge_threshold=25)
    sim.run(5)
    assert robot.going_to_charge or robot.state == RobotState.CHARGING
    sim.run(80)
    assert any(e.text == "fully charged" for e in sim.events)
    assert robot.battery > 95
    assert robot.cell in w.chargers


def test_only_one_robot_per_charger():
    w = default_warehouse()
    robots = make_fleet(w, 3)
    sim = FleetSimulator(w, robots)
    for r in robots:
        r.start_charging()
    extra = Robot(3, (2, 4), battery=10)
    sim.robots.append(extra)
    assert sim.free_chargers() == []
    assert not sim.send_to_charger(extra)


def test_energy_aware_fleet_never_strands_but_naive_low_threshold_does():
    w = default_warehouse()
    safe = run_random_errands(
        FleetSimulator(w, make_fleet(w, 4), policy="energy-aware", charge_threshold=5), 2500, seed=1
    )
    risky = run_random_errands(
        FleetSimulator(w, make_fleet(w, 4), policy="naive", charge_threshold=5), 2500, seed=1
    )
    assert safe.stranded_robots() == []
    assert len(risky.stranded_robots()) > 0
    assert safe.errands_done > risky.errands_done
    assert len(safe.history) == 2501


def test_unknown_policy_is_rejected():
    w = default_warehouse()
    with pytest.raises(ValueError):
        FleetSimulator(w, make_fleet(w, 1), policy="yolo")
