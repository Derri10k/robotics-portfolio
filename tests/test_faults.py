from fleet.faults import Breakdown, generate_breakdowns
from fleet.jobs import Job, JobStatus, generate_orders
from fleet.manager import FleetManager
from fleet.robot import Robot, RobotState
from fleet.simulator import FleetSimulator, make_fleet
from fleet.warehouse import default_warehouse


def test_breakdowns_are_sorted_and_never_overlap_a_repair():
    events = generate_breakdowns(robots=4, ticks=36000, mtbf=1800, repair_time=300, seed=1)
    assert [e.tick for e in events] == sorted(e.tick for e in events)
    for robot_id in range(4):
        times = [e.tick for e in events if e.robot_id == robot_id]
        assert all(b - a >= 300 for a, b in zip(times, times[1:]))
    assert 40 < len(events) < 120  # about 4 robots x 10 hours / 0.5 hours, minus repair time


def test_broken_robot_freezes_goes_silent_and_is_repaired():
    w = default_warehouse()
    robot = Robot(0, (2, 2))
    sim = FleetSimulator(w, [robot], breakdowns=[Breakdown(3, 0, repair_time=20)], heartbeat_timeout=3)
    sim.send(robot, (2, 14), check=False)
    sim.run(3)
    frozen_at = robot.cell
    assert robot.state == RobotState.BROKEN
    reported = []
    for _ in range(10):
        sim.step()
        assert robot.cell == frozen_at
        reported += sim.watchdog()
    assert reported == [robot]  # reported exactly once
    sim.run(15)
    assert robot.state == RobotState.IDLE
    assert robot.last_heartbeat == sim.tick


def test_recovery_hands_an_unpicked_order_to_the_queue():
    w = default_warehouse()
    robot = Robot(0, (2, 2))
    sim = FleetSimulator(w, [robot], traffic="reserve", breakdowns=[Breakdown(2, 0, repair_time=500)])
    job = Job(0, (2, 14), w.drop_offs[0], created=0)
    manager = FleetManager(sim, [job], "greedy")
    manager.run(12)
    assert job.status == JobStatus.WAITING
    assert robot.job is None
    assert manager.reassigned == 1
    assert manager.detection_delays == [sim.heartbeat_timeout]  # noticed after the timeout


def test_recovery_replans_robots_that_would_drive_into_the_broken_one():
    w = default_warehouse()
    broken, mover = Robot(0, (2, 8)), Robot(1, (2, 2))
    sim = FleetSimulator(w, [broken, mover], traffic="reserve", breakdowns=[Breakdown(1, 0, repair_time=500)])
    sim.send(broken, (2, 9), check=False)  # it books (2, 8) -> (2, 9) and then breaks at once
    manager = FleetManager(sim, [], "greedy")
    manager.step()
    sim.send(mover, (2, 14), check=False)  # plans straight along row 2, trusting the old booking
    assert (2, 8) in mover.route
    manager.run(40)
    assert sim.conflicts == 0
    assert any(e.robot_id == 1 and e.text == "arrived" for e in sim.events)  # it still got there
    assert any("re-planned" in e.text for e in sim.events)


def test_recovery_prevents_most_breakdown_collisions():
    w = default_warehouse()

    def run(recovery):
        sim = FleetSimulator(
            w,
            make_fleet(w, 6),
            charge_threshold=15,
            traffic="reserve",
            reserve=15,
            breakdowns=generate_breakdowns(6, 3600, 900, 300, seed=4),
        )
        manager = FleetManager(sim, generate_orders(w, 250, 3600, seed=4), "optimal", recovery=recovery)
        manager.run(3600)
        return manager.report()

    without, with_recovery = run(False), run(True)
    assert without["breakdowns"] > 5
    assert with_recovery["collisions"] < without["collisions"]
    assert with_recovery["stranded"] == 0
