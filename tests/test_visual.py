from fleet.jobs import Job
from fleet.manager import FleetManager
from fleet.robot import Robot
from fleet.simulator import FleetSimulator, make_fleet
from fleet.visual import cell_center, occupancy_data, robot_activity, status
from fleet.warehouse import default_warehouse


def test_cell_centres_use_map_coordinates():
    w = default_warehouse()
    assert cell_center((w.rows - 1, 0), w) == (0.5, 0.5)  # bottom-left cell
    assert cell_center((0, w.cols - 1), w) == (w.cols - 0.5, w.rows - 0.5)  # top-right cell


def test_occupancy_grid_marks_shelves_and_walls():
    w = default_warehouse()
    data = occupancy_data(w)
    assert len(data) == w.rows * w.cols
    for r, c in [(0, 0), (3, 3), (2, 2), (1, 1)]:
        y = w.rows - 1 - r
        assert data[y * w.cols + c] == (0 if w.is_free((r, c)) else 100)


def test_activity_and_status_follow_the_fleet():
    w = default_warehouse()
    robot = Robot(0, (2, 2))
    sim = FleetSimulator(w, [robot], traffic="reserve")
    manager = FleetManager(sim, [], "greedy")
    assert robot_activity(robot, manager) == "idle"
    job = manager.add_order((2, 6), w.drop_offs[0])
    assert isinstance(job, Job) and job.created == sim.tick
    manager.run(3)
    assert robot_activity(robot, manager) == "moving"
    assert sim.break_robot(robot, repair_time=5)
    assert robot_activity(robot, manager) == "broken"
    summary = status(manager)
    assert summary["robots"][0]["activity"] == "broken"
    assert summary["waiting"] + len([r for r in sim.robots if r.job is not None]) == 1


def test_live_orders_get_delivered():
    w = default_warehouse()
    sim = FleetSimulator(w, make_fleet(w, 3), traffic="reserve", reserve=15)
    manager = FleetManager(sim, [], "optimal")
    for pick in w.pick_points()[:5]:
        manager.add_order(pick, w.drop_offs[0])
    manager.run(400)
    assert status(manager)["delivered"] == 5
