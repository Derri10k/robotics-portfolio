from fleet.jobs import generate_orders
from fleet.manager import FleetManager
from fleet.simulator import FleetSimulator, make_fleet
from fleet.warehouse import default_warehouse, four_drop_off_warehouse


def test_four_drop_off_layout_only_adds_stations():
    base, four = default_warehouse(), four_drop_off_warehouse()
    assert len(four.drop_offs) == 4
    assert set(base.drop_offs) < set(four.drop_offs)
    assert four.free_cells() == base.free_cells()
    assert four.chargers == base.chargers
    assert four.parking == base.parking


def test_robot_time_is_fully_accounted_for():
    w = default_warehouse()
    sim = FleetSimulator(w, make_fleet(w, 4), charge_threshold=15, traffic="reserve", reserve=15)
    manager = FleetManager(sim, generate_orders(w, 300, 1200, seed=0), "optimal")
    manager.run(1200)
    assert sum(manager.robot_seconds.values()) == 4 * 1200
    assert 0.3 < manager.report()["utilisation"] < 1.0


def test_more_drop_offs_deliver_more_when_stations_are_the_bottleneck():
    def delivered(w):
        sim = FleetSimulator(w, make_fleet(w, 6), charge_threshold=15, traffic="reserve", reserve=15)
        manager = FleetManager(sim, generate_orders(w, 600, 1800, seed=1), "optimal")
        manager.run(1800)
        return manager.report()["delivered"]

    assert delivered(four_drop_off_warehouse()) > 1.2 * delivered(default_warehouse())
