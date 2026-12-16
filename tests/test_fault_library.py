"""Tests for the fault-injection library and fault severity sweeps."""

from pathlib import Path

import numpy as np
import pytest

from fleet.jobs import generate_orders
from fleet.warehouse import default_warehouse
from verify.__main__ import main
from verify.adapters import run_arm
from verify.faults import CATALOGUE, catalogue_markdown, make_faults
from verify.scenario import Requirement, Scenario
from verify.sweep import USAGE_CAP, sweep, usage, with_fault

ZERO = np.zeros(2)
RNG = np.random.default_rng(0)


def one(spec: dict, system: str = "arm"):
    (fault,) = make_faults([spec], system)
    return fault


# --- the catalogue -------------------------------------------------------------------------------


def test_catalogue_is_complete_and_documented():
    assert len(CATALOGUE) >= 10
    for name, cls in CATALOGUE.items():
        assert cls.NAME == name and cls.SYSTEM in ("arm", "fleet")
        assert cls.SUMMARY.endswith(".") and cls.CATEGORY
        assert all(p.meaning for p in cls.PARAMS.values())
    text = catalogue_markdown()
    assert all(f"`{name}`" in text for name in CATALOGUE)


def test_typos_and_wrong_systems_are_caught():
    with pytest.raises(ValueError, match="has no parameter"):
        make_faults([{"type": "sensor_noise", "stdd": 0.1}], "arm")
    with pytest.raises(ValueError, match="unknown arm fault 'breakdowns'"):
        make_faults([{"type": "breakdowns"}], "arm")
    with pytest.raises(ValueError, match="unknown fleet fault"):
        make_faults([{"type": "lightning"}], "fleet")


# --- arm faults, one control step at a time ------------------------------------------------------


def test_fault_is_only_active_in_its_window():
    fault = one({"type": "sensor_bias", "offset": 0.1, "start": 1.0, "duration": 0.5})
    assert [fault.active(t) for t in (0.99, 1.0, 1.49, 1.5)] == [False, True, True, False]
    assert one({"type": "sensor_bias"}).active(1e6)  # no duration: lasts to the end


def test_bias_moves_only_the_chosen_joint():
    pos, _ = one({"type": "sensor_bias", "offset": 0.1, "joint": 2}).measure(0, ZERO, ZERO, RNG)
    assert pos.tolist() == [0.0, 0.1]


def test_freeze_holds_the_reading_then_lets_go():
    fault = one({"type": "sensor_freeze", "start": 1.0, "duration": 0.01})
    held, _ = fault.measure(1.0, np.array([1.0, 2.0]), ZERO, RNG)
    still, vel = fault.measure(1.005, np.array([1.5, 2.5]), np.ones(2), RNG)
    after, _ = fault.measure(1.02, np.array([1.7, 2.7]), ZERO, RNG)
    assert held.tolist() == still.tolist() == [1.0, 2.0] and vel.tolist() == [0.0, 0.0]
    assert after.tolist() == [1.7, 2.7]


def test_spike_lasts_one_control_step():
    fault = one({"type": "sensor_spike", "size": 0.5, "start": 1.0})
    assert fault.measure(1.0, ZERO, ZERO, RNG)[0][0] == 0.5
    assert fault.measure(1.001, ZERO, ZERO, RNG)[0][0] == 0.0


def test_actuator_faults():
    torque = np.array([10.0, 10.0])
    assert one({"type": "weak_motor", "factor": 0.3}).command(0, torque).tolist() == [3.0, 3.0]
    assert one({"type": "weak_motor", "factor": 0.3, "joint": 1}).command(0, torque).tolist() == [3.0, 10.0]
    dropout = one({"type": "motor_dropout", "joint": 2, "start": 1.0, "duration": 0.1})
    assert dropout.command(1.05, torque).tolist() == [10.0, 0.0]
    assert dropout.command(0.5, torque).tolist() == [10.0, 10.0]


def test_control_delay_sends_each_command_late():
    fault = one({"type": "control_delay", "delay_ms": 3})
    out = [fault.command(i * 0.001, np.array([float(i), 0.0]))[0] for i in range(6)]
    assert out == [0.0, 0.0, 0.0, 0.0, 1.0, 2.0]


def test_payload_can_arrive_mid_move():
    fault = one({"type": "payload", "scale": 3, "start": 1.5})
    load = np.array([-1.0, -1.0])
    assert fault.load(1.0, load).tolist() == [-1.0, -1.0]
    assert fault.load(2.0, load).tolist() == [-3.0, -3.0]


def test_transient_motor_fault_disturbs_the_arm_but_it_recovers():
    nominal = run_arm({}, [], seed=0)
    faulty = run_arm({}, [{"type": "motor_dropout", "duration": 0.1}], seed=0)
    assert faulty["max_error_deg"] > nominal["max_error_deg"]
    assert faulty["final_error_deg"] < 0.1


# --- fleet faults --------------------------------------------------------------------------------


def test_robot_breakdown_is_one_planned_event():
    (event,) = one({"type": "robot_breakdown", "robot": 2, "at": 900}, "fleet").breakdowns(6, 3600, 0)
    assert (event.tick, event.robot_id) == (900, 2)
    with pytest.raises(ValueError, match="doesn't exist"):
        one({"type": "robot_breakdown", "robot": 9}, "fleet").breakdowns(6, 3600, 0)


def test_demand_surge_adds_orders_only_during_the_surge():
    w = default_warehouse()
    base = generate_orders(w, 250, 3600, seed=1)
    surge = one(
        {"type": "demand_surge", "factor": 3, "start": 1200, "duration": 600, "per_hour": 250}, "fleet"
    )
    orders = surge.orders(base, w, 3600, seed=1)
    added = len(orders) - len(base)
    assert 60 < added < 110  # 2 x 250/h extra for 10 minutes: about 83, give or take
    in_window = sum(1200 <= j.created < 1800 for j in orders) - sum(1200 <= j.created < 1800 for j in base)
    assert in_window == added
    assert [j.job_id for j in orders] == list(range(len(orders)))
    assert [j.created for j in orders] == sorted(j.created for j in orders)
    calm = one({"type": "demand_surge", "factor": 1}, "fleet")
    assert calm.orders(base, w, 3600, 1) is base


# --- sweeps --------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "requirement, worst, expected",
    [
        ("max_error_deg <= 2", 1.0, 0.5),
        ("max_error_deg <= 2", 5.0, USAGE_CAP),
        ("delivered >= 200", 250.0, 0.8),
        ("collisions == 0", 0.0, 0.0),
        ("collisions == 0", 3.0, USAGE_CAP),
        ("collisions <= 0", 1.0, USAGE_CAP),
    ],
)
def test_requirement_usage(requirement, worst, expected):
    assert usage(Requirement.parse(requirement), worst) == pytest.approx(expected)


def test_with_fault_changes_a_copy():
    base = Scenario.from_dict(
        {
            "name": "x",
            "system": "arm",
            "requirements": ["max_error_deg <= 1"],
            "faults": [{"type": "payload"}],
        }
    )
    changed = with_fault(base, "payload", "scale", 5)
    added = with_fault(base, "control_delay", "delay_ms", 10)
    assert changed.faults == [{"type": "payload", "scale": 5}]
    assert added.faults[-1] == {"type": "control_delay", "delay_ms": 10}
    assert base.faults == [{"type": "payload"}]


def test_sweep_finds_the_breaking_point():
    scenario = Scenario.from_dict({"name": "x", "system": "arm", "requirements": ["max_error_deg <= 1"]})
    result = sweep(scenario, "control_delay", "delay_ms", [0, 10, 25, 5])
    assert [p.passed for p in result.points] == [True, True, False, True]
    assert result.tolerance_limit == 10 and result.breaking_point.value == 25


def test_faults_and_sweep_commands(tmp_path, capsys):
    out = tmp_path / "catalog.md"
    assert main(["faults", "--markdown", str(out)]) == 0
    assert "# Fault catalogue" in out.read_text()
    scenario = tmp_path / "s.yaml"
    scenario.write_text("name: s\nsystem: arm\nrequirements: ['max_error_deg <= 1']\n")
    assert (
        main(["sweep", str(scenario), "--fault", "control_delay", "--param", "delay_ms", "--values", "0,25"])
        == 0
    )
    assert "Tolerance limit: delay_ms = 0. Breaks at 25" in capsys.readouterr().out
    assert main(["sweep", str(scenario), "--fault", "control_delay", "--param", "lag", "--values", "1"]) == 2


def test_committed_fault_catalogue_is_up_to_date():
    path = Path(__file__).resolve().parents[1] / "docs" / "FAULT_CATALOG.md"
    assert path.read_text() == catalogue_markdown(), (
        "run: python -m verify faults --markdown docs/FAULT_CATALOG.md"
    )
