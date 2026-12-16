"""Tests for the verification platform: scenario parsing, requirement checks, verdicts and the CLI."""

import json
from pathlib import Path

import pytest

from verify.__main__ import main
from verify.adapters import run_arm, run_fleet
from verify.runner import report_markdown, run_scenario
from verify.scenario import Requirement, Scenario, ScenarioError, find_scenarios, load_scenario

SCENARIO_DIR = Path(__file__).resolve().parents[1] / "scenarios"


def make(**overrides) -> Scenario:
    data = {"name": "test", "system": "arm", "requirements": ["final_error_deg <= 0.1"]}
    data.update(overrides)
    return Scenario.from_dict(data)


# --- requirements -------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "text, metric, op, value",
    [
        ("collisions == 0", "collisions", "==", 0.0),
        ("delivered_per_hour>=220", "delivered_per_hour", ">=", 220.0),
        ("  max_error_deg < 1.5 ", "max_error_deg", "<", 1.5),
        ("offset != -2", "offset", "!=", -2.0),
    ],
)
def test_requirement_parsing(text, metric, op, value):
    req = Requirement.parse(text)
    assert (req.metric, req.op, req.value) == (metric, op, value)


@pytest.mark.parametrize("text", ["collisions = 0", "collisions <= lots", "<= 3", "Collisions == 0", ""])
def test_bad_requirements_are_rejected(text):
    with pytest.raises(ScenarioError):
        Requirement.parse(text)


def test_requirement_holds_and_worst_value():
    at_most = Requirement.parse("collisions <= 2")
    assert at_most.holds(2) and not at_most.holds(3)
    assert at_most.worst([0, 5, 1]) == 5
    at_least = Requirement.parse("delivered >= 100")
    assert at_least.worst([150, 90, 120]) == 90
    exact = Requirement.parse("stranded == 0")
    assert exact.worst([0, 0, 2]) == 2 and exact.worst([0, 0]) == 0
    assert str(Requirement.parse("x <= 1.50")) == "x <= 1.5"
    assert str(exact) == "stranded == 0"


# --- scenario files -----------------------------------------------------------------------------


@pytest.mark.parametrize(
    "overrides, message",
    [
        ({"system": "drone"}, "system must be"),
        ({"expect": "maybe"}, "expect must be"),
        ({"seeds": 0}, "seeds must be"),
        ({"faults": [{"std": 0.1}]}, "needs a 'type'"),
        ({"colour": "red"}, "unknown keys"),
    ],
)
def test_invalid_scenarios_explain_the_problem(overrides, message):
    with pytest.raises(ScenarioError, match=message):
        make(**overrides)


def test_missing_key_is_reported():
    with pytest.raises(ScenarioError, match="missing 'requirements'"):
        Scenario.from_dict({"name": "x", "system": "arm"})


def test_bad_yaml_is_reported(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text("name: [unclosed\n")
    with pytest.raises(ScenarioError, match="not valid YAML"):
        load_scenario(bad)


def test_every_shipped_scenario_loads():
    files = find_scenarios([SCENARIO_DIR])
    assert len(files) >= 10
    scenarios = [load_scenario(f) for f in files]
    assert {s.system for s in scenarios} == {"arm", "fleet"}
    assert any(s.expect == "fail" for s in scenarios), "keep at least one negative test"


# --- adapters and verdicts ----------------------------------------------------------------------


def test_arm_adapter_is_repeatable_and_reports_all_metrics():
    first = run_arm({}, [{"type": "sensor_noise", "std": 0.003}], seed=1)
    again = run_arm({}, [{"type": "sensor_noise", "std": 0.003}], seed=1)
    assert first == again
    assert set(first) == {"max_error_deg", "rms_error_deg", "final_error_deg", "peak_torque"}


def test_arm_faults_make_things_worse():
    nominal = run_arm({}, [], seed=0)
    biased = run_arm({}, [{"type": "sensor_bias", "offset": 0.02}], seed=0)
    assert biased["final_error_deg"] > 10 * nominal["final_error_deg"]


def test_unknown_fault_type_is_rejected():
    with pytest.raises(ValueError, match="unknown arm fault"):
        run_arm({}, [{"type": "lightning"}], seed=0)


def test_fleet_adapter_short_run():
    metrics = run_fleet({"robots": 3, "orders_per_hour": 100, "duration_s": 600}, [], seed=0)
    assert metrics["collisions"] == 0 and metrics["stranded"] == 0
    assert metrics["delivered"] > 0


def test_passing_and_failing_scenarios():
    good = run_scenario(make(seeds=2))
    assert good.verdict == "PASS" and good.as_expected
    sagging = make(params={"kp": 60, "ki": 0, "kd": 8}, faults=[{"type": "payload", "scale": 3}])
    assert run_scenario(sagging).verdict == "FAIL"
    negative = make(
        params={"kp": 60, "ki": 0, "kd": 8}, faults=[{"type": "payload", "scale": 3}], expect="fail"
    )
    result = run_scenario(negative)
    assert result.verdict == "FAIL" and result.as_expected
    assert "PASS" not in report_markdown([result]).split("## Requirement details")[0].split("|---|")[-1]


def test_unknown_metric_is_a_clear_error():
    with pytest.raises(ValueError, match="unknown metric 'speed'"):
        run_scenario(make(requirements=["speed < 3"]))


# --- command line -------------------------------------------------------------------------------


def write(folder: Path, name: str, text: str) -> Path:
    path = folder / name
    path.write_text(text)
    return path


def test_cli_exit_codes_and_reports(tmp_path):
    report, js = tmp_path / "out" / "v.md", tmp_path / "out" / "v.json"
    ok = write(tmp_path, "ok.yaml", "name: ok\nsystem: arm\nrequirements: ['final_error_deg <= 0.1']\n")
    assert main(["run", str(ok), "--report", str(report), "--json", str(js)]) == 0
    assert "1/1 scenarios behaved as expected" in report.read_text()
    assert json.loads(js.read_text())[0]["verdict"] == "PASS"

    wrong = write(
        tmp_path,
        "wrong.yaml",
        "name: w\nsystem: arm\nexpect: fail\nrequirements: ['final_error_deg <= 0.1']\n",
    )
    assert main(["run", str(wrong), "--report", str(report), "--json", str(js)]) == 1

    broken = write(tmp_path, "broken.yaml", "name: b\nsystem: arm\nrequirements: ['speed < 1']\n")
    assert main(["run", str(broken), "--report", str(report), "--json", str(js)]) == 2
    assert main(["run", str(tmp_path / "nothing_here")]) == 2


def test_cli_list(tmp_path, capsys):
    assert main(["list", str(SCENARIO_DIR)]) == 0
    assert "expect fail" in capsys.readouterr().out
