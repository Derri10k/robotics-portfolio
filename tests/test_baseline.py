"""Tests for the regression baselines: a change that makes things worse must turn CI red."""

import json
from pathlib import Path

import pytest

from verify.__main__ import main
from verify.baseline import (
    CHANGED,
    IMPROVEMENT,
    NEW,
    REGRESSION,
    REMOVED,
    UNCHANGED,
    Rule,
    collect_metrics,
    compare,
    load_policy,
    regression_markdown,
    rule_for,
)

ROOT = Path(__file__).resolve().parents[1]
POLICY = ROOT / "baselines" / "policy.yaml"
LOWER = Rule("lower", 0.05, 0.0)
HIGHER = Rule("higher", 0.02, 2.0)
COUNT = Rule("lower", 0.0, 0.0)
NONE = Rule("none", 0.05, 0.0)


def status(old, new, rule):
    [change] = compare({"m": new}, {"m": old}, rule, {})
    return change.status


@pytest.mark.parametrize(
    ("old", "new", "rule", "expected"),
    [
        (1.0, 1.04, LOWER, UNCHANGED),  # within 5%
        (1.0, 1.06, LOWER, REGRESSION),  # 6% worse
        (1.0, 0.90, LOWER, IMPROVEMENT),
        (250, 249, HIGHER, UNCHANGED),  # 1 order fewer: inside the slack of 2
        (250, 240, HIGHER, REGRESSION),  # 4% fewer deliveries
        (250, 260, HIGHER, IMPROVEMENT),
        (0, 0, COUNT, UNCHANGED),
        (0, 1, COUNT, REGRESSION),  # one new collision is always a regression
        (2, 1, COUNT, IMPROVEMENT),
        (0.5, 0.9, NONE, CHANGED),  # reported, never judged
        (0.5, 0.51, NONE, UNCHANGED),
    ],
)
def test_compare_judges_each_direction(old, new, rule, expected):
    assert status(old, new, rule) == expected


def test_new_and_removed_metrics_are_reported_not_failed():
    changes = {c.key: c.status for c in compare({"a": 1, "b": 2}, {"b": 2, "c": 3}, LOWER, {})}
    assert changes == {"a": NEW, "b": UNCHANGED, "c": REMOVED}


def test_rule_is_chosen_by_the_last_word_of_the_key():
    default, rules = load_policy(POLICY)
    assert rule_for("scenario/fleet_nominal/collisions", default, rules).slack == 0
    assert rule_for("campaign/fleet_rush_hour/mean delivered_per_hour", default, rules).better == "higher"
    assert rule_for("campaign/arm_random_moves/p95 max_error_deg", default, rules).better == "lower"
    assert rule_for("scenario/x/something_unknown", default, rules) == default


def test_shipped_policy_covers_every_tracked_metric():
    default, rules = load_policy(POLICY)
    baseline = json.loads((ROOT / "baselines" / "metrics.json").read_text())["metrics"]
    names = {key.rsplit("/", 1)[-1].split(" ")[-1] for key in baseline}
    assert names <= set(rules), f"metrics without a rule: {sorted(names - set(rules))}"
    assert default.better == "none"


def test_bad_policy_is_a_clear_error(tmp_path):
    bad = tmp_path / "policy.yaml"
    bad.write_text("default: {better: sideways}\n")
    with pytest.raises(ValueError, match="lower, higher or none"):
        load_policy(bad)


def test_only_expected_passes_are_tracked(tmp_path):
    scenarios = tmp_path / "v.json"
    scenarios.write_text(
        json.dumps(
            [
                {"file": "s/good.yaml", "expect": "pass", "runs": [{"e": 1.0}, {"e": 3.0}]},
                {"file": "s/negative.yaml", "expect": "fail", "runs": [{"e": 9.0}]},
            ]
        )
    )
    campaigns = tmp_path / "m.json"
    campaigns.write_text(
        json.dumps(
            [
                {
                    "file": "c/day.yaml",
                    "expect": "pass",
                    "targets": [
                        {"target": "success_rate >= 0.95", "estimate": 0.99},
                        {"target": "p95 wait_s <= 60", "estimate": 41.0},
                    ],
                },
                {
                    "file": "c/bad.yaml",
                    "expect": "fail",
                    "targets": [{"target": "success_rate >= 0.9", "estimate": 0}],
                },
            ]
        )
    )
    assert collect_metrics(scenarios, campaigns) == {
        "scenario/good/e": 2.0,  # averaged over the seeds
        "campaign/day/success_rate": 0.99,
        "campaign/day/p95 wait_s": 41.0,
    }


def test_report_lists_what_moved():
    changes = compare({"x/collisions": 1, "x/rms_error_deg": 0.1}, {"x/collisions": 0, "x/rms_error_deg": 0.2},
                      NONE, {"collisions": COUNT, "rms_error_deg": LOWER})  # fmt: skip
    text = regression_markdown(changes)
    assert "**FAIL**" in text
    assert text.index("x/collisions") < text.index("x/rms_error_deg")  # regressions first
    assert "baseline update" in text


# --- end to end: a weaker controller still meets its requirements, but the baseline catches it ---


def scenario(folder: Path, kp: int) -> Path:
    path = folder / "arm.yaml"
    path.write_text(
        f"name: arm\nsystem: arm\nseeds: 2\nparams: {{kp: {kp}, ki: 100, kd: 16}}\n"
        "requirements: ['max_error_deg <= 5']\n"
    )
    return path


def test_degraded_controller_passes_its_requirements_but_fails_the_baseline(tmp_path):
    results, base = tmp_path / "v.json", tmp_path / "metrics.json"
    report = tmp_path / "regression.md"
    files = ["--scenarios", str(results), "--campaigns", str(tmp_path / "none.json")]
    files += ["--baseline", str(base), "--policy", str(POLICY), "--report", str(report)]

    assert main(["baseline", "check", *files]) == 2  # no results yet
    assert (
        main(
            ["run", str(scenario(tmp_path, 160)), "--json", str(results), "--report", str(tmp_path / "v.md")]
        )
        == 0
    )
    assert main(["baseline", "check", *files]) == 2  # no baseline yet
    assert main(["baseline", "update", *files]) == 0
    assert main(["baseline", "check", *files]) == 0
    assert "**PASS**" in report.read_text()

    # Someone "simplifies" the tuning. The scenario still passes...
    assert (
        main(["run", str(scenario(tmp_path, 80)), "--json", str(results), "--report", str(tmp_path / "v.md")])
        == 0
    )
    # ...but tracking got measurably worse, and the baseline check turns CI red.
    assert main(["baseline", "check", *files]) == 1
    text = report.read_text()
    assert "**FAIL**" in text
    assert "scenario/arm/max_error_deg" in text

    # If the trade-off was on purpose, accepting it makes the check pass again.
    assert main(["baseline", "update", *files]) == 0
    assert main(["baseline", "check", *files]) == 0
