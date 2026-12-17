"""Tests for Monte Carlo campaigns: statistics, campaign files, random setups and verdicts."""

import json
from pathlib import Path

import pytest

from verify.__main__ import main
from verify.montecarlo import (
    Campaign,
    Target,
    find_campaigns,
    judge,
    load_campaign,
    mean_interval,
    proportion_interval,
    quantile_interval,
    run_campaign,
    runs_needed,
    sample_setup,
)
from verify.scenario import ScenarioError

ROOT = Path(__file__).resolve().parents[1]
ARM = {
    "name": "arm",
    "system": "arm",
    "runs": 6,
    "faults": [{"type": "payload", "scale": 1}],
    "vary": {"goal.0": {"uniform": [1.0, 2.0]}, "faults.payload.scale": {"choice": [1, 2]}},
    "success": ["final_error_deg <= 0.3"],
    "targets": ["success_rate >= 0.5", "mean max_error_deg <= 5"],
}


# --- statistics ----------------------------------------------------------------------------------


def test_success_rate_interval_matches_known_values():
    low, high = proportion_interval(59, 59, 0.95)
    assert high == 1.0 and low == pytest.approx(0.9505, abs=1e-3)  # 59 out of 59 shows at least 95%
    assert proportion_interval(58, 58, 0.95)[0] < 0.95  # one run fewer is not enough
    low, high = proportion_interval(0, 10, 0.95)
    assert low == 0.0 and high == pytest.approx(0.2589, abs=1e-3)
    low, high = proportion_interval(50, 100, 0.95)
    assert low < 0.5 < high and high - low == pytest.approx(0.17, abs=0.02)


def test_more_runs_give_a_narrower_interval():
    narrow = proportion_interval(950, 1000, 0.95)
    wide = proportion_interval(95, 100, 0.95)
    assert narrow[1] - narrow[0] < wide[1] - wide[0]


def test_runs_needed_is_the_zero_failure_rule():
    assert runs_needed(0.95, 0.95) == 59
    assert runs_needed(0.99, 0.95) == 299
    assert runs_needed(0.9, 0.9) == 22


def test_mean_and_percentile_intervals_contain_the_estimate():
    values = [float(v) for v in range(100)]
    mean, low, high = mean_interval(values, 0.95)
    assert mean == 49.5 and low < mean < high
    p95, low, high = quantile_interval(values, 0.95, 0.95)
    assert low <= p95 <= high and 90 < p95 < 99
    assert mean_interval([3.0, 3.0, 3.0], 0.95) == (3.0, 3.0, 3.0)


# --- campaign files ------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "text, kind, metric",
    [("success_rate >= 0.95", "success_rate", ""), ("mean delivered_per_hour >= 200", "mean", "delivered_per_hour"),
     ("p95 p95_wait_s <= 300", "p95", "p95_wait_s")],
)  # fmt: skip
def test_targets_parse_and_print(text, kind, metric):
    target = Target.parse(text)
    assert (target.kind, target.metric) == (kind, metric) and str(target) == text


@pytest.mark.parametrize("text", ["success_rate == 1", "median x <= 3", "mean <= 3", "p95 x < 3"])
def test_bad_targets_are_explained(text):
    with pytest.raises(ScenarioError, match="can't read target"):
        Target.parse(text)


@pytest.mark.parametrize(
    "change, message",
    [
        ({"runs": 1}, "runs must be"),
        ({"confidence": 95}, "confidence must be"),
        ({"vary": {"robots": {"gaussian": [1, 2]}}}, "must be one of"),
        ({"vary": {"robots": {"uniform": [1]}}}, "needs a list"),
        ({"vary": {"faults.breakdowns.mtbf": {"uniform": [1, 2]}}}, "no 'breakdowns' fault"),
        ({"success": "x <= 1"}, "success must be a list"),
        ({"colour": "red"}, "unknown keys"),
    ],
)
def test_bad_campaigns_are_explained(change, message):
    with pytest.raises(ScenarioError, match=message):
        Campaign.from_dict({**ARM, **change})


def test_every_shipped_campaign_loads():
    campaigns = [load_campaign(p) for p in find_campaigns([ROOT / "campaigns"])]
    assert len(campaigns) >= 4 and {c.system for c in campaigns} == {"arm", "fleet"}
    assert any(c.expect == "fail" for c in campaigns), "keep at least one negative campaign"


# --- random setups and verdicts ------------------------------------------------------------------


def test_each_run_gets_its_own_repeatable_random_setup():
    campaign = Campaign.from_dict(ARM)
    setups = [sample_setup(campaign, i) for i in range(20)]
    assert setups[3] == sample_setup(campaign, 3)  # the same run always gets the same setup
    goals = {round(params["goal"][0], 6) for params, _ in setups}
    assert len(goals) == 20 and all(1.0 <= g <= 2.0 for g in goals)
    assert all(params["goal"][1] == -1.4 for params, _ in setups)  # the other joint keeps its default
    assert {faults[0]["scale"] for _, faults in setups} == {1, 2}
    assert campaign.faults[0]["scale"] == 1  # the campaign itself is not changed


def test_targets_use_the_cautious_end_of_the_interval():
    campaign = Campaign.from_dict(ARM)
    runs = [{"x": 1.0}] * 20
    # 20 successes out of 20: the estimate is 100%, but we can only be sure of about 86%.
    rate = judge(Target.parse("success_rate >= 0.9"), campaign, runs, [True] * 20)
    assert rate.estimate == 1.0 and rate.low < 0.9 and not rate.passed
    assert judge(Target.parse("success_rate >= 0.8"), campaign, runs, [True] * 20).passed


def test_a_small_campaign_runs_end_to_end():
    result = run_campaign(Campaign.from_dict(ARM), workers=1)
    assert len(result.runs) == 6 and all(result.successes)
    assert result.verdict == "PASS" and result.as_expected
    assert result.failure_reasons == {"final_error_deg <= 0.3": 0}


def test_unknown_metric_is_a_clear_error():
    with pytest.raises(ValueError, match="unknown metric 'speed'"):
        run_campaign(Campaign.from_dict({**ARM, "success": ["speed <= 1"]}), workers=1)


def test_campaign_command(tmp_path):
    path = tmp_path / "c.yaml"
    path.write_text(json.dumps(ARM))  # JSON is valid YAML
    report, js = tmp_path / "mc.md", tmp_path / "mc.json"
    args = ["campaign", str(path), "--report", str(report), "--json", str(js), "--workers", "1"]
    assert main(args) == 0
    assert "1/1 campaigns behaved as expected" in report.read_text()
    assert (tmp_path / "mc.png").exists()
    assert json.loads(js.read_text())[0]["successes"] == 6
    path.write_text(json.dumps({**ARM, "expect": "fail"}))
    assert main(args) == 1
    assert main(["campaign", str(tmp_path / "missing")]) == 2
