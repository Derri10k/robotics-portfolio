"""Tests for the HTML verification dashboard."""

import json
import re
from html.parser import HTMLParser
from pathlib import Path

import pytest

from verify.__main__ import main
from verify.dashboard import METRICS, describe_check, describe_target, interval_chart, junit_totals, usage

ROOT = Path(__file__).resolve().parents[1]


class TagChecker(HTMLParser):
    """Fails on unbalanced tags, so a broken page can't slip through."""

    VOID = {"meta", "img", "br", "hr", "input", "link", "rect", "circle", "line"}

    def __init__(self):
        super().__init__()
        self.stack: list[str] = []

    def handle_starttag(self, tag, attrs):
        if tag not in self.VOID:
            self.stack.append(tag)

    def handle_startendtag(self, tag, attrs):
        pass

    def handle_endtag(self, tag):
        if tag in self.VOID:
            return
        assert self.stack and self.stack[-1] == tag, f"</{tag}> closes <{self.stack[-1:]}>"
        self.stack.pop()


def assert_well_formed(page: str) -> None:
    checker = TagChecker()
    checker.feed(page)
    assert checker.stack == [], f"unclosed tags: {checker.stack}"


@pytest.mark.parametrize(
    ("requirement", "worst", "expected"),
    [
        ("max_error_deg <= 2", 1.0, 0.5),
        ("final_error_deg <= 0.1", 0.3, 3.0),  # broken: three times the limit
        ("delivered_per_hour >= 200", 250, 0.8),
        ("delivered_per_hour >= 200", 100, 2.0),
        ("collisions == 0", 0, None),  # nothing to measure: shown as held or broken
    ],
)
def test_usage_is_the_share_of_the_limit_used(requirement, worst, expected):
    assert usage(requirement, worst) == (pytest.approx(expected) if expected is not None else None)


def test_interval_chart_draws_estimate_range_and_target():
    svg = interval_chart({"target": "mean x <= 2", "estimate": 1.0, "low": 0.8, "high": 1.2, "passed": True})
    assert svg.count("<circle") == 1 and 'class="range"' in svg and 'class="goal"' in svg
    assert "target 2" in svg and "<title>" in svg  # hover text
    xs = [float(v) for v in re.findall(r'x="([\d.]+)"', svg)]
    assert all(0 <= v <= 300 for v in xs)  # everything stays inside the chart


@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ("max_error_deg <= 1", "Largest tracking error: at most 1°"),
        ("collisions == 0", "Collisions: none"),
        ("delivered_per_hour >= 200", "Orders delivered per hour: at least 200"),
        ("success_rate >= 0.95", "Share of runs that succeeded: at least 95%"),
        (
            "mean p95_wait_s <= 150",
            "Wait for a robot (95th percentile), average over all runs: at most 150 s",
        ),
    ],
)
def test_measurements_are_described_in_plain_language(text, expected):
    assert (describe_target if text.startswith(("success", "mean", "p95 ")) else describe_check)(
        text
    ) == expected


def test_every_tracked_measurement_has_a_readable_name():
    baseline = json.loads((ROOT / "baselines" / "metrics.json").read_text())["metrics"]
    names = {key.rsplit("/", 1)[-1].split(" ")[-1] for key in baseline}
    assert names <= set(METRICS), f"no readable name for: {sorted(names - set(METRICS))}"


def test_junit_totals_count_every_case(tmp_path):
    xml = tmp_path / "j.xml"
    xml.write_text(
        "<testsuites><testsuite>"
        '<testcase classname="tests.t" name="a[1]"/><testcase classname="tests.t" name="a[2]"/>'
        '<testcase classname="tests.t" name="b"><failure/></testcase>'
        '<testcase classname="tests.t" name="c"><skipped/></testcase>'
        "</testsuite></testsuites>"
    )
    assert junit_totals(xml) == (2, 1)
    assert junit_totals(tmp_path / "missing.xml") == (0, 0)


def write_results(tmp_path: Path, passed: bool) -> list[str]:
    scenarios = tmp_path / "v.json"
    scenarios.write_text(
        json.dumps(
            [
                {
                    "name": "Arm <nominal>",  # must be escaped in the page
                    "file": "scenarios/arm_nominal.yaml",
                    "system": "arm",
                    "expect": "pass",
                    "verdict": "PASS" if passed else "FAIL",
                    "as_expected": passed,
                    "requirements": [{"requirement": "max_error_deg <= 1", "worst": 0.6 if passed else 1.4,
                                      "passed": passed}],
                    "runs": [{"max_error_deg": 0.6 if passed else 1.4}],
                }
            ]
        )
    )  # fmt: skip
    reqs = tmp_path / "reqs.yaml"
    reqs.write_text(
        "requirements:\n  - id: ARM-CTL-01\n    title: Tracks well\n    text: It tracks.\n"
        "    priority: must\n    verified_by: ['scenario:arm_nominal']\n"
    )
    return [
        "--scenarios", str(scenarios), "--campaigns", str(tmp_path / "none.json"),
        "--requirements", str(reqs), "--tests", str(tmp_path / "none.xml"),
        "--baseline", str(tmp_path / "metrics.json"), "--policy", str(ROOT / "baselines" / "policy.yaml"),
    ]  # fmt: skip


def test_dashboard_page_for_good_and_bad_results(tmp_path):
    out = tmp_path / "site" / "index.html"
    args = write_results(tmp_path, passed=True)
    assert main(["baseline", "update", *args[:4], "--baseline", str(tmp_path / "metrics.json")]) == 0
    assert main(["dashboard", *args, "--out", str(out)]) == 0
    page = out.read_text()
    assert_well_formed(page)
    assert "All checks passed" in page
    assert "Arm &lt;nominal&gt;" in page and "Arm <nominal>" not in page
    assert "https://" not in page.split("<body>")[0]  # self-contained: nothing loaded from the internet

    args = write_results(tmp_path, passed=False)
    assert main(["dashboard", *args, "--out", str(out)]) == 0
    page = out.read_text()
    assert_well_formed(page)
    assert "Some checks failed" in page and "Not met" in page and "Worse" in page


def test_dashboard_needs_results(tmp_path):
    empty = ["--scenarios", str(tmp_path / "a.json"), "--campaigns", str(tmp_path / "b.json")]
    assert main(["dashboard", *empty, "--out", str(tmp_path / "x.html")]) == 2


def test_dashboard_from_the_real_results_if_present(tmp_path):
    if not (ROOT / "results" / "verification.json").exists():
        pytest.skip("run the scenarios first")
    out = tmp_path / "index.html"
    assert main(["dashboard", "--scenarios", str(ROOT / "results" / "verification.json"),
                 "--campaigns", str(ROOT / "results" / "montecarlo.json"),
                 "--requirements", str(ROOT / "requirements" / "system_requirements.yaml"),
                 "--baseline", str(ROOT / "baselines" / "metrics.json"),
                 "--policy", str(ROOT / "baselines" / "policy.yaml"), "--out", str(out)]) == 0  # fmt: skip
    assert_well_formed(out.read_text())
