"""Tests for requirements traceability: loading requirements, reading results, and the matrix."""

import json
import re
from pathlib import Path

import pytest

from verify.__main__ import main
from verify.scenario import ScenarioError
from verify.trace import (
    FAILED,
    INCOMPLETE,
    NOT_COVERED,
    VERIFIED,
    SystemRequirement,
    blocking,
    build_matrix,
    load_requirements,
    load_test_results,
    traceability_markdown,
    untraced_scenarios,
)

ROOT = Path(__file__).resolve().parents[1]
REQUIREMENTS = ROOT / "requirements" / "system_requirements.yaml"


def req(req_id="FLT-SAF-01", priority="must", evidence=()):
    return SystemRequirement(req_id, "title", "text", priority, list(evidence))


def write_requirements(tmp_path, body: str) -> Path:
    path = tmp_path / "reqs.yaml"
    path.write_text(body)
    return path


GOOD = """requirements:
  - id: FLT-SAF-01
    title: No collisions
    text: Robots never collide.
    priority: must
    verified_by: [scenario:fleet_nominal, "test:tests/test_traffic.py::test_conflict_counter"]
"""


# --- the shipped requirements file: checked without running anything --------------------------


def test_shipped_requirements_load_with_unique_ids():
    reqs = load_requirements(REQUIREMENTS)
    assert len(reqs) >= 15
    assert all(r.verified_by for r in reqs), "every requirement needs evidence"


def test_every_linked_scenario_and_test_exists():
    """Catches a renamed scenario or test straight away, before the matrix goes INCOMPLETE."""
    for r in load_requirements(REQUIREMENTS):
        for ref in r.verified_by:
            kind, _, name = ref.partition(":")
            if kind in ("scenario", "campaign"):
                assert (ROOT / f"{kind}s" / f"{name}.yaml").exists(), f"{r.id}: no {kind} {name}"
            else:
                file, _, func = name.partition("::")
                source = (ROOT / file).read_text()
                assert re.search(rf"^def {func}\(", source, re.M), f"{r.id}: no test {name}"


def test_every_scenario_and_campaign_verifies_some_requirement():
    linked = {ref for r in load_requirements(REQUIREMENTS) for ref in r.verified_by}
    for kind in ("scenario", "campaign"):
        for path in (ROOT / f"{kind}s").glob("*.yaml"):
            assert f"{kind}:{path.stem}" in linked, f"{path.name} is not linked to any requirement"


# --- loading requirements ------------------------------------------------------------------------


def test_good_requirements_file(tmp_path):
    (r,) = load_requirements(write_requirements(tmp_path, GOOD))
    assert r.id == "FLT-SAF-01" and r.priority == "must" and len(r.verified_by) == 2


@pytest.mark.parametrize(
    "change, message",
    [
        (("id: FLT-SAF-01", "id: safety-1"), "must look like"),
        (("priority: must", "priority: maybe"), "priority must be"),
        (("scenario:fleet_nominal", "fleet_nominal"), "must start with"),
        (("    title: No collisions\n", ""), "missing"),
    ],
)
def test_bad_requirements_are_explained(tmp_path, change, message):
    with pytest.raises(ScenarioError, match=message):
        load_requirements(write_requirements(tmp_path, GOOD.replace(*change)))


def test_duplicate_ids_are_rejected(tmp_path):
    twice = GOOD + GOOD.split("requirements:\n")[1]
    with pytest.raises(ScenarioError, match="duplicate id"):
        load_requirements(write_requirements(tmp_path, twice))


def test_missing_file_is_a_clear_error(tmp_path):
    with pytest.raises(ScenarioError, match="can't read"):
        load_requirements(tmp_path / "nope.yaml")


# --- reading test results ------------------------------------------------------------------------

JUNIT = """<?xml version="1.0"?>
<testsuites><testsuite>
  <testcase classname="tests.test_a" name="test_ok"/>
  <testcase classname="tests.test_a" name="test_bad"><failure message="boom"/></testcase>
  <testcase classname="tests.test_a" name="test_skip"><skipped/></testcase>
  <testcase classname="tests.test_a" name="test_cases[1]"/>
  <testcase classname="tests.test_a" name="test_cases[2]"><error message="x"/></testcase>
  <testcase classname="tests.test_a" name="test_cases[3]"/>
</testsuite></testsuites>
"""


def test_junit_results_are_read_and_parametrised_cases_folded(tmp_path):
    path = tmp_path / "junit.xml"
    path.write_text(JUNIT)
    results = load_test_results(path)
    assert results == {
        "tests/test_a.py::test_ok": "pass",
        "tests/test_a.py::test_bad": "FAIL",
        "tests/test_a.py::test_skip": "skipped",
        "tests/test_a.py::test_cases": "FAIL",
    }
    assert load_test_results(tmp_path / "missing.xml") == {}


# --- the matrix ----------------------------------------------------------------------------------

SCENARIOS = {
    "good": {"file": "scenarios/good.yaml", "expect": "pass", "verdict": "PASS", "as_expected": True},
    "negative": {"file": "scenarios/negative.yaml", "expect": "fail", "verdict": "FAIL", "as_expected": True},
    "broken": {"file": "scenarios/broken.yaml", "expect": "pass", "verdict": "FAIL", "as_expected": False},
    "spare": {"file": "scenarios/spare.yaml", "expect": "pass", "verdict": "PASS", "as_expected": True},
}
TESTS = {"tests/t.py::test_ok": "pass", "tests/t.py::test_skip": "skipped"}


@pytest.mark.parametrize(
    "evidence, status",
    [
        (["scenario:good", "test:tests/t.py::test_ok"], VERIFIED),
        (["scenario:negative"], VERIFIED),  # failed as expected, so the check works
        (["scenario:good", "scenario:broken"], FAILED),
        (["scenario:renamed"], INCOMPLETE),
        (["test:tests/t.py::test_skip"], INCOMPLETE),
        ([], NOT_COVERED),
    ],
)
def test_requirement_status(evidence, status):
    (row,) = build_matrix([req(evidence=evidence)], SCENARIOS, TESTS)
    assert row.status == status


def test_only_must_requirements_block_the_build():
    rows = build_matrix(
        [req("ARM-CTL-01", "must", ["scenario:broken"]), req("ARM-ROB-03", "should", ["scenario:broken"])],
        SCENARIOS,
        TESTS,
    )
    assert [r.requirement.id for r in blocking(rows)] == ["ARM-CTL-01"]


def test_markdown_lists_untraced_scenarios_and_links_evidence():
    rows = build_matrix([req(evidence=["scenario:good", "test:tests/t.py::test_ok"])], SCENARIOS, TESTS)
    untraced = untraced_scenarios(rows, SCENARIOS)
    assert untraced == ["broken", "negative", "spare"]
    text = traceability_markdown(rows, untraced)
    assert "**1/1 requirements verified**" in text
    assert "[FLT-SAF-01](#flt-saf-01)" in text
    assert "[good](../scenarios/good.yaml)" in text and "[`test_ok`](../tests/t.py)" in text
    assert "verify no requirement:** broken, negative, spare" in text


def test_trace_command_exit_codes(tmp_path):
    reqs = write_requirements(tmp_path, GOOD)
    scen = tmp_path / "v.json"
    scen.write_text(json.dumps([dict(SCENARIOS["good"], file="scenarios/fleet_nominal.yaml")]))
    junit = tmp_path / "junit.xml"
    junit.write_text(
        '<testsuite><testcase classname="tests.test_traffic" name="test_conflict_counter"/></testsuite>'
    )
    out = tmp_path / "TRACE.md"
    args = [
        "trace",
        "--requirements",
        str(reqs),
        "--scenarios",
        str(scen),
        "--tests",
        str(junit),
        "--out",
        str(out),
    ]
    assert main(args) == 0
    assert "VERIFIED" in out.read_text()
    junit.write_text(
        '<testsuite><testcase classname="tests.test_traffic" name="test_conflict_counter"><failure/></testcase></testsuite>'
    )
    assert main(args) == 1
    assert main(["trace", "--requirements", str(tmp_path / "none.yaml")]) == 2
