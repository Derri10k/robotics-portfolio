"""Requirements traceability: which evidence shows that each system requirement is met?

Inputs:
    requirements/system_requirements.yaml   the requirements, each with its evidence
    results/verification.json               scenario results  (python -m verify run scenarios/)
    results/montecarlo.json                 campaign results  (python -m verify campaign campaigns/)
    results/junit.xml                       unit test results (python -m pytest)

Output: a traceability matrix (docs/TRACEABILITY.md), one row per requirement:

    VERIFIED      it has evidence, and every piece of evidence passed
    FAILED        a scenario or test linked to it failed
    INCOMPLETE    a linked scenario or test was not found or did not run (renamed? skipped?)
    NOT COVERED   no evidence at all

It also lists scenarios that verify no requirement, because a test that checks nothing
anyone asked for is a sign that a requirement is missing.
"""

from __future__ import annotations

import json
import re
import xml.etree.ElementTree as ET
from collections import Counter
from dataclasses import dataclass, field
from datetime import date
from pathlib import Path

import yaml

from verify.scenario import ScenarioError

ID_PATTERN = re.compile(r"^[A-Z]{3}-[A-Z]{3}-\d{2}$")
PRIORITIES = ("must", "should")
REQUIRED_KEYS = {"id", "title", "text", "priority", "verified_by"}

PASS, FAIL, MISSING, SKIPPED = "pass", "FAIL", "missing", "skipped"
VERIFIED, FAILED, INCOMPLETE, NOT_COVERED = "VERIFIED", "FAILED", "INCOMPLETE", "NOT COVERED"


@dataclass
class SystemRequirement:
    id: str
    title: str
    text: str
    priority: str
    verified_by: list[str] = field(default_factory=list)


@dataclass
class Evidence:
    kind: str  # "scenario", "campaign" or "test"
    ref: str  # scenario or campaign file name, or pytest test id
    result: str  # pass, FAIL, missing or skipped
    note: str = ""


@dataclass
class TraceRow:
    requirement: SystemRequirement
    evidence: list[Evidence]

    @property
    def status(self) -> str:
        results = {e.result for e in self.evidence}
        if not self.evidence:
            return NOT_COVERED
        if FAIL in results:
            return FAILED
        if results != {PASS}:
            return INCOMPLETE
        return VERIFIED


def load_requirements(path: str | Path) -> list[SystemRequirement]:
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as err:
        raise ScenarioError(f"{path}: can't read requirements ({err})") from err
    if not isinstance(data, dict) or not isinstance(data.get("requirements"), list):
        raise ScenarioError(f"{path}: expected a 'requirements:' list")
    found, seen = [], set()
    for i, item in enumerate(data["requirements"], start=1):
        where = f"{path}, requirement {i}"
        if not isinstance(item, dict):
            raise ScenarioError(f"{where}: each requirement must be a mapping")
        missing = REQUIRED_KEYS - set(item)
        if missing:
            raise ScenarioError(f"{where}: missing {sorted(missing)}")
        req_id = str(item["id"])
        if not ID_PATTERN.match(req_id):
            raise ScenarioError(f"{where}: id {req_id!r} must look like 'FLT-SAF-01'")
        if req_id in seen:
            raise ScenarioError(f"{where}: duplicate id {req_id}")
        seen.add(req_id)
        if item["priority"] not in PRIORITIES:
            raise ScenarioError(f"{where}: priority must be one of {PRIORITIES}")
        refs = item["verified_by"] or []
        if not isinstance(refs, list):
            raise ScenarioError(
                f"{where}: verified_by must be a list, one evidence per line starting with '- '"
            )
        for ref in refs:
            if not isinstance(ref, str) or not ref.startswith(("scenario:", "campaign:", "test:")):
                raise ScenarioError(
                    f"{where}: evidence {ref!r} must start with 'scenario:', 'campaign:' or 'test:'"
                )
        found.append(SystemRequirement(req_id, str(item["title"]), str(item["text"]), item["priority"], refs))
    return found


def load_scenario_results(path: str | Path, prefix: str = "") -> dict[str, dict]:
    """Scenario (or campaign) results by file name without '.yaml', e.g. 'fleet_nominal'.

    Campaign results are loaded with prefix 'campaign:', so both can share one dict.
    """
    path = Path(path)
    if not path.exists():
        return {}
    return {prefix + Path(r["file"]).stem: r for r in json.loads(path.read_text())}


def load_test_results(path: str | Path) -> dict[str, str]:
    """Test outcomes from a JUnit XML file, by pytest id like 'tests/test_pid.py::test_reset'.

    Parametrised tests (test_x[case]) are folded into one result: FAIL if any case failed.
    """
    path = Path(path)
    if not path.exists():
        return {}
    outcomes: dict[str, str] = {}
    rank = {PASS: 0, SKIPPED: 1, FAIL: 2}
    for case in ET.parse(path).getroot().iter("testcase"):
        module = case.get("classname", "")
        name = case.get("name", "").split("[")[0]
        test_id = module.replace(".", "/") + ".py::" + name
        if case.find("failure") is not None or case.find("error") is not None:
            outcome = FAIL
        elif case.find("skipped") is not None:
            outcome = SKIPPED
        else:
            outcome = PASS
        if rank[outcome] >= rank.get(outcomes.get(test_id, PASS), 0):
            outcomes[test_id] = outcome
    return outcomes


def _evidence(ref: str, scenarios: dict[str, dict], tests: dict[str, str]) -> Evidence:
    kind, _, name = ref.partition(":")
    if kind in ("scenario", "campaign"):
        result = scenarios.get(name if kind == "scenario" else ref)
        if result is None:
            return Evidence(kind, name, MISSING, f"no result: check the file name, then run the {kind}s")
        note = f"expected {result['expect'].upper()}, got {result['verdict']}"
        return Evidence(kind, name, PASS if result["as_expected"] else FAIL, note)
    outcome = tests.get(name)
    if outcome is None:
        return Evidence(kind, name, MISSING, "no result: check the test name, then run pytest")
    return Evidence(kind, name, outcome)


def build_matrix(
    requirements: list[SystemRequirement], scenarios: dict[str, dict], tests: dict[str, str]
) -> list[TraceRow]:
    return [TraceRow(r, [_evidence(ref, scenarios, tests) for ref in r.verified_by]) for r in requirements]


def untraced_scenarios(rows: list[TraceRow], scenarios: dict[str, dict]) -> list[str]:
    linked = {e.ref if e.kind == "scenario" else f"campaign:{e.ref}" for row in rows for e in row.evidence}
    return sorted(set(scenarios) - linked)


def blocking(rows: list[TraceRow]) -> list[TraceRow]:
    """'must' requirements that are not verified: these fail the build."""
    return [r for r in rows if r.requirement.priority == "must" and r.status != VERIFIED]


def _link(e: Evidence) -> str:
    if e.kind in ("scenario", "campaign"):
        return f"[{e.ref}](../{e.kind}s/{e.ref}.yaml)"
    file, _, name = e.ref.partition("::")
    return f"[`{name}`](../{file})"


def traceability_markdown(rows: list[TraceRow], untraced: list[str]) -> str:
    counts = Counter(r.status for r in rows)
    n_scen = len({e.ref for r in rows for e in r.evidence if e.kind == "scenario"})
    n_camp = len({e.ref for r in rows for e in r.evidence if e.kind == "campaign"})
    n_test = len({e.ref for r in rows for e in r.evidence if e.kind == "test"})
    lines = [
        "# Requirements traceability matrix",
        "",
        f"_Generated on {date.today().isoformat()} by `python -m verify trace`, from "
        "[the requirements](../requirements/system_requirements.yaml), "
        "[the scenario results](../results/verification.md), "
        "[the Monte Carlo campaign results](../results/montecarlo.md) and the unit test results._",
        "",
        f"**{counts[VERIFIED]}/{len(rows)} requirements verified**, "
        f"by {n_scen} scenarios, {n_camp} Monte Carlo campaigns and {n_test} unit tests.",
        "",
        "A requirement is **VERIFIED** only when it has evidence and every piece of evidence passed. "
        "Negative scenarios and campaigns (expected to FAIL) count as passing evidence when they fail as expected: "
        "they show the check would catch the problem.",
        "",
        "| ID | Requirement | Priority | Scenarios | Campaigns | Tests | Status |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        req = r.requirement
        n_s = sum(e.kind == "scenario" for e in r.evidence)
        n_c = sum(e.kind == "campaign" for e in r.evidence)
        n_t = sum(e.kind == "test" for e in r.evidence)
        status = r.status if r.status == VERIFIED else f"**{r.status}**"
        lines.append(
            f"| [{req.id}](#{req.id.lower()}) | {req.title} | {req.priority} | {n_s} | {n_c} | {n_t} | {status} |"
        )
    if untraced:
        lines += ["", "**Scenarios or campaigns that verify no requirement:** " + ", ".join(untraced)]
    lines += ["", "## Evidence", ""]
    for r in rows:
        req = r.requirement
        lines += [f"### {req.id}", "", f"**{req.title}.** {req.text}", ""]
        if not r.evidence:
            lines += ["_No evidence yet._", ""]
            continue
        lines += ["| Evidence | Kind | Result |", "|---|---|---|"]
        for e in r.evidence:
            result = e.result if e.result == PASS else f"**{e.result}**"
            note = f" ({e.note})" if e.note else ""
            lines.append(f"| {_link(e)} | {e.kind} | {result}{note} |")
        lines.append("")
    return "\n".join(lines)
