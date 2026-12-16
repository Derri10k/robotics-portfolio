"""Run scenarios, check their requirements, and write the verification report."""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from datetime import date
from pathlib import Path

from verify.adapters import ADAPTERS
from verify.scenario import Requirement, Scenario


@dataclass
class RequirementResult:
    requirement: Requirement
    worst: float  # the value closest to breaking it, across all seeds
    passed: bool  # held in every seed


@dataclass
class ScenarioResult:
    scenario: Scenario
    checks: list[RequirementResult]
    runs: list[dict[str, float]]
    seconds: float

    @property
    def verdict(self) -> str:
        """PASS if every requirement held in every run, FAIL otherwise."""
        return "PASS" if all(c.passed for c in self.checks) else "FAIL"

    @property
    def as_expected(self) -> bool:
        return self.verdict.lower() == self.scenario.expect


def run_scenario(scenario: Scenario) -> ScenarioResult:
    adapter = ADAPTERS[scenario.system]
    start = time.perf_counter()
    runs = [adapter(scenario.params, scenario.faults, seed) for seed in range(scenario.seeds)]
    checks = []
    for req in scenario.requirements:
        if req.metric not in runs[0]:
            raise ValueError(
                f"{scenario.path or scenario.name}: unknown metric '{req.metric}' for {scenario.system}; "
                f"available: {sorted(runs[0])}"
            )
        values = [run[req.metric] for run in runs]
        checks.append(RequirementResult(req, req.worst(values), all(req.holds(v) for v in values)))
    return ScenarioResult(scenario, checks, runs, time.perf_counter() - start)


def _fmt(value: float) -> str:
    return f"{value:.0f}" if value == int(value) else f"{value:.3g}"


def report_markdown(results: list[ScenarioResult]) -> str:
    ok = sum(r.as_expected for r in results)
    lines = [
        "# Verification report",
        "",
        f"_Generated on {date.today().isoformat()} by `python -m verify run`._",
        "",
        f"**{ok}/{len(results)} scenarios behaved as expected.** "
        "Negative tests (expected: FAIL) are situations that should break a requirement; "
        "they prove the checks catch real problems.",
        "",
        "| Scenario | System | Seeds | Expected | Verdict | OK | Time (s) |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in results:
        s = r.scenario
        lines.append(
            f"| {s.name} | {s.system} | {s.seeds} | {s.expect.upper()} | {r.verdict} "
            f"| {'yes' if r.as_expected else '**NO**'} | {r.seconds:.1f} |"
        )
    lines += ["", "## Requirement details", ""]
    for r in results:
        s = r.scenario
        faults = ", ".join(f["type"] for f in s.faults) or "none"
        lines += [f"### {s.name}", "", f"{s.description}" if s.description else "", f"Faults: {faults}.", ""]
        lines += ["| Requirement | Worst value | Result |", "|---|---|---|"]
        for c in r.checks:
            lines.append(f"| `{c.requirement}` | {_fmt(c.worst)} | {'pass' if c.passed else 'FAIL'} |")
        lines.append("")
    return "\n".join(lines)


def report_json(results: list[ScenarioResult]) -> str:
    return json.dumps(
        [
            {
                "name": r.scenario.name,
                "file": r.scenario.path,
                "system": r.scenario.system,
                "expect": r.scenario.expect,
                "verdict": r.verdict,
                "as_expected": r.as_expected,
                "requirements": [
                    {"requirement": str(c.requirement), "worst": c.worst, "passed": c.passed}
                    for c in r.checks
                ],
                "runs": r.runs,
            }
            for r in results
        ],
        indent=2,
    )


def write_reports(results: list[ScenarioResult], markdown: Path, json_path: Path) -> None:
    markdown.parent.mkdir(parents=True, exist_ok=True)
    markdown.write_text(report_markdown(results))
    json_path.write_text(report_json(results))
