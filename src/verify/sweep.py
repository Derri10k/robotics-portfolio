"""Fault severity sweeps: how bad can a fault get before a requirement breaks?

A sweep takes one scenario, turns one fault parameter up step by step (more noise, a longer
delay, a heavier payload) and runs the scenario at each step. The first step where a
requirement fails is the BREAKING POINT; the step before it is the TOLERANCE LIMIT, the
worst fault the system is shown to survive.

    python -m verify sweep scenarios/arm_nominal.yaml --fault control_delay --param delay_ms \\
        --values 0,5,10,15,20
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

from verify.runner import ScenarioResult, run_scenario
from verify.scenario import Requirement, Scenario

USAGE_CAP = 2.0  # "far past the limit", for plotting


def usage(req: Requirement, worst: float) -> float:
    """How much of a requirement's allowance is used: 0 = none, 1 = exactly at the limit, >1 = broken."""
    if req.op in ("<", "<="):
        if req.value > 0:
            return min(USAGE_CAP, max(0.0, worst / req.value))
        return 0.0 if req.holds(worst) else USAGE_CAP
    if req.op in (">", ">="):
        if worst > 0:
            return min(USAGE_CAP, req.value / worst)
        return USAGE_CAP
    return 0.0 if req.holds(worst) else USAGE_CAP


@dataclass
class SweepPoint:
    value: float
    result: ScenarioResult

    @property
    def passed(self) -> bool:
        return self.result.verdict == "PASS"

    @property
    def usage(self) -> float:
        """The highest usage across the scenario's requirements."""
        return max(usage(c.requirement, c.worst) for c in self.result.checks)

    @property
    def broken(self) -> list[str]:
        return [str(c.requirement) for c in self.result.checks if not c.passed]


@dataclass
class SweepResult:
    scenario: Scenario
    fault: str
    param: str
    points: list[SweepPoint]

    @property
    def breaking_point(self) -> SweepPoint | None:
        return next((p for p in self.points if not p.passed), None)

    @property
    def tolerance_limit(self) -> float | None:
        """The last value that passed before the first failure (or the last value tried)."""
        last = None
        for p in self.points:
            if not p.passed:
                break
            last = p.value
        return last


def with_fault(scenario: Scenario, fault: str, param: str, value: float) -> Scenario:
    """A copy of the scenario with one fault parameter set (the fault is added if it's missing)."""
    s = copy.deepcopy(scenario)
    s.expect = "pass"
    for spec in s.faults:
        if spec["type"] == fault:
            spec[param] = value
            break
    else:
        s.faults.append({"type": fault, param: value})
    return s


def sweep(scenario: Scenario, fault: str, param: str, values: list[float]) -> SweepResult:
    points = [SweepPoint(v, run_scenario(with_fault(scenario, fault, param, v))) for v in values]
    return SweepResult(scenario, fault, param, points)


def sweep_table(result: SweepResult) -> str:
    lines = [
        f"| {result.param} | Verdict | Worst requirement usage | Broken |",
        "|---|---|---|---|",
    ]
    for p in result.points:
        verdict = "pass" if p.passed else "**FAIL**"
        lines.append(f"| {p.value:g} | {verdict} | {p.usage:.0%} | {', '.join(p.broken) or '-'} |")
    return "\n".join(lines)
