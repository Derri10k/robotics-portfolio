"""Scenario files and requirements.

A scenario file looks like this:

    name: Fleet keeps working when robots break down
    system: fleet                    # "fleet" or "arm"
    seeds: 3                         # run 3 times with different random seeds
    params:                          # how to set the system up (see adapters.py)
      robots: 6
      orders_per_hour: 250
    faults:                          # what goes wrong on purpose
      - type: breakdowns
        mtbf: 1800
    requirements:                    # what must be true in EVERY run
      - collisions <= 3
      - stranded == 0
    expect: pass                     # or "fail" for a negative test (see below)

A requirement is "metric operator number", with operators == != < <= > >=.

Negative tests: a scenario with `expect: fail` describes a situation that
SHOULD break a requirement (for example, no traffic control). It proves the
checks really catch problems instead of passing everything.
"""

from __future__ import annotations

import operator
import re
from dataclasses import dataclass, field
from pathlib import Path

import yaml

SYSTEMS = ("arm", "fleet")
OPERATORS = {
    "==": operator.eq,
    "!=": operator.ne,
    "<=": operator.le,
    ">=": operator.ge,
    "<": operator.lt,
    ">": operator.gt,
}
REQUIREMENT_PATTERN = re.compile(r"^\s*([a-z_][a-z0-9_]*)\s*(==|!=|<=|>=|<|>)\s*(-?\d+(?:\.\d+)?)\s*$")
ALLOWED_KEYS = {
    "name",
    "description",
    "system",
    "seeds",
    "params",
    "faults",
    "requirements",
    "expect",
    "tags",
}


class ScenarioError(ValueError):
    """A scenario file is malformed. The message says what to fix."""


@dataclass(frozen=True)
class Requirement:
    metric: str
    op: str
    value: float

    @classmethod
    def parse(cls, text: str) -> Requirement:
        match = REQUIREMENT_PATTERN.match(str(text))
        if not match:
            raise ScenarioError(f"can't read requirement {text!r}: write it like 'collisions == 0'")
        metric, op, value = match.groups()
        return cls(metric, op, float(value))

    def holds(self, actual: float) -> bool:
        return OPERATORS[self.op](actual, self.value)

    def worst(self, values: list[float]) -> float:
        """The value across runs that is closest to breaking (or most broken)."""
        if self.op in ("<", "<="):
            return max(values)
        if self.op in (">", ">="):
            return min(values)
        failing = [v for v in values if not self.holds(v)]
        return failing[0] if failing else values[0]

    def __str__(self) -> str:
        value = int(self.value) if self.value == int(self.value) else self.value
        return f"{self.metric} {self.op} {value}"


@dataclass
class Scenario:
    name: str
    system: str
    requirements: list[Requirement]
    params: dict = field(default_factory=dict)
    faults: list[dict] = field(default_factory=list)
    seeds: int = 1
    expect: str = "pass"
    description: str = ""
    tags: list[str] = field(default_factory=list)
    path: str = ""

    @classmethod
    def from_dict(cls, data: dict, path: str = "") -> Scenario:
        where = path or "scenario"
        if not isinstance(data, dict):
            raise ScenarioError(f"{where}: the file must be a YAML mapping (key: value lines)")
        unknown = set(data) - ALLOWED_KEYS
        if unknown:
            raise ScenarioError(f"{where}: unknown keys {sorted(unknown)}; allowed: {sorted(ALLOWED_KEYS)}")
        for key in ("name", "system", "requirements"):
            if key not in data:
                raise ScenarioError(f"{where}: missing '{key}'")
        if data["system"] not in SYSTEMS:
            raise ScenarioError(f"{where}: system must be one of {SYSTEMS}, not {data['system']!r}")
        expect = data.get("expect", "pass")
        if expect not in ("pass", "fail"):
            raise ScenarioError(f"{where}: expect must be 'pass' or 'fail'")
        requirements = data["requirements"]
        if not isinstance(requirements, list) or not requirements:
            raise ScenarioError(f"{where}: requirements must be a list, one per line starting with '- '")
        params = data.get("params") or {}
        if not isinstance(params, dict):
            raise ScenarioError(f"{where}: params must be 'name: value' lines")
        faults = data.get("faults") or []
        if not isinstance(faults, list) or not all(
            isinstance(f, dict) and isinstance(f.get("type"), str) for f in faults
        ):
            raise ScenarioError(f"{where}: faults must be a list, and every fault needs a 'type'")
        seeds = data.get("seeds", 1)
        if isinstance(seeds, bool) or not isinstance(seeds, int) or seeds < 1:
            raise ScenarioError(f"{where}: seeds must be a whole number, at least 1")
        tags = data.get("tags") or []
        if not isinstance(tags, list):
            raise ScenarioError(f"{where}: tags must be a list, like [arm, fault]")
        return cls(
            name=str(data["name"]),
            system=data["system"],
            requirements=[Requirement.parse(r) for r in requirements],
            params=dict(params),
            faults=list(faults),
            seeds=seeds,
            expect=expect,
            description=str(data.get("description", "")).strip(),
            tags=[str(t) for t in tags],
            path=path,
        )


def load_scenario(path: str | Path) -> Scenario:
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text())
    except yaml.YAMLError as err:
        raise ScenarioError(f"{path}: not valid YAML ({err})") from err
    return Scenario.from_dict(data, str(path))


def find_scenarios(paths: list[str | Path]) -> list[Path]:
    """Every .yaml file in the given files and folders, sorted."""
    found: list[Path] = []
    for p in map(Path, paths):
        if not p.exists():
            raise ScenarioError(f"{p}: no such file or folder")
        found.extend(sorted(p.glob("*.yaml")) if p.is_dir() else [p])
    return found
