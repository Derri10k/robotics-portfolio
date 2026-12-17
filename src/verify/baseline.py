"""Regression baselines: has anything got WORSE since the last accepted version?

A scenario passes if it meets its requirements. But a change can make the arm track 30% worse,
or the fleet deliver 5% fewer orders, and still pass. A baseline catches that kind of quiet
decline: it stores the numbers of the last accepted version, and every new run is compared
against them, metric by metric.

    baselines/metrics.json   the accepted numbers (committed, so every change shows in review)
    baselines/policy.yaml    for each metric: which way is better, and how much change is noise

    python -m verify baseline check    compare the latest results with the baseline (CI runs this)
    python -m verify baseline update   accept the latest results as the new baseline

The workflow: CI runs `check` on every push. If a metric got worse beyond its tolerance, the
build goes red and the report lists exactly which numbers moved. If the change was on purpose
(say, a safer but slower planner), run `update` and commit the new baseline. The diff of
metrics.json then shows reviewers exactly what was traded away.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import yaml

REGRESSION, IMPROVEMENT, UNCHANGED, CHANGED, NEW, REMOVED = (
    "REGRESSION", "improvement", "ok", "changed", "new", "removed",
)  # fmt: skip


def collect_metrics(scenario_json: Path, campaign_json: Path) -> dict[str, float]:
    """The numbers to track, from the latest scenario and campaign results.

    Only scenarios and campaigns that are expected to PASS are tracked. Negative tests are
    already judged by their verdict, and "worse" means nothing for a test that should fail.
    Scenario metrics are averaged over the scenario's seeds.
    """
    metrics: dict[str, float] = {}
    if scenario_json.exists():
        for result in json.loads(scenario_json.read_text()):
            if result["expect"] != "pass":
                continue
            stem = Path(result["file"]).stem
            for name in result["runs"][0]:
                values = [run[name] for run in result["runs"]]
                metrics[f"scenario/{stem}/{name}"] = round(sum(values) / len(values), 6)
    if campaign_json.exists():
        for result in json.loads(campaign_json.read_text()):
            if result["expect"] != "pass":
                continue
            stem = Path(result["file"]).stem
            for target in result["targets"]:
                head = target["target"].rsplit(" ", 2)[0]  # "success_rate" or "mean delivered_per_hour"
                metrics[f"campaign/{stem}/{head}"] = round(target["estimate"], 6)
    return metrics


@dataclass(frozen=True)
class Rule:
    better: str  # lower, higher or none
    tolerance: float
    slack: float


def load_policy(path: Path) -> tuple[Rule, dict[str, Rule]]:
    data = yaml.safe_load(path.read_text())

    def rule(entry: dict) -> Rule:
        if entry.get("better") not in ("lower", "higher", "none"):
            raise ValueError(f"{path}: 'better' must be lower, higher or none, not {entry.get('better')!r}")
        return Rule(entry["better"], float(entry.get("tolerance", 0)), float(entry.get("slack", 0)))

    return rule(data["default"]), {name: rule(entry) for name, entry in data.get("metrics", {}).items()}


def rule_for(key: str, default: Rule, rules: dict[str, Rule]) -> Rule:
    metric = key.rsplit("/", 1)[-1].split(" ")[
        -1
    ]  # "campaign/x/mean delivered_per_hour" -> delivered_per_hour
    return rules.get(metric, default)


@dataclass
class Change:
    key: str
    old: float | None
    new: float | None
    status: str

    @property
    def percent(self) -> str:
        if self.old in (None, 0) or self.new is None:
            return ""
        return f"{(self.new - self.old) / abs(self.old):+.1%}"


def compare(
    current: dict[str, float], baseline: dict[str, float], default: Rule, rules: dict[str, Rule]
) -> list[Change]:
    changes = []
    for key in sorted(set(current) | set(baseline)):
        old, new = baseline.get(key), current.get(key)
        if old is None:
            changes.append(Change(key, None, new, NEW))
            continue
        if new is None:
            changes.append(Change(key, old, None, REMOVED))
            continue
        rule = rule_for(key, default, rules)
        allowed = max(rule.tolerance * abs(old), rule.slack)
        worse = new - old if rule.better == "lower" else old - new  # > 0 means it got worse
        if rule.better == "none":
            status = CHANGED if abs(new - old) > allowed else UNCHANGED
        elif worse > allowed + 1e-9:
            status = REGRESSION
        elif -worse > allowed + 1e-9:
            status = IMPROVEMENT
        else:
            status = UNCHANGED
        changes.append(Change(key, old, new, status))
    return changes


def _fmt(value: float | None) -> str:
    if value is None:
        return "-"
    return f"{value:.0f}" if abs(value) >= 100 or value == int(value) else f"{value:.4g}"


def regression_markdown(changes: list[Change]) -> str:
    counts = {
        s: sum(c.status == s for c in changes)
        for s in (REGRESSION, IMPROVEMENT, CHANGED, NEW, REMOVED, UNCHANGED)
    }
    verdict = "**FAIL**: performance got worse" if counts[REGRESSION] else "**PASS**: nothing got worse"
    lines = [
        "# Regression check",
        "",
        "_Generated by `python -m verify baseline check`, comparing the latest results with "
        "[the accepted baseline](../baselines/metrics.json), using [the policy](../baselines/policy.yaml)._",
        "",
        f"{verdict}. {len(changes)} metrics compared: {counts[REGRESSION]} worse, "
        f"{counts[IMPROVEMENT]} better, {counts[UNCHANGED]} unchanged, {counts[CHANGED]} changed (not judged), "
        f"{counts[NEW]} new, {counts[REMOVED]} removed.",
        "",
    ]
    moved = [c for c in changes if c.status != UNCHANGED]
    if moved:
        lines += ["| Metric | Baseline | Now | Change | Result |", "|---|---|---|---|---|"]
        order = [REGRESSION, IMPROVEMENT, CHANGED, NEW, REMOVED]
        for c in sorted(moved, key=lambda c: (order.index(c.status), c.key)):
            status = f"**{c.status}**" if c.status == REGRESSION else c.status
            lines.append(f"| `{c.key}` | {_fmt(c.old)} | {_fmt(c.new)} | {c.percent} | {status} |")
        lines.append("")
    if counts[REGRESSION]:
        lines += [
            "If the change was intended, accept it with `python -m verify baseline update` and commit "
            "`baselines/metrics.json`, so the trade-off is visible in review.",
            "",
        ]
    elif counts[IMPROVEMENT] or counts[NEW] or counts[REMOVED]:
        lines += [
            "Things improved or changed. Run `python -m verify baseline update` to lock in the new "
            "numbers, so a later change can't quietly lose them.",
            "",
        ]
    return "\n".join(lines)


def write_baseline(metrics: dict[str, float], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "about": "Accepted verification metrics. Update with: python -m verify baseline update",
        "metrics": dict(sorted(metrics.items())),
    }
    path.write_text(json.dumps(payload, indent=2) + "\n")


def read_baseline(path: Path) -> dict[str, float]:
    return json.loads(path.read_text())["metrics"]
