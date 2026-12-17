"""Monte Carlo campaigns: run a system hundreds of times under random conditions, then judge it
with statistics instead of a single pass or fail.

A scenario says "in these exact conditions, these things must hold". A campaign says "across a
realistic SPREAD of conditions (random demand, random breakdowns, random payloads), the system
must succeed often enough, and we must be confident of it". A campaign file looks like this:

    name: Fleet through a working day
    system: fleet
    runs: 200                       # how many random runs
    confidence: 0.95                # how sure the verdict must be
    params: {robots: 6}             # fixed settings
    faults: [{type: breakdowns}]
    vary:                           # settings drawn at random for every run
      orders_per_hour: {uniform: [150, 300]}
      faults.breakdowns.mtbf: {uniform: [1800, 7200]}
    success:                        # what ONE run must achieve to count as a success
      - collisions == 0
      - stranded == 0
    targets:                        # what the campaign as a whole must show
      - success_rate >= 0.95        # (the cautious end of the confidence interval is used)
      - mean delivered_per_hour >= 200
      - p95 p95_wait_s <= 300

How a target is judged: from N random runs we can't know the true success rate, only a range it
very probably lies in (a confidence interval). A target passes only if the WHOLE range satisfies
it. "success_rate >= 0.95" with 0.95 confidence means: we are 95% sure the true rate is at least
95%. With no failures at all, that takes at least 59 runs (see runs_needed).
"""

from __future__ import annotations

import copy
import math
import os
import re
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml
from scipy import stats

from verify.adapters import ADAPTERS
from verify.scenario import SYSTEMS, Requirement, ScenarioError

DISTRIBUTIONS = ("uniform", "normal", "choice", "integers")
TARGET_PATTERN = re.compile(
    r"^\s*(success_rate|mean\s+[a-z_][a-z0-9_]*|p95\s+[a-z_][a-z0-9_]*)\s*(<=|>=)\s*(-?\d+(?:\.\d+)?)\s*$"
)
ALLOWED_KEYS = {
    "name", "description", "system", "runs", "confidence", "params", "faults", "vary", "success",
    "targets", "expect", "tags",
}  # fmt: skip


# --- statistics ----------------------------------------------------------------------------------


# A note on the intervals: every target is one-sided ("at least" or "at most"), so each end of an
# interval here is a one-sided bound at the given confidence. "95% sure the rate is at least
# 94%" uses the low end; "95% sure the mean is at most 1.2" uses the high end.


def proportion_interval(successes: int, runs: int, confidence: float) -> tuple[float, float]:
    """Clopper-Pearson ('exact') bounds for a success rate. Cautious on purpose."""
    alpha = 1 - confidence
    low = 0.0 if successes == 0 else stats.beta.ppf(alpha, successes, runs - successes + 1)
    high = 1.0 if successes == runs else stats.beta.ppf(1 - alpha, successes + 1, runs - successes)
    return float(low), float(high)


def mean_interval(values: list[float], confidence: float) -> tuple[float, float, float]:
    """Mean and its confidence bounds (Student's t)."""
    data = np.asarray(values, dtype=float)
    mean = float(data.mean())
    if len(data) < 2 or data.std() == 0:
        return mean, mean, mean
    half = stats.t.ppf(confidence, len(data) - 1) * data.std(ddof=1) / math.sqrt(len(data))
    return mean, mean - float(half), mean + float(half)


def quantile_interval(
    values: list[float], q: float, confidence: float, seed: int = 0
) -> tuple[float, float, float]:
    """A percentile (e.g. q=0.95) and its confidence bounds, by bootstrap resampling."""
    data = np.asarray(values, dtype=float)
    rng = np.random.default_rng(seed)
    boots = np.quantile(rng.choice(data, size=(2000, len(data)), replace=True), q, axis=1)
    alpha = 1 - confidence
    return (
        float(np.quantile(data, q)),
        float(np.quantile(boots, alpha)),
        float(np.quantile(boots, 1 - alpha)),
    )


def runs_needed(rate: float, confidence: float) -> int:
    """Fewest runs, all successful, that show a success rate of at least `rate` with this confidence.

    If the true rate were below `rate`, N successes in a row would happen with probability at most
    rate**N. Make that smaller than 1 - confidence: N >= ln(1 - confidence) / ln(rate).
    (For 95% at 95% confidence: 59 runs. The 'rule of three' is the same idea: 3/N.)
    """
    return math.ceil(math.log(1 - confidence) / math.log(rate))


# --- campaign files ------------------------------------------------------------------------------


@dataclass(frozen=True)
class Target:
    kind: str  # success_rate, mean or p95
    metric: str  # "" for success_rate
    op: str
    value: float

    @classmethod
    def parse(cls, text) -> Target:
        match = TARGET_PATTERN.match(str(text))
        if not match:
            raise ScenarioError(
                f"can't read target {text!r}: write 'success_rate >= 0.95', 'mean METRIC >= N' or 'p95 METRIC <= N'"
            )
        head, op, value = match.groups()
        kind, _, metric = head.partition(" ")
        return cls(kind, metric.strip(), op, float(value))

    def __str__(self) -> str:
        value = int(self.value) if self.value == int(self.value) else self.value
        head = self.kind if self.kind == "success_rate" else f"{self.kind} {self.metric}"
        return f"{head} {self.op} {value}"


@dataclass
class Campaign:
    name: str
    system: str
    success: list[Requirement]
    targets: list[Target]
    runs: int = 200
    confidence: float = 0.95
    params: dict = field(default_factory=dict)
    faults: list[dict] = field(default_factory=list)
    vary: dict = field(default_factory=dict)
    expect: str = "pass"
    description: str = ""
    path: str = ""

    @classmethod
    def from_dict(cls, data, path: str = "") -> Campaign:
        where = path or "campaign"
        if not isinstance(data, dict):
            raise ScenarioError(f"{where}: the file must be a YAML mapping")
        unknown = set(data) - ALLOWED_KEYS
        if unknown:
            raise ScenarioError(f"{where}: unknown keys {sorted(unknown)}; allowed: {sorted(ALLOWED_KEYS)}")
        for key in ("name", "system", "success", "targets"):
            if key not in data:
                raise ScenarioError(f"{where}: missing '{key}'")
        if data["system"] not in SYSTEMS:
            raise ScenarioError(f"{where}: system must be one of {SYSTEMS}")
        runs, confidence = data.get("runs", 200), data.get("confidence", 0.95)
        if isinstance(runs, bool) or not isinstance(runs, int) or runs < 2:
            raise ScenarioError(f"{where}: runs must be a whole number, at least 2")
        if not isinstance(confidence, (int, float)) or not 0.5 <= confidence < 1:
            raise ScenarioError(f"{where}: confidence must be between 0.5 and 1, like 0.95")
        for key in ("success", "targets"):
            if not isinstance(data[key], list) or not data[key]:
                raise ScenarioError(f"{where}: {key} must be a list, one per line starting with '- '")
        params, faults, vary = data.get("params") or {}, data.get("faults") or [], data.get("vary") or {}
        if not isinstance(params, dict) or not isinstance(vary, dict):
            raise ScenarioError(f"{where}: params and vary must be 'name: value' lines")
        if not isinstance(faults, list) or not all(
            isinstance(f, dict) and isinstance(f.get("type"), str) for f in faults
        ):
            raise ScenarioError(f"{where}: faults must be a list, and every fault needs a 'type'")
        for key, dist in vary.items():
            _check_distribution(where, key, dist, faults)
        expect = data.get("expect", "pass")
        if expect not in ("pass", "fail"):
            raise ScenarioError(f"{where}: expect must be 'pass' or 'fail'")
        return cls(
            name=str(data["name"]),
            system=data["system"],
            success=[Requirement.parse(r) for r in data["success"]],
            targets=[Target.parse(t) for t in data["targets"]],
            runs=runs,
            confidence=float(confidence),
            params=dict(params),
            faults=list(faults),
            vary=dict(vary),
            expect=expect,
            description=str(data.get("description", "")).strip(),
            path=path,
        )


def _check_distribution(where: str, key: str, dist, faults: list[dict]) -> None:
    if not isinstance(dist, dict) or len(dist) != 1 or next(iter(dist)) not in DISTRIBUTIONS:
        raise ScenarioError(
            f"{where}: vary.{key} must be one of {DISTRIBUTIONS}, like {{uniform: [150, 300]}}"
        )
    kind, args = next(iter(dist.items()))
    if not isinstance(args, list) or not args or (kind != "choice" and len(args) != 2):
        raise ScenarioError(f"{where}: vary.{key}: {kind} needs a list, like [low, high]")
    if kind != "choice" and not all(isinstance(a, (int, float)) for a in args):
        raise ScenarioError(f"{where}: vary.{key}: {kind} needs two numbers")
    if key.startswith("faults."):
        fault_type = key.split(".")[1]
        if fault_type not in {f["type"] for f in faults}:
            raise ScenarioError(f"{where}: vary.{key}: there is no '{fault_type}' fault in faults")


def load_campaign(path: str | Path) -> Campaign:
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as err:
        raise ScenarioError(f"{path}: can't read it ({err})") from err
    return Campaign.from_dict(data, str(path))


def find_campaigns(paths) -> list[Path]:
    found: list[Path] = []
    for p in map(Path, paths):
        if not p.exists():
            raise ScenarioError(f"{p}: no such file or folder")
        found.extend(sorted(p.glob("*.yaml")) if p.is_dir() else [p])
    return found


# --- running -------------------------------------------------------------------------------------


def draw(dist: dict, rng: np.random.Generator):
    kind, args = next(iter(dist.items()))
    if kind == "uniform":
        return float(rng.uniform(*args))
    if kind == "normal":
        return float(rng.normal(*args))
    if kind == "integers":
        return int(rng.integers(args[0], args[1] + 1))
    return args[int(rng.integers(len(args)))]


def sample_setup(campaign: Campaign, run: int) -> tuple[dict, list[dict]]:
    """The parameters and faults for one run: the fixed ones, with every 'vary' entry drawn at random.

    Keys: 'orders_per_hour' sets a parameter, 'goal.1' one item of a list parameter, and
    'faults.payload.scale' a fault parameter.
    """
    rng = np.random.default_rng([run, 12345])
    params, faults = copy.deepcopy(campaign.params), copy.deepcopy(campaign.faults)
    for key, dist in campaign.vary.items():
        value = draw(dist, rng)
        parts = key.split(".")
        if parts[0] == "faults":
            next(f for f in faults if f["type"] == parts[1])[parts[2]] = value
        elif len(parts) == 2:
            params.setdefault(parts[0], list(_DEFAULT_LISTS.get(parts[0], [])))[int(parts[1])] = value
        else:
            params[key] = value
    return params, faults


_DEFAULT_LISTS = {"start": [0.2, -1.1], "goal": [2.3, -1.4]}  # the arm adapter's defaults


def _one_run(job):
    system, params, faults, seed = job
    return ADAPTERS[system](params, faults, seed)


@dataclass
class TargetResult:
    target: Target
    estimate: float
    low: float
    high: float
    passed: bool


@dataclass
class CampaignResult:
    campaign: Campaign
    runs: list[dict]  # metrics of every run
    setups: list[dict]  # the parameters each run used
    successes: list[bool]
    targets: list[TargetResult]

    @property
    def verdict(self) -> str:
        return "PASS" if all(t.passed for t in self.targets) else "FAIL"

    @property
    def as_expected(self) -> bool:
        return self.verdict.lower() == self.campaign.expect

    @property
    def failure_reasons(self) -> dict[str, int]:
        """How many runs broke each success requirement."""
        counts = {}
        for req in self.campaign.success:
            counts[str(req)] = sum(not req.holds(run[req.metric]) for run in self.runs)
        return counts


def judge(target: Target, campaign: Campaign, runs: list[dict], successes: list[bool]) -> TargetResult:
    conf = campaign.confidence
    if target.kind == "success_rate":
        k, n = sum(successes), len(successes)
        estimate, (low, high) = k / n, proportion_interval(k, n, conf)
    else:
        if target.metric not in runs[0]:
            raise ValueError(
                f"{campaign.path}: unknown metric '{target.metric}'; available: {sorted(runs[0])}"
            )
        values = [r[target.metric] for r in runs]
        estimate, low, high = (
            mean_interval(values, conf) if target.kind == "mean" else quantile_interval(values, 0.95, conf)
        )
    cautious = low if target.op == ">=" else high  # the end of the range closest to failing
    passed = cautious >= target.value if target.op == ">=" else cautious <= target.value
    return TargetResult(target, estimate, low, high, passed)


def run_campaign(campaign: Campaign, workers: int | None = None) -> CampaignResult:
    setups = [sample_setup(campaign, i) for i in range(campaign.runs)]
    jobs = [(campaign.system, params, faults, 1000 + i) for i, (params, faults) in enumerate(setups)]
    workers = workers or os.cpu_count() or 1
    if workers > 1:
        with ProcessPoolExecutor(workers) as pool:
            runs = list(pool.map(_one_run, jobs, chunksize=max(1, len(jobs) // (workers * 4))))
    else:
        runs = [_one_run(job) for job in jobs]
    for req in campaign.success:
        if req.metric not in runs[0]:
            raise ValueError(f"{campaign.path}: unknown metric '{req.metric}'; available: {sorted(runs[0])}")
    successes = [all(req.holds(run[req.metric]) for req in campaign.success) for run in runs]
    targets = [judge(t, campaign, runs, successes) for t in campaign.targets]
    flat = [
        {**p, **{f"{f['type']}.{k}": v for f in fl for k, v in f.items() if k != "type"}} for p, fl in setups
    ]
    return CampaignResult(campaign, runs, flat, successes, targets)


# --- reports -------------------------------------------------------------------------------------


def _fmt(value: float) -> str:
    return f"{value:.0f}" if abs(value) >= 100 else f"{value:.3g}"


def campaign_markdown(results: list[CampaignResult]) -> str:
    from datetime import date

    ok = sum(r.as_expected for r in results)
    lines = [
        "# Monte Carlo verification campaigns",
        "",
        f"_Generated on {date.today().isoformat()} by `python -m verify campaign campaigns/`._",
        "",
        f"**{ok}/{len(results)} campaigns behaved as expected.**",
        "",
        "Each campaign runs the system many times under random conditions. A run **succeeds** if it "
        "meets every success requirement. Each **target** is then judged on its confidence interval: "
        "it passes only if its cautious bound meets it. So `success_rate >= 0.95` at 95% confidence "
        "means that the lower 95% confidence bound on the success rate is at least 0.95. Negative campaigns "
        "(expected: FAIL) show that the statistics can tell a weak design from a good one.",
        "",
        "| Campaign | Runs | Successes | Success rate (95% bounds) | Expected | Verdict | OK |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in results:
        k, n = sum(r.successes), len(r.successes)
        low, high = proportion_interval(k, n, r.campaign.confidence)
        lines.append(
            f"| {r.campaign.name} | {n} | {k} | {k / n:.1%} ({low:.1%} to {high:.1%}) | "
            f"{r.campaign.expect.upper()} | {r.verdict} | {'yes' if r.as_expected else '**NO**'} |"
        )
    lines += ["", "![Campaign results](montecarlo.png)", "", "## Details", ""]
    for r in results:
        c = r.campaign
        lines += [f"### {c.name}", "", c.description, ""]
        varied = (
            ", ".join(f"`{k}` {next(iter(d))} {next(iter(d.values()))}" for k, d in c.vary.items())
            or "nothing"
        )
        lines += [
            f"Runs: {c.runs}. Confidence: {c.confidence:.0%}. Drawn at random for each run: {varied}.",
            "",
        ]
        lines += ["| Target | Estimate | 95% bounds | Result |", "|---|---|---|---|"]
        for t in r.targets:
            if t.target.kind == "success_rate":
                est, ci = f"{t.estimate:.1%}", f"{t.low:.1%} to {t.high:.1%}"
            else:
                est, ci = _fmt(t.estimate), f"{_fmt(t.low)} to {_fmt(t.high)}"
            lines.append(f"| `{t.target}` | {est} | {ci} | {'pass' if t.passed else '**FAIL**'} |")
        failures = {k: v for k, v in r.failure_reasons.items() if v}
        if failures:
            lines += [
                "",
                "Runs that failed, by requirement: "
                + ", ".join(f"`{k}`: {v}" for k, v in failures.items())
                + ".",
            ]
        lines.append("")
    lines += [
        "## How many runs are enough?",
        "",
        "If every run succeeds, showing a success rate of at least R with confidence C takes "
        "ln(1 - C) / ln(R) runs:",
        "",
        "| Success rate to show | 90% confidence | 95% confidence | 99% confidence |",
        "|---|---|---|---|",
    ]
    for rate in (0.9, 0.95, 0.99, 0.999):
        lines.append(
            f"| {rate:.1%} | " + " | ".join(str(runs_needed(rate, c)) for c in (0.9, 0.95, 0.99)) + " |"
        )
    lines += ["", "Every failure along the way raises the number, so campaigns here use 100 to 200 runs.", ""]
    return "\n".join(lines)


def campaign_json(results: list[CampaignResult]) -> str:
    import json

    return json.dumps(
        [
            {
                "name": r.campaign.name,
                "file": r.campaign.path,
                "system": r.campaign.system,
                "expect": r.campaign.expect,
                "verdict": r.verdict,
                "as_expected": r.as_expected,
                "successes": sum(r.successes),
                "runs": len(r.successes),
                "targets": [
                    {
                        "target": str(t.target),
                        "estimate": t.estimate,
                        "low": t.low,
                        "high": t.high,
                        "passed": t.passed,
                    }
                    for t in r.targets
                ],
                "failure_reasons": r.failure_reasons,
            }
            for r in results
        ],
        indent=2,
    )


def campaign_plot(results: list[CampaignResult], path: Path) -> None:
    """For each campaign, a histogram of its first metric target, with the target and its interval."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(results), figsize=(4.2 * len(results), 3.6), squeeze=False)
    for ax, r in zip(axes[0], results):
        target = next((t for t in r.targets if t.target.kind != "success_rate"), None)
        k, n = sum(r.successes), len(r.successes)
        low, high = proportion_interval(k, n, r.campaign.confidence)
        title = f"{r.campaign.name}\nsuccess {k / n:.0%} (95% bounds {low:.0%} to {high:.0%})"
        ax.set_title(title, fontsize=8.5)
        if target is None:
            continue
        values = [run[target.target.metric] for run in r.runs]
        colour = "#2a9d8f" if r.verdict == "PASS" else "#e63946"
        ax.hist(values, bins=25, color=colour, alpha=0.75)
        ax.axvline(
            target.target.value,
            color="black",
            linestyle="--",
            linewidth=1,
            label=f"target {target.target.value:g}",
        )
        ax.axvspan(
            target.low, target.high, color="#f4a261", alpha=0.35, label=f"{target.target.kind}: 95% bounds"
        )
        ax.set_xlabel(target.target.metric, fontsize=8)
        ax.legend(fontsize=7)
    axes[0][0].set_ylabel("Runs")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def write_campaign_reports(results: list[CampaignResult], markdown: Path, json_path: Path) -> None:
    markdown.parent.mkdir(parents=True, exist_ok=True)
    markdown.write_text(campaign_markdown(results))
    json_path.write_text(campaign_json(results))
    campaign_plot(results, markdown.with_suffix(".png"))
