"""Command line:

    python -m verify run scenarios/                 run every scenario, write results/verification.md
    python -m verify run scenarios/arm_nominal.yaml run one scenario
    python -m verify list scenarios/                show the scenarios without running them
    python -m verify trace                          write the requirements traceability matrix
    python -m verify faults                         list the faults that can be injected
    python -m verify campaign campaigns/            Monte Carlo campaigns, judged with confidence intervals
    python -m verify baseline check                 has any metric got worse than the accepted baseline?
    python -m verify baseline update                accept the latest results as the new baseline
    python -m verify dashboard                      every result on one web page (results/dashboard/)
    python -m verify sweep FILE --fault F --param P --values 1,2,3   find a fault's breaking point

Exit code 0 if every scenario behaved as expected, 1 if not, so CI goes red on a failure.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from verify.baseline import (
    collect_metrics,
    compare,
    load_policy,
    read_baseline,
    regression_markdown,
    write_baseline,
)
from verify.dashboard import build_dashboard, junit_totals
from verify.faults import CATALOGUE, catalogue_markdown
from verify.montecarlo import find_campaigns, load_campaign, run_campaign, write_campaign_reports
from verify.runner import run_scenario, write_reports
from verify.scenario import ScenarioError, find_scenarios, load_scenario
from verify.sweep import sweep, sweep_table
from verify.trace import (
    blocking,
    build_matrix,
    load_requirements,
    load_scenario_results,
    load_test_results,
    traceability_markdown,
    untraced_scenarios,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m verify", description="Scenario-based verification")
    sub = parser.add_subparsers(dest="command", required=True)
    run_cmd = sub.add_parser("run", help="run scenarios and check their requirements")
    run_cmd.add_argument("paths", nargs="+", help="scenario files or folders")
    run_cmd.add_argument("--report", default="results/verification.md")
    run_cmd.add_argument("--json", default="results/verification.json")
    list_cmd = sub.add_parser("list", help="list scenarios")
    list_cmd.add_argument("paths", nargs="+")
    trace_cmd = sub.add_parser("trace", help="write the requirements traceability matrix")
    trace_cmd.add_argument("--requirements", default="requirements/system_requirements.yaml")
    trace_cmd.add_argument("--scenarios", default="results/verification.json")
    trace_cmd.add_argument("--campaigns", default="results/montecarlo.json")
    trace_cmd.add_argument("--tests", default="results/junit.xml")
    trace_cmd.add_argument("--out", default="docs/TRACEABILITY.md")
    faults_cmd = sub.add_parser("faults", help="list the faults that can be injected")
    faults_cmd.add_argument("--markdown", help="also write the catalogue to this Markdown file")
    sweep_cmd = sub.add_parser("sweep", help="turn up one fault step by step to find its breaking point")
    sweep_cmd.add_argument("scenario")
    sweep_cmd.add_argument("--fault", required=True, help="fault type, e.g. control_delay")
    sweep_cmd.add_argument("--param", required=True, help="the parameter to change, e.g. delay_ms")
    sweep_cmd.add_argument("--values", required=True, help="comma-separated values, mildest first")
    campaign_cmd = sub.add_parser("campaign", help="run Monte Carlo campaigns")
    campaign_cmd.add_argument("paths", nargs="+", help="campaign files or folders")
    campaign_cmd.add_argument("--report", default="results/montecarlo.md")
    campaign_cmd.add_argument("--json", default="results/montecarlo.json")
    campaign_cmd.add_argument(
        "--workers", type=int, default=None, help="parallel processes (default: all cores)"
    )
    base_cmd = sub.add_parser("baseline", help="compare results with the accepted baseline, or update it")
    base_cmd.add_argument("action", choices=["check", "update"])
    base_cmd.add_argument("--scenarios", default="results/verification.json")
    base_cmd.add_argument("--campaigns", default="results/montecarlo.json")
    base_cmd.add_argument("--baseline", default="baselines/metrics.json")
    base_cmd.add_argument("--policy", default="baselines/policy.yaml")
    base_cmd.add_argument("--report", default="results/regression.md")
    dash_cmd = sub.add_parser("dashboard", help="write the HTML verification dashboard")
    dash_cmd.add_argument("--requirements", default="requirements/system_requirements.yaml")
    dash_cmd.add_argument("--scenarios", default="results/verification.json")
    dash_cmd.add_argument("--campaigns", default="results/montecarlo.json")
    dash_cmd.add_argument("--tests", default="results/junit.xml")
    dash_cmd.add_argument("--baseline", default="baselines/metrics.json")
    dash_cmd.add_argument("--policy", default="baselines/policy.yaml")
    dash_cmd.add_argument("--out", default="results/dashboard/index.html")
    args = parser.parse_args(argv)
    if args.command == "dashboard":
        return dashboard(args)
    if args.command == "baseline":
        return run_baseline(args)
    if args.command == "campaign":
        return run_campaigns(args)
    if args.command == "trace":
        return trace(args)
    if args.command == "faults":
        return list_faults(args)
    if args.command == "sweep":
        return run_sweep(args)

    try:
        scenarios = [load_scenario(p) for p in find_scenarios(args.paths)]
    except ScenarioError as err:
        print(f"Scenario error: {err}", file=sys.stderr)
        return 2
    if not scenarios:
        print("No scenarios found.", file=sys.stderr)
        return 2

    if args.command == "list":
        for s in scenarios:
            print(f"{s.system:6} expect {s.expect:4}  {s.name}  ({s.path})")
        return 0

    results = []
    for s in scenarios:
        try:
            result = run_scenario(s)
        except ValueError as err:  # unknown metric or fault type: a mistake in the scenario file
            print(f"Scenario error: {err}", file=sys.stderr)
            return 2
        results.append(result)
        mark = "ok " if result.as_expected else "!! "
        print(
            f"{mark} {result.verdict:4} (expected {s.expect.upper():4})  {s.name}  [{result.seconds:.1f} s]"
        )
        for c in result.checks:
            if not c.passed:
                print(
                    f"       {'expected' if s.expect == 'fail' else 'BROKEN'}: {c.requirement} (worst: {c.worst:.3g})"
                )
    write_reports(results, Path(args.report), Path(args.json))
    bad = [r for r in results if not r.as_expected]
    print(f"\n{len(results) - len(bad)}/{len(results)} scenarios behaved as expected. Report: {args.report}")
    return 1 if bad else 0


def list_faults(args: argparse.Namespace) -> int:
    for cls in CATALOGUE.values():
        params = ", ".join(f"{k}={p.default}" for k, p in cls.PARAMS.items())
        print(f"{cls.SYSTEM:6} {cls.NAME:16} {cls.SUMMARY}\n{'':24}{params}")
    if args.markdown:
        Path(args.markdown).parent.mkdir(parents=True, exist_ok=True)
        Path(args.markdown).write_text(catalogue_markdown())
        print(f"\nWrote {args.markdown}")
    return 0


def run_sweep(args: argparse.Namespace) -> int:
    try:
        scenario = load_scenario(args.scenario)
        values = [float(v) for v in args.values.split(",")]
        result = sweep(scenario, args.fault, args.param, values)
    except (ScenarioError, ValueError) as err:
        print(f"Sweep error: {err}", file=sys.stderr)
        return 2
    print(sweep_table(result))
    limit, breaking = result.tolerance_limit, result.breaking_point
    if breaking is None:
        print(f"\nNo breaking point: every {args.param} value passed.")
    else:
        survived = "nothing passed" if limit is None else f"{args.param} = {limit:g}"
        broken = ", ".join(breaking.broken)
        print(f"\nTolerance limit: {survived}. Breaks at {breaking.value:g}: {broken}")
    return 0


def run_campaigns(args: argparse.Namespace) -> int:
    try:
        campaigns = [load_campaign(p) for p in find_campaigns(args.paths)]
    except ScenarioError as err:
        print(f"Campaign error: {err}", file=sys.stderr)
        return 2
    if not campaigns:
        print("No campaigns found.", file=sys.stderr)
        return 2
    results = []
    for c in campaigns:
        try:
            result = run_campaign(c, args.workers)
        except ValueError as err:
            print(f"Campaign error: {err}", file=sys.stderr)
            return 2
        results.append(result)
        k, n = sum(result.successes), len(result.successes)
        mark = "ok " if result.as_expected else "!! "
        print(
            f"{mark} {result.verdict:4} (expected {c.expect.upper():4})  {c.name}  [{k}/{n} runs succeeded]"
        )
        for t in result.targets:
            if not t.passed:
                label = "expected" if c.expect == "fail" else "BROKEN"
                print(
                    f"       {label}: {t.target} (estimate {t.estimate:.3g}, interval {t.low:.3g} to {t.high:.3g})"
                )
    write_campaign_reports(results, Path(args.report), Path(args.json))
    bad = [r for r in results if not r.as_expected]
    print(f"\n{len(results) - len(bad)}/{len(results)} campaigns behaved as expected. Report: {args.report}")
    return 1 if bad else 0


def run_baseline(args: argparse.Namespace) -> int:
    current = collect_metrics(Path(args.scenarios), Path(args.campaigns))
    if not current:
        print("No results yet. Run the scenarios and campaigns first.", file=sys.stderr)
        return 2
    baseline_path = Path(args.baseline)
    if args.action == "update":
        write_baseline(current, baseline_path)
        print(f"Baseline updated: {len(current)} metrics written to {baseline_path}. Commit it.")
        return 0
    if not baseline_path.exists():
        print(
            f"No baseline at {baseline_path}. Create one with: python -m verify baseline update",
            file=sys.stderr,
        )
        return 2
    try:
        default, rules = load_policy(Path(args.policy))
    except (OSError, ValueError, KeyError) as err:
        print(f"Policy error: {err}", file=sys.stderr)
        return 2
    changes = compare(current, read_baseline(baseline_path), default, rules)
    report = Path(args.report)
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(regression_markdown(changes))
    for c in changes:
        if c.status not in ("ok",):
            print(f"{c.status:11} {c.key}: {c.old} -> {c.new} {c.percent}")
    worse = sum(c.status == "REGRESSION" for c in changes)
    print(f"\n{len(changes)} metrics compared, {worse} got worse. Report: {report}")
    return 1 if worse else 0


def dashboard(args: argparse.Namespace) -> int:
    try:
        requirements = load_requirements(args.requirements)
    except ScenarioError as err:
        print(f"Requirements error: {err}", file=sys.stderr)
        return 2
    scenario_path, campaign_path = Path(args.scenarios), Path(args.campaigns)
    scenarios = json.loads(scenario_path.read_text()) if scenario_path.exists() else []
    campaigns = json.loads(campaign_path.read_text()) if campaign_path.exists() else []
    if not scenarios and not campaigns:
        print("No results yet. Run the scenarios and campaigns first.", file=sys.stderr)
        return 2
    by_name = load_scenario_results(scenario_path)
    by_name.update(load_scenario_results(campaign_path, prefix="campaign:"))
    tests = load_test_results(args.tests)
    rows = build_matrix(requirements, by_name, tests)
    changes = None
    if Path(args.baseline).exists():
        default, rules = load_policy(Path(args.policy))
        current = collect_metrics(scenario_path, campaign_path)
        changes = compare(current, read_baseline(Path(args.baseline)), default, rules)
    images = [
        (Path("results/fault_tolerance.png"), "How much of each requirement is used as a fault gets worse")
    ]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    totals = junit_totals(Path(args.tests))
    out.write_text(build_dashboard(rows, scenarios, campaigns, totals, changes, images))
    print(f"Dashboard written to {out}. Open it in a web browser.")
    return 0


def trace(args: argparse.Namespace) -> int:
    try:
        requirements = load_requirements(args.requirements)
    except ScenarioError as err:
        print(f"Requirements error: {err}", file=sys.stderr)
        return 2
    scenarios = load_scenario_results(args.scenarios)
    scenarios.update(load_scenario_results(args.campaigns, prefix="campaign:"))
    tests = load_test_results(args.tests)
    if not scenarios:
        print(f"Note: no scenario results at {args.scenarios}. Run: python -m verify run scenarios/")
    if not tests:
        print(f"Note: no test results at {args.tests}. Run: python -m pytest")
    rows = build_matrix(requirements, scenarios, tests)
    untraced = untraced_scenarios(rows, scenarios)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(traceability_markdown(rows, untraced))
    for row in rows:
        problems = [f"{e.ref} ({e.result})" for e in row.evidence if e.result != "pass"]
        detail = f"  <- {', '.join(problems)}" if problems else ""
        print(f"{row.status:11} {row.requirement.id}  {row.requirement.title}{detail}")
    for name in untraced:
        print(f"warning: {name} verifies no requirement")
    verified = sum(r.status == "VERIFIED" for r in rows)
    print(f"\n{verified}/{len(rows)} requirements verified. Matrix: {out}")
    return 1 if blocking(rows) else 0


if __name__ == "__main__":
    sys.exit(main())
