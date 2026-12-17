"""Command line:

    python -m verify run scenarios/                 run every scenario, write results/verification.md
    python -m verify run scenarios/arm_nominal.yaml run one scenario
    python -m verify list scenarios/                show the scenarios without running them
    python -m verify trace                          write the requirements traceability matrix
    python -m verify faults                         list the faults that can be injected
    python -m verify campaign campaigns/            Monte Carlo campaigns, judged with confidence intervals
    python -m verify sweep FILE --fault F --param P --values 1,2,3   find a fault's breaking point

Exit code 0 if every scenario behaved as expected, 1 if not, so CI goes red on a failure.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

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
    args = parser.parse_args(argv)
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
