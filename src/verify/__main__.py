"""Command line:

    python -m verify run scenarios/                 run every scenario, write results/verification.md
    python -m verify run scenarios/arm_nominal.yaml run one scenario
    python -m verify list scenarios/                show the scenarios without running them
    python -m verify trace                          write the requirements traceability matrix

Exit code 0 if every scenario behaved as expected, 1 if not, so CI goes red on a failure.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from verify.runner import run_scenario, write_reports
from verify.scenario import ScenarioError, find_scenarios, load_scenario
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
    trace_cmd.add_argument("--tests", default="results/junit.xml")
    trace_cmd.add_argument("--out", default="docs/TRACEABILITY.md")
    args = parser.parse_args(argv)
    if args.command == "trace":
        return trace(args)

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


def trace(args: argparse.Namespace) -> int:
    try:
        requirements = load_requirements(args.requirements)
    except ScenarioError as err:
        print(f"Requirements error: {err}", file=sys.stderr)
        return 2
    scenarios = load_scenario_results(args.scenarios)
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
        print(f"warning: scenario {name} verifies no requirement")
    verified = sum(r.status == "VERIFIED" for r in rows)
    print(f"\n{verified}/{len(rows)} requirements verified. Matrix: {out}")
    return 1 if blocking(rows) else 0


if __name__ == "__main__":
    sys.exit(main())
