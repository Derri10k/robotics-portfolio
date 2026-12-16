"""Command line:

    python -m verify run scenarios/                 run every scenario, write results/verification.md
    python -m verify run scenarios/arm_nominal.yaml run one scenario
    python -m verify list scenarios/                show the scenarios without running them

Exit code 0 if every scenario behaved as expected, 1 if not, so CI goes red on a failure.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from verify.runner import run_scenario, write_reports
from verify.scenario import ScenarioError, find_scenarios, load_scenario


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m verify", description="Scenario-based verification")
    sub = parser.add_subparsers(dest="command", required=True)
    run_cmd = sub.add_parser("run", help="run scenarios and check their requirements")
    run_cmd.add_argument("paths", nargs="+", help="scenario files or folders")
    run_cmd.add_argument("--report", default="results/verification.md")
    run_cmd.add_argument("--json", default="results/verification.json")
    list_cmd = sub.add_parser("list", help="list scenarios")
    list_cmd.add_argument("paths", nargs="+")
    args = parser.parse_args(argv)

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


if __name__ == "__main__":
    sys.exit(main())
