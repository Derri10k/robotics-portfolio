"""Build docs/FLEET_REPORT.md: one technical report for the Fleet Management System.

It reads the result files in results/ (written by the fleet experiments), so
every number in the report is your latest real measurement.

    python experiments/build_fleet_report.py
"""

import re
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
OUT = ROOT / "docs" / "FLEET_REPORT.md"


def body(name: str) -> str:
    """A results file without its title, with image links fixed to work from docs/."""
    path = RESULTS / name
    if not path.exists():
        return f"_Not run yet: `results/{name}` is missing._\n"
    lines = path.read_text().splitlines()
    if lines and lines[0].startswith("# "):
        lines = lines[1:]
    text = "\n".join(lines).strip() + "\n"
    text = re.sub(r"\]\((?!http)([^)]+\.(?:png|csv|md))\)", r"](../results/\1)", text)
    return text.replace("## ", "#### ")


def find(name: str, pattern: str, default: str = "n/a") -> str:
    path = RESULTS / name
    if not path.exists():
        return default
    match = re.search(pattern, path.read_text())
    return match.group(1) if match else default


ARCHITECTURE = """```mermaid
flowchart LR
    O[Order stream] --> M[Fleet manager]
    M -->|allocation: first-free / greedy / optimal| S[Fleet simulator]
    S -->|heartbeats| W[Watchdog]
    W -->|silent robot| M
    S <--> T[Traffic control: reservation table + space-time A*]
    S --> B[Robots: battery, charging, breakdowns]
    P[Warehouse map + A* planner] --> S
    P --> T
```"""

MODEL = """| Aspect | Model |
|---|---|
| Floor | Grid of 1 m cells: shelves, aisles, 3 chargers, 2 (or 4) drop-off stations, 8 parking spots |
| Time | Ticks of 1 s; a robot drives 1 cell per tick (1 m/s) or waits |
| Battery | 0.5% per cell driven, 0.02% per second idle, +2% per second on a charger; one robot per charger |
| Orders | Random arrival times (Poisson process); random shelf, nearest free drop-off; 10 s to pick, 5 s to hand over |
| Battery policy | Energy-aware: accept a job only if the robot can reach the shelf, any drop-off and the farthest charger with a reserve left |
| Traffic | Space-time reservations: no two robots in one cell at once, no head-on swaps |
| Faults | Random breakdowns (MTBF), fixed repair time, 1 s heartbeats and a watchdog |"""

DISCUSSION = """**Where the time goes.** Driving empty to the shelf is pure waste, so allocation that minimises it
(the Hungarian algorithm) lifts throughput most when the fleet is busiest. Under light load every
strategy keeps up and the choice hardly matters.

**Safety has a price, and it is small.** Reservation-based traffic removes every collision in normal
operation for a few percent of throughput, because robots sometimes wait for each other.

**Failures need detection, not just planning.** A plan is only as good as the information behind it:
after a breakdown, other robots trust the broken robot's stale bookings. A heartbeat watchdog closes
most of that gap; the last second before detection is what onboard safety sensors are for.

**Bottlenecks move.** With 2 drop-off stations, adding robots stops helping early and eventually causes
gridlock. With 4 stations the same floor delivers far more. Capacity planning is about finding the
bottleneck first, then sizing the fleet."""

LIMITATIONS = """- A grid world with discrete 1 s steps: no acceleration, turning time or robot footprint.
- Prioritised planning is fast but not complete: in dense traffic it can fail to find plans that exist,
  and with too many robots per station it jams (see the sizing experiment). Conflict-based search (CBS)
  would be the next step.
- Orders are uniformly random; real demand is bursty and favours popular shelves.
- Optimal allocation minimises distance only, so far-away orders can wait a long time; an age bonus in
  the cost would fix that.
- An item on a broken robot waits for the repair; a real system might send another robot to swap the load.
- Results are averages over a handful of random seeds, so small differences are within noise."""

REPRODUCE = """```bash
python experiments/planner_benchmark.py
python experiments/battery_policy.py
python experiments/allocation.py
python experiments/traffic.py
python experiments/failures.py
python experiments/fleet_sizing.py
python experiments/cpp_benchmark.py         # needs the C++ core built (see the README)
python experiments/build_fleet_report.py   # this report
```"""


def main():
    astar = find("planner_benchmark.md", r"A\* searched (\d+)% fewer")
    battery = find("battery_policy.md", r"(\d+)% more work")
    allocation = find("allocation.md", r"delivered (\d+)% more orders")
    collisions = find("traffic.md", r"collide about (\d+) times")
    traffic_cost = find("traffic.md", r"cost of (\d+)% throughput")
    fault_before = find("failures.md", r"cause about (\d+) collisions")
    fault_after = find("failures.md", r"drops to ([\d.]+) an hour")
    stations = find("fleet_sizing.md", r"(\d+)% more\. Fixing")
    cpp = find("cpp_benchmark.md", r"run (\d+)x \(space-time")
    summary = [
        f"- **Path planning:** A* searched {astar}% fewer cells than Dijkstra for the same shortest paths.",
        f"- **Battery:** the energy-aware policy never stranded a robot and did {battery}% more work "
        "than the best safe naive setting.",
        f"- **Allocation:** optimal (Hungarian) assignment delivered {allocation}% more orders than "
        "first-free when overloaded.",
        f"- **Traffic:** without traffic control 8 robots collide about {collisions} times an hour; "
        f"with reservations, zero, for {traffic_cost}% of throughput.",
        f"- **Breakdowns:** watchdog-based recovery cut breakdown collisions from about {fault_before} "
        f"to {fault_after} an hour.",
        f"- **Sizing:** doubling the drop-off stations raised throughput by {stations}%; with 2 stations, "
        "too many robots cause gridlock.",
        f"- **C++ core:** the C++ port of the route planner runs {cpp}x faster with identical answers.",
    ]
    sections = [
        ("Path planning: A* vs Dijkstra", "planner_benchmark.md"),
        ("Battery policy", "battery_policy.md"),
        ("Task allocation", "allocation.md"),
        ("Traffic control", "traffic.md"),
        ("Breakdowns and recovery", "failures.md"),
        ("Fleet sizing and layout", "fleet_sizing.md"),
        ("C++ planner core", "cpp_benchmark.md"),
    ]
    parts = [
        "# Fleet Management System: Technical Report",
        "",
        f"_Generated on {date.today().isoformat()} by `experiments/build_fleet_report.py` from the files in `results/`._",
        "",
        "A simulated fleet of warehouse robots that takes orders, assigns them to robots, plans collision-free "
        "routes, manages batteries and charging, and recovers from breakdowns. Everything is built from first "
        "principles in Python and measured with repeatable experiments.",
        "",
        "## Summary",
        "",
        *summary,
        "",
        "## 1. System overview",
        "",
        ARCHITECTURE,
        "",
        "## 2. Simulation model",
        "",
        MODEL,
        "",
        "## 3. Results",
        "",
    ]
    for i, (title, name) in enumerate(sections, start=1):
        parts += [f"### 3.{i} {title}", "", body(name)]
    parts += [
        "## 4. Discussion",
        "",
        DISCUSSION,
        "",
        "## 5. Limitations",
        "",
        LIMITATIONS,
        "",
        "## 6. Reproduce",
        "",
        REPRODUCE,
        "",
    ]
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text("\n".join(parts))
    print(f"Saved {OUT}")


if __name__ == "__main__":
    main()
