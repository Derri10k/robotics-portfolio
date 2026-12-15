"""Robot breakdowns, injected on purpose to test how the fleet copes.

A breakdown freezes a robot where it stands (a motor or drive fault) until a
technician repairs it. A broken robot also stops sending its heartbeat, the
"I'm alive" message every robot sends to the fleet manager once a second.
The manager's watchdog notices the missing heartbeats and starts recovery.

Breakdowns happen at random times. MTBF (mean time between failures) is the
average running time of one robot between two breakdowns.
"""

from __future__ import annotations

import random
from dataclasses import dataclass


@dataclass(frozen=True)
class Breakdown:
    tick: int  # when it happens
    robot_id: int
    repair_time: int  # seconds until a technician has fixed it


def generate_breakdowns(
    robots: int, ticks: int, mtbf: float, repair_time: int = 300, seed: int = 0
) -> list[Breakdown]:
    """Random breakdowns for every robot over a run, sorted by time."""
    rng = random.Random(seed)
    events = []
    for robot_id in range(robots):
        t = 0.0
        while True:
            t += rng.expovariate(1 / mtbf)
            if t >= ticks:
                break
            events.append(Breakdown(int(t), robot_id, repair_time))
            t += repair_time  # it can't break again while it's being repaired
    return sorted(events, key=lambda b: (b.tick, b.robot_id))
