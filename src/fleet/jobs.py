"""Warehouse orders ("jobs") and the stream they arrive in.

A job means: drive to a shelf's pick point, pick the item, carry it to a
drop-off station, and hand it over. Every job records when each stage
happened, so we can measure how long customers wait.
"""

from __future__ import annotations

import random
from dataclasses import dataclass
from enum import Enum

from fleet.warehouse import Cell, Warehouse

PICK_TIME = 10  # seconds a robot spends at the shelf picking the item
DROP_TIME = 5  # seconds to hand the item over at the drop-off


class JobStatus(Enum):
    WAITING = "waiting"  # in the queue, no robot yet
    ASSIGNED = "assigned"  # a robot is driving to the shelf
    CARRYING = "carrying"  # item picked, robot driving to the drop-off
    DONE = "done"


@dataclass
class Job:
    job_id: int
    pick: Cell
    drop: Cell | None  # drop-off station; the manager re-picks the nearest free one once the item is picked
    created: int  # tick the order arrived
    status: JobStatus = JobStatus.WAITING
    robot_id: int | None = None
    assigned: int | None = None
    picked: int | None = None
    done: int | None = None
    empty_moves: int = 0  # cells driven without a load to reach the shelf

    @property
    def wait_time(self) -> int | None:
        """Seconds from the order arriving until a robot was assigned."""
        return None if self.assigned is None else self.assigned - self.created

    @property
    def completion_time(self) -> int | None:
        """Seconds from the order arriving until it was delivered."""
        return None if self.done is None else self.done - self.created


def generate_orders(warehouse: Warehouse, per_hour: float, ticks: int, seed: int = 0) -> list[Job]:
    """Random orders arriving at random times (a Poisson process), at an average rate per hour.

    Each order picks from a random shelf and goes to a random drop-off station.
    """
    rng = random.Random(seed)
    picks = warehouse.pick_points()
    jobs: list[Job] = []
    t = 0.0
    while True:
        t += rng.expovariate(per_hour / 3600)  # random gap between orders, mean 3600/per_hour s
        if t >= ticks:
            return jobs
        jobs.append(Job(len(jobs), rng.choice(picks), rng.choice(warehouse.drop_offs), int(t)))
