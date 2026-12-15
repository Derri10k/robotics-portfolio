"""Task allocation: which free robot should take which waiting job?

Three strategies, from simple to optimal:

    first-free  the oldest job goes to the free robot with the lowest number.
                Ignores distance completely. The baseline.
    greedy      the oldest job goes to the nearest free robot, then the next
                oldest job to the nearest remaining robot, and so on.
    optimal     looks at all waiting jobs and free robots together and picks the
                pairing with the smallest total driving distance to the shelves
                (the Hungarian algorithm, via scipy).

A robot is only offered a job its battery policy allows: it must be able to
drive to the shelf, then to any drop-off (the manager picks whichever station
is free at the time), then to a charger.
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
from scipy.optimize import linear_sum_assignment

from fleet.jobs import Job
from fleet.robot import Robot
from fleet.simulator import FleetSimulator

Allocator = Callable[[FleetSimulator, list[Job], list[Robot]], list[tuple[Robot, Job]]]
NOT_ALLOWED = 10**6  # cost for a pairing the battery policy forbids


def allowed(sim: FleetSimulator, robot: Robot, job: Job) -> bool:
    return all(sim.can_accept_trip(robot, [job.pick, drop]) for drop in sim.warehouse.drop_offs)


def first_free(sim: FleetSimulator, jobs: list[Job], robots: list[Robot]) -> list[tuple[Robot, Job]]:
    pairs, free = [], sorted(robots, key=lambda r: r.robot_id)
    for job in sorted(jobs, key=lambda j: j.created):
        for robot in free:
            if allowed(sim, robot, job):
                pairs.append((robot, job))
                free.remove(robot)
                break
    return pairs


def greedy(sim: FleetSimulator, jobs: list[Job], robots: list[Robot]) -> list[tuple[Robot, Job]]:
    pairs, free = [], list(robots)
    for job in sorted(jobs, key=lambda j: j.created):
        options = [r for r in free if allowed(sim, r, job)]
        if options:
            robot = min(options, key=lambda r: (sim.distance(r.cell, job.pick), r.robot_id))
            pairs.append((robot, job))
            free.remove(robot)
    return pairs


def optimal(sim: FleetSimulator, jobs: list[Job], robots: list[Robot]) -> list[tuple[Robot, Job]]:
    if not jobs or not robots:
        return []
    cost = np.full((len(robots), len(jobs)), NOT_ALLOWED, dtype=float)
    for i, robot in enumerate(robots):
        for j, job in enumerate(jobs):
            if allowed(sim, robot, job):
                cost[i, j] = sim.distance(robot.cell, job.pick)
    rows, cols = linear_sum_assignment(cost)
    return [(robots[i], jobs[j]) for i, j in zip(rows, cols) if cost[i, j] < NOT_ALLOWED]


ALLOCATORS: dict[str, Allocator] = {"first-free": first_free, "greedy": greedy, "optimal": optimal}
