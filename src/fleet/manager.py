"""The fleet manager: takes orders in, hands them to robots, and tracks them to delivery.

Every tick it:
    1. moves newly arrived orders into the waiting queue
    2. moves each job along: robot reached the shelf -> pick (PICK_TIME),
       reached the drop-off -> hand over (DROP_TIME) -> job done, robot free
    3. asks the allocation strategy to pair waiting jobs with free robots,
       and sends a free robot to charge if its battery is too low for any waiting job
    4. advances the simulator by one tick
"""

from __future__ import annotations

import statistics
from dataclasses import dataclass, field

from fleet.allocation import ALLOCATORS
from fleet.jobs import DROP_TIME, PICK_TIME, Job, JobStatus
from fleet.robot import RobotState
from fleet.simulator import FleetSimulator


@dataclass
class FleetManager:
    sim: FleetSimulator
    orders: list[Job]  # every order of the run, sorted by arrival time
    strategy: str = "optimal"
    queue: list[Job] = field(default_factory=list)
    _next_order: int = 0
    _busy_until: dict[int, int] = field(default_factory=dict)  # robot id -> tick its pick/drop ends

    def __post_init__(self):
        if self.strategy not in ALLOCATORS:
            raise ValueError(f"strategy must be one of {list(ALLOCATORS)}")
        self.jobs = {job.job_id: job for job in self.orders}

    def step(self) -> None:
        now = self.sim.tick
        while self._next_order < len(self.orders) and self.orders[self._next_order].created <= now:
            self.queue.append(self.orders[self._next_order])
            self._next_order += 1

        for robot in self.sim.robots:
            if robot.job is None or robot.state != RobotState.IDLE:
                continue
            if now < self._busy_until.get(robot.robot_id, 0):
                continue  # still picking or handing over
            job = self.jobs[robot.job]
            if job.status == JobStatus.ASSIGNED and robot.cell == job.pick:
                if job.picked is None:
                    job.picked = now
                    self._busy_until[robot.robot_id] = now + PICK_TIME
                    self.sim._log(robot, f"picking job {job.job_id}")
                    continue
                job.status = JobStatus.CARRYING
                self.sim.send(robot, job.drop, check=False)
            elif job.status == JobStatus.CARRYING and robot.cell == job.drop:
                if job.done is None:
                    job.done = now + DROP_TIME
                    self._busy_until[robot.robot_id] = now + DROP_TIME
                    self.sim._log(robot, f"delivering job {job.job_id}")
                    continue
                job.status = JobStatus.DONE
                robot.job = None

        free = self.sim.idle_robots()
        for robot, job in ALLOCATORS[self.strategy](self.sim, self.queue, free):
            self.queue.remove(job)
            job.status = JobStatus.ASSIGNED
            job.robot_id = robot.robot_id
            job.assigned = now
            job.empty_moves = self.sim.distance(robot.cell, job.pick)
            robot.job = job.job_id
            self.sim.send(robot, job.pick, check=False)
            self.sim._log(robot, f"assigned job {job.job_id}")

        # A free robot whose battery is too low for every waiting job would otherwise
        # sit idle forever. Send it to charge now, so it's useful again soon.
        for robot in self.sim.idle_robots():
            if robot.job is None and self.queue:
                if not any(self.sim.can_accept_trip(robot, [j.pick, j.drop]) for j in self.queue):
                    self.sim.send_to_charger(robot)

        self.sim.step()

    def run(self, ticks: int) -> None:
        for _ in range(ticks):
            self.step()

    def report(self) -> dict[str, float]:
        """Key performance numbers for the run."""
        done = [j for j in self.orders if j.status == JobStatus.DONE]
        assigned = [j for j in self.orders if j.wait_time is not None]
        hours = self.sim.tick / 3600
        waits = sorted(j.wait_time for j in assigned)
        return {
            "orders": len([j for j in self.orders if j.created < self.sim.tick]),
            "delivered": len(done),
            "per_hour": len(done) / hours if hours else 0.0,
            "mean_wait": statistics.mean(waits) if waits else 0.0,
            "p95_wait": waits[int(0.95 * (len(waits) - 1))] if waits else 0.0,
            "mean_completion": statistics.mean(j.completion_time for j in done) if done else 0.0,
            "empty_moves_per_job": statistics.mean(j.empty_moves for j in assigned) if assigned else 0.0,
            "stranded": len(self.sim.stranded_robots()),
            "backlog": len(self.queue),
            "oldest_waiting": max((self.sim.tick - j.created for j in self.queue), default=0),
        }
