"""The fleet manager: takes orders in, hands them to robots, and tracks them to delivery.

Every tick it:
    1. moves newly arrived orders into the waiting queue
    2. moves each job along: robot reached the shelf -> pick (PICK_TIME),
       reached the drop-off -> hand over (DROP_TIME) -> job done, robot free
    3. asks the allocation strategy to pair waiting jobs with free robots,
       and sends a free robot to charge if its battery is too low for any waiting job
    4. sends robots with nothing to do to a parking spot, so they don't block
       chargers, drop-offs or shelves
    5. advances the simulator by one tick
"""

from __future__ import annotations

import statistics
from dataclasses import dataclass, field

from fleet.allocation import ALLOCATORS, allowed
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
        self.warehouse_parking = set(self.sim.warehouse.parking)

    def step(self) -> None:
        now = self.sim.tick
        while self._next_order < len(self.orders) and self.orders[self._next_order].created <= now:
            self.queue.append(self.orders[self._next_order])
            self._next_order += 1

        waiting_to_deliver = []
        for robot in self.sim.robots:
            if robot.job is None or robot.state != RobotState.IDLE:
                continue
            if now < self._busy_until.get(robot.robot_id, 0):
                continue  # still picking or handing over
            job = self.jobs[robot.job]
            target = job.pick if job.status == JobStatus.ASSIGNED else job.drop
            if target is None:
                waiting_to_deliver.append((robot, job))
            elif robot.cell != target:
                # No collision-free route was free earlier (or it was blocked): try again.
                self.sim.send(robot, target, check=False)
            elif job.status == JobStatus.ASSIGNED:
                if job.picked is None:
                    job.picked = now
                    self._busy_until[robot.robot_id] = now + PICK_TIME
                    self.sim._log(robot, f"picking job {job.job_id}")
                    continue
                job.status = JobStatus.CARRYING
                job.drop = None
                waiting_to_deliver.append((robot, job))
            else:
                if job.done is None:
                    job.done = now + DROP_TIME
                    self._busy_until[robot.robot_id] = now + DROP_TIME
                    self.sim._log(robot, f"delivering job {job.job_id}")
                    continue
                job.status = JobStatus.DONE
                robot.job = None

        # Drop-off stations are served first come, first served.
        for robot, job in sorted(waiting_to_deliver, key=lambda pair: pair[1].picked):
            self._choose_drop_off(robot, job)

        # Skip orders whose shelf already has a robot at it or on its way: they wait their turn.
        claimed = self.sim.claimed_cells()
        ready = [j for j in self.queue if j.pick not in claimed]
        free = self.sim.idle_robots()
        for robot, job in ALLOCATORS[self.strategy](self.sim, ready, free):
            self.queue.remove(job)
            job.status = JobStatus.ASSIGNED
            job.robot_id = robot.robot_id
            job.assigned = now
            job.empty_moves = self.sim.distance(robot.cell, job.pick)
            robot.job = job.job_id
            robot.homing = False
            if not self.sim.send(robot, job.pick, check=False):
                robot.assign_route([robot.cell])  # stop here; the route is retried next tick
            self.sim._log(robot, f"assigned job {job.job_id}")

        # A free robot whose battery is too low for every waiting job would otherwise
        # sit idle forever. Send it to charge now, so it's useful again soon.
        for robot in self.sim.idle_robots():
            if robot.job is None and self.queue:
                if not any(allowed(self.sim, robot, j) for j in self.queue):
                    self.sim.send_to_charger(robot)

        self._send_idle_robots_to_parking()

        self.sim.step()

    def _choose_drop_off(self, robot, job: Job) -> None:
        """Deliver to the nearest drop-off station that no other robot is using or heading to."""
        claimed = self.sim.claimed_cells(ignore=robot)
        free = [d for d in self.sim.warehouse.drop_offs if d not in claimed]
        if not free:
            return  # all stations busy: wait here and try again next tick
        drop = min(free, key=lambda d: self.sim.distance(robot.cell, d))
        if self.sim.send(robot, drop, check=False):
            job.drop = drop

    def _send_idle_robots_to_parking(self) -> None:
        """Idle robots leave chargers, drop-offs and shelf fronts free by parking out of the way."""
        spots = self.warehouse_parking
        taken = set()
        for r in self.sim.robots:
            taken.add(r.route[-1] if r.route else r.cell)
        for robot in self.sim.robots:
            if robot.state != RobotState.IDLE or robot.job is not None or robot.going_to_charge:
                continue
            if self.sim.needs_charge(robot) and self.sim.send_to_charger(robot):
                continue  # low battery and a charger is free: go straight there
            if robot.cell in spots:
                continue  # (a robot waiting for a free charger waits here too, not on a station)
            options = [s for s in spots if s not in taken]
            if not options:
                return
            spot = min(options, key=lambda s: self.sim.distance(robot.cell, s))
            if self.sim.send(robot, spot, check=False, homing=True):
                taken.add(spot)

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
            "collisions": self.sim.conflicts,
        }
