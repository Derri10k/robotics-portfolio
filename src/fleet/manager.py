"""The fleet manager: takes orders in, hands them to robots, and tracks them to delivery.

Every tick it:
    1. moves newly arrived orders into the waiting queue
    2. moves each job along: robot reached the shelf -> pick (PICK_TIME),
       reached the drop-off -> hand over (DROP_TIME) -> job done, robot free
    3. asks the allocation strategy to pair waiting jobs with free robots,
       and sends a free robot to charge if its battery is too low for any waiting job
    4. sends robots with nothing to do to a parking spot, so they don't block
       chargers, drop-offs or shelves
    0. (with recovery on) checks the heartbeat watchdog. For each robot that has
       gone silent: freeze its bookings where it actually is, hand its job to
       another robot if the item wasn't picked yet, and re-plan every robot
       whose booked route runs through the broken robot's cell
    5. advances the simulator by one tick
"""

from __future__ import annotations

import statistics
from dataclasses import dataclass, field

from fleet.allocation import ALLOCATORS, allowed
from fleet.jobs import DROP_TIME, PICK_TIME, Job, JobStatus
from fleet.robot import RobotState, energy_for
from fleet.simulator import SAFETY_MARGIN, FleetSimulator


@dataclass
class FleetManager:
    sim: FleetSimulator
    orders: list[Job]  # every order of the run, sorted by arrival time
    strategy: str = "optimal"
    recovery: bool = True  # react to breakdowns reported by the watchdog
    queue: list[Job] = field(default_factory=list)
    _next_order: int = 0
    _busy_until: dict[int, int] = field(default_factory=dict)  # robot id -> tick its pick/drop ends

    def __post_init__(self):
        if self.strategy not in ALLOCATORS:
            raise ValueError(f"strategy must be one of {list(ALLOCATORS)}")
        self.jobs = {job.job_id: job for job in self.orders}
        self.warehouse_parking = set(self.sim.warehouse.parking)
        self.reassigned = 0
        self.robot_seconds = {"working": 0, "charging": 0, "free": 0, "broken": 0}
        self.detection_delays: list[int] = []

    def step(self) -> None:
        now = self.sim.tick
        if self.recovery:
            for robot in self.sim.watchdog():
                self._recover(robot)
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
                if job.status == JobStatus.ASSIGNED and self.sim.needs_charge(robot):
                    # Stuck for so long waiting for a route that the battery ran low (found by
                    # property-based testing): give the order back and go and charge.
                    self._hand_back(robot, job, "battery low before reaching the shelf")
                    self.sim.send_to_charger(robot)
                    continue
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
            if robot.state == RobotState.MOVING:
                # On its way to park: take the job only if it can drive to the shelf right now.
                # (It used to take the job, fail to plan, and stop dead off its booked route,
                # so another robot drove into it: found by property-based testing.)
                if not self.sim.send(robot, job.pick, check=False):
                    continue  # keep parking; the job stays in the queue
            elif not self.sim.send(robot, job.pick, check=False):
                robot.assign_route([robot.cell])  # stay here; the route is retried next tick
            self.queue.remove(job)
            job.status = JobStatus.ASSIGNED
            job.robot_id = robot.robot_id
            job.assigned = now
            job.empty_moves = self.sim.distance(robot.cell, job.pick)
            robot.job = job.job_id
            robot.homing = False
            self.sim._log(robot, f"assigned job {job.job_id}")

        # A free robot whose battery is too low for every waiting job would otherwise
        # sit idle forever. Send it to charge now, so it's useful again soon.
        for robot in self.sim.idle_robots():
            if robot.job is None and self.queue:
                if not any(allowed(self.sim, robot, j) for j in self.queue):
                    self.sim.send_to_charger(robot)

        self._send_idle_robots_to_parking()
        self._count_robot_time()

        self.sim.step()

    def add_order(self, pick, drop) -> Job:
        """Add a new order that arrives now (for live use, e.g. from ROS 2)."""
        job = Job(len(self.orders), pick, drop, created=self.sim.tick)
        self.orders.append(job)
        self.jobs[job.job_id] = job
        return job

    def _recover(self, broken) -> None:
        """Respond to a robot the watchdog reported as silent."""
        now = self.sim.tick
        if broken.state != RobotState.BROKEN:
            return
        self.detection_delays.append(now - self.sim.broken_since[broken.robot_id])
        self.sim._log(
            broken, f"watchdog: no heartbeat for {self.sim.heartbeat_timeout}+ s, starting recovery"
        )

        # 1. Its old bookings say it's still driving. Replace them: it's parked where it stopped.
        if self.sim.traffic == "reserve":
            self.sim.reservations.reserve(broken.robot_id, [broken.cell], now)
        broken.route = []

        # 2. If it hadn't picked its item yet, give the order to another robot.
        if broken.job is not None:
            job = self.jobs[broken.job]
            if job.status == JobStatus.ASSIGNED and job.picked is None:
                self._hand_back(broken, job, "robot broken")

        # 3. Anyone planning to drive through its cell must find another way.
        for robot in self.sim.robots:
            if robot is broken or robot.state != RobotState.MOVING or broken.cell not in robot.route:
                continue
            goal, to_charger, homing = robot.route[-1], robot.going_to_charge, robot.homing
            path = self.sim.plan(robot, goal)
            if path is None:
                path = [robot.cell]  # stop for now; it re-plans on a later tick
                if self.sim.traffic == "reserve":
                    self.sim.reservations.reserve(robot.robot_id, path, now)
            robot.assign_route(path, to_charger=to_charger and len(path) > 1, homing=homing)
            self.sim._log(robot, f"re-planned around broken robot {broken.robot_id}")

    def _hand_back(self, robot, job: Job, reason: str) -> None:
        """Give an order the robot hasn't picked yet back to the queue, for another robot."""
        job.status = JobStatus.WAITING
        job.robot_id = None
        job.assigned = None
        robot.job = None
        self.queue.insert(0, job)  # front of the queue: it has waited long enough
        self.reassigned += 1
        self.sim._log(robot, f"job {job.job_id} handed back to the queue ({reason})")

    def _count_robot_time(self) -> None:
        """Tally what every robot spends each second on, for utilisation numbers."""
        for robot in self.sim.robots:
            if robot.state in (RobotState.BROKEN, RobotState.STRANDED):
                self.robot_seconds["broken"] += 1
            elif robot.job is not None:
                self.robot_seconds["working"] += 1
            elif robot.state == RobotState.CHARGING or robot.going_to_charge:
                self.robot_seconds["charging"] += 1
            else:
                self.robot_seconds["free"] += 1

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
            low = self.sim.needs_charge(robot)
            if low and self.sim.send_to_charger(robot):
                continue  # low battery and a charger is free: go straight there
            if robot.cell in spots:
                continue  # (a robot waiting for a free charger waits here too, not on a station)
            options = [s for s in spots if s not in taken]
            if not options:
                return
            spot = min(options, key=lambda s: self.sim.distance(robot.cell, s))
            if low and not self._can_afford_parking(robot, spot):
                continue  # wait here for a charger instead (see _can_afford_parking)
            if self.sim.send(robot, spot, check=False, homing=True):
                taken.add(spot)

    def _can_afford_parking(self, robot, spot) -> bool:
        """Can a low robot drive to this parking spot and then on to a charger?

        Found by property-based testing: when every charger was busy, a low robot was sent
        to the nearest free parking spot, which could be across the warehouse. It used up its
        last charge on the way and stranded. Now it waits where it is until a charger is
        free (chargers free up within seconds), unless it can afford the drive.
        """
        to_spot = self.sim.distance(robot.cell, spot)
        then_charge = self.sim.distance(spot, self.sim.nearest_charger(spot))
        return robot.battery - energy_for(to_spot + then_charge) >= SAFETY_MARGIN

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
            "utilisation": self.robot_seconds["working"] / max(1, sum(self.robot_seconds.values())),
            "breakdowns": sum(1 for e in self.sim.events if e.text.startswith("BREAKDOWN")),
            "reassigned": self.reassigned,
            "mean_detection": statistics.mean(self.detection_delays) if self.detection_delays else 0.0,
        }
