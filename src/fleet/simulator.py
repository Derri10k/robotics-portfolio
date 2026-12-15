"""A tick-based simulator for a fleet of robots in the warehouse.

Each tick (one second) every robot moves one cell along its route, charges,
or waits. The simulator plans routes with A*, sends robots to the nearest
charger, and keeps a log of events and a history of every robot's position
and battery level, for plots and animations.

Two battery policies decide whether a robot may take a new errand:

    naive         accept any errand; go to charge only once the battery
                  falls below the threshold
    energy-aware  accept an errand only if the robot can drive there AND
                  then still reach a charger, with a safety reserve left over

Robots can still pass through each other in this step. Conflicts between
robots are handled in a later step.
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field

from fleet.planner import astar
from fleet.robot import Robot, RobotState, energy_for
from fleet.warehouse import Cell, Warehouse

POLICIES = ("naive", "energy-aware")


@dataclass
class Event:
    tick: int
    robot_id: int
    text: str


@dataclass
class FleetSimulator:
    warehouse: Warehouse
    robots: list[Robot]
    policy: str = "energy-aware"
    charge_threshold: float = 25.0  # head for a charger below this battery level (%)
    reserve: float = 5.0  # energy-aware policy: battery that must be left on arrival at a charger
    tick: int = 0
    errands_done: int = 0
    events: list[Event] = field(default_factory=list)
    history: list[list[tuple[Cell, float, RobotState]]] = field(default_factory=list)

    def __post_init__(self):
        if self.policy not in POLICIES:
            raise ValueError(f"policy must be one of {POLICIES}")
        self._dist_cache: dict[tuple[Cell, Cell], int] = {}
        self._record()

    # ----- queries --------------------------------------------------------------

    def distance(self, a: Cell, b: Cell) -> int:
        """Length of the shortest route between two cells, in moves (cached)."""
        key = (a, b)
        if key not in self._dist_cache:
            result = astar(self.warehouse, a, b)
            self._dist_cache[key] = result.cost if result.found else 10**9
        return self._dist_cache[key]

    def nearest_charger(self, cell: Cell) -> Cell:
        return min(self.warehouse.chargers, key=lambda c: self.distance(cell, c))

    def can_accept(self, robot: Robot, goal: Cell) -> bool:
        """Does the battery policy allow this robot to drive to goal now?"""
        return self.can_accept_trip(robot, [goal])

    def can_accept_trip(self, robot: Robot, stops: list[Cell]) -> bool:
        """Does the battery policy allow this robot to visit these stops in order?

        Energy-aware: the whole trip, plus the drive from the last stop to a
        charger, must leave at least the reserve in the battery.
        """
        if robot.state != RobotState.IDLE:
            return False
        if self.policy == "naive":
            return robot.battery >= self.charge_threshold
        return robot.battery - self.trip_energy(robot.cell, stops) >= self.reserve

    def trip_energy(self, start: Cell, stops: list[Cell]) -> float:
        """Battery needed to visit the stops in order and then reach the nearest charger."""
        moves, here = 0, start
        for stop in stops:
            moves += self.distance(here, stop)
            here = stop
        moves += self.distance(here, self.nearest_charger(here))
        return energy_for(moves)

    def needs_charge(self, robot: Robot) -> bool:
        """Should this robot head for a charger now?

        Both policies charge below the threshold. The energy-aware policy also
        charges as soon as the trip to the nearest charger would eat into the reserve.
        """
        if robot.battery < self.charge_threshold:
            return True
        if self.policy == "energy-aware":
            trip = energy_for(self.distance(robot.cell, self.nearest_charger(robot.cell)))
            return robot.battery - trip < self.reserve + 1.0
        return False

    def idle_robots(self) -> list[Robot]:
        """Robots free to take an errand: idle, not heading to a charger, battery above the threshold."""
        return [
            r
            for r in self.robots
            if r.state == RobotState.IDLE
            and not r.going_to_charge
            and r.job is None
            and r.battery >= self.charge_threshold
        ]

    def stranded_robots(self) -> list[Robot]:
        return [r for r in self.robots if r.state == RobotState.STRANDED]

    # ----- commands -------------------------------------------------------------

    def send(self, robot: Robot, goal: Cell, check: bool = True) -> bool:
        """Plan a route to goal and start driving. Returns False if the policy says no."""
        if check and not self.can_accept(robot, goal):
            return False
        robot.assign_route(astar(self.warehouse, robot.cell, goal).path)
        self._log(robot, f"heading to {goal}")
        return True

    def free_chargers(self) -> list[Cell]:
        """Chargers that no robot is using or driving to. One robot per charger."""
        taken = set()
        for r in self.robots:
            if r.state == RobotState.CHARGING:
                taken.add(r.cell)
            elif r.going_to_charge:
                taken.add(r.route[-1] if r.route else r.cell)
        return [c for c in self.warehouse.chargers if c not in taken]

    def send_to_charger(self, robot: Robot) -> bool:
        """Send the robot to the nearest free charger. Returns False if all chargers are taken."""
        free = self.free_chargers()
        if not free:
            return False
        charger = min(free, key=lambda c: self.distance(robot.cell, c))
        robot.assign_route(astar(self.warehouse, robot.cell, charger).path, to_charger=True)
        self._log(robot, f"battery {robot.battery:.0f}%: going to charger {charger}")
        return True

    # ----- time -----------------------------------------------------------------

    def step(self) -> None:
        """Advance the whole fleet by one tick."""
        self.tick += 1
        for robot in self.robots:
            message = robot.step()
            if message:
                self._log(robot, message)
                if message == "arrived" and not robot.going_to_charge:
                    self.errands_done += 1
            if robot.state != RobotState.IDLE or robot.job is not None:
                continue  # busy, or the job manager is in charge of this robot
            if robot.cell in self.warehouse.chargers and robot.battery < 100.0 and robot.going_to_charge:
                robot.start_charging()
                robot.going_to_charge = False
                self._log(robot, "charging")
            elif self.needs_charge(robot) and not robot.going_to_charge:
                self.send_to_charger(robot)  # if every charger is taken, it waits and tries next tick
        self._record()

    def run(self, ticks: int) -> None:
        for _ in range(ticks):
            self.step()

    # ----- bookkeeping ----------------------------------------------------------

    def _log(self, robot: Robot, text: str) -> None:
        self.events.append(Event(self.tick, robot.robot_id, text))

    def _record(self) -> None:
        self.history.append([(r.cell, r.battery, r.state) for r in self.robots])


def make_fleet(warehouse: Warehouse, count: int, battery: float = 100.0) -> list[Robot]:
    """Robots parked on the chargers (and the cells next to them if there are more robots)."""
    starts = list(warehouse.chargers)
    for cell in warehouse.free_cells():
        if len(starts) >= count:
            break
        if cell not in starts:
            starts.append(cell)
    return [Robot(robot_id=i, cell=starts[i], battery=battery) for i in range(count)]


def run_random_errands(sim: FleetSimulator, ticks: int, seed: int = 0) -> FleetSimulator:
    """Keep every available robot busy with errands to random pick points and drop-offs.

    A stand-in for real orders until the job queue arrives in the next step.
    """
    rng = random.Random(seed)
    goals = sim.warehouse.pick_points() + sim.warehouse.drop_offs
    for _ in range(ticks):
        for robot in sim.idle_robots():
            sim.send(robot, rng.choice(goals))
        sim.step()
    return sim
