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

Two traffic modes decide how routes are planned:

    none        each robot takes its own shortest path and ignores the others,
                so robots can collide. Collisions are counted.
    reserve     routes are booked in a space-time reservation table (see
                traffic.py), so robots wait or detour and never collide.
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field

from fleet.faults import Breakdown
from fleet.planner import astar
from fleet.robot import MOVE_COST, Robot, RobotState, energy_for
from fleet.traffic import MAX_DETOUR, ReservationTable, count_conflicts, space_time_astar
from fleet.warehouse import Cell, Warehouse

POLICIES = ("naive", "energy-aware")
BACKENDS = ("python", "cpp")
TRAFFIC_MODES = ("none", "reserve")
SAFETY_MARGIN = 2.0  # battery (%) a detour to park or charge must leave on arrival at a charger
SHARE_LEVEL = 80.0  # a charging robot above this gives up its charger to a robot that needs it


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
    traffic: str = "none"
    backend: str = "python"  # "cpp" uses the C++ planner core (identical results, much faster)
    tick: int = 0
    errands_done: int = 0
    conflicts: int = 0  # collisions seen (only possible with traffic="none", or after a breakdown)
    breakdowns: list[Breakdown] = field(default_factory=list)  # faults to inject, sorted by time
    heartbeat_timeout: int = 3  # seconds of silence before the watchdog reports a robot
    failed_plans: int = 0  # times a collision-free route could not be found yet
    events: list[Event] = field(default_factory=list)
    history: list[list[tuple[Cell, float, RobotState]]] = field(default_factory=list)

    def __post_init__(self):
        if self.policy not in POLICIES:
            raise ValueError(f"policy must be one of {POLICIES}")
        if self.traffic not in TRAFFIC_MODES:
            raise ValueError(f"traffic must be one of {TRAFFIC_MODES}")
        self._dist_cache: dict[tuple[Cell, Cell], int] = {}
        if self.backend not in BACKENDS:
            raise ValueError(f"backend must be one of {BACKENDS}")
        if self.backend == "cpp":
            from fleet import fleet_core  # built from cpp/fleet_core; see the README

            w = self.warehouse
            free = [1 if w.is_free((r, c)) else 0 for r in range(w.rows) for c in range(w.cols)]
            self._core = fleet_core
            self._grid = fleet_core.Grid(w.rows, w.cols, free)
            self.reservations = fleet_core.ReservationTable()
        else:
            self.reservations = ReservationTable()
        self._next_breakdown = 0
        self._repair_at: dict[int, int] = {}
        self.broken_since: dict[int, int] = {}
        self._reported: set[int] = set()
        if self.traffic == "reserve":
            for robot in self.robots:  # every robot starts parked where it stands
                self.reservations.reserve(robot.robot_id, [robot.cell], self.tick)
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
        if not self.is_available(robot):
            return False
        if self.policy == "naive":
            return robot.battery >= self.charge_threshold
        return robot.battery - self.trip_energy(robot.cell, stops) >= self.reserve

    def trip_energy(self, start: Cell, stops: list[Cell]) -> float:
        """Battery needed to visit the stops in order and then reach a charger.

        Plans for the farthest charger, because the nearest one may be in use by then.
        """
        moves, here = 0, start
        for stop in stops:
            moves += self.distance(here, stop)
            here = stop
        moves += max(self.distance(here, c) for c in self.warehouse.chargers)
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

    def is_available(self, robot: Robot) -> bool:
        """Idle (or just driving to a parking spot), with no job and not heading to a charger."""
        free_state = robot.state == RobotState.IDLE or (robot.state == RobotState.MOVING and robot.homing)
        return free_state and robot.job is None and not robot.going_to_charge

    def claimed_cells(self, ignore: Robot | None = None) -> set[Cell]:
        """Cells where a robot is standing or is heading to."""
        return {r.route[-1] if r.route else r.cell for r in self.robots if r is not ignore}

    def idle_robots(self) -> list[Robot]:
        """Robots free to take an errand: available, with the battery above the threshold."""
        return [r for r in self.robots if self.is_available(r) and r.battery >= self.charge_threshold]

    def stranded_robots(self) -> list[Robot]:
        return [r for r in self.robots if r.state == RobotState.STRANDED]

    # ----- commands -------------------------------------------------------------

    def send(self, robot: Robot, goal: Cell, check: bool = True, homing: bool = False) -> bool:
        """Plan a route to goal and start driving. Returns False if the policy says no."""
        if check and not self.can_accept(robot, goal):
            return False
        path = self.plan(robot, goal, battery_limited=homing)
        if path is None:
            return False
        robot.assign_route(path, homing=homing)
        self._log(robot, f"heading to {goal}")
        return True

    def plan(self, robot: Robot, goal: Cell, battery_limited: bool = False) -> list[Cell] | None:
        """A route for this robot, using the traffic mode. None if no safe route exists right now.

        battery_limited: for trips to park or charge, a long detour is only allowed if the
        battery can afford it and still reach a charger (see affordable_detour).
        """
        if self.traffic == "none":
            return astar(self.warehouse, robot.cell, goal).path
        # First look for a route that waits rather than detours (saves battery);
        # if a parked robot blocks every short route, accept a longer detour.
        detour = self.affordable_detour(robot, goal) if battery_limited else None
        if detour is not None and detour <= MAX_DETOUR:
            detour = 0  # can't afford more than the normal search allows: no fallback
        if self.backend == "cpp":
            args = (self._grid, self.reservations, robot.robot_id, robot.cell, goal, self.tick)
            path = self._core.space_time_astar(*args)
            if path is None and detour != 0:
                path = self._core.space_time_astar(*args, max_detour=-1 if detour is None else detour)
        else:
            args = (self.warehouse, self.reservations, robot.robot_id, robot.cell, goal, self.tick)
            path = space_time_astar(*args)
            if path is None and detour != 0:
                path = space_time_astar(*args, max_detour=detour)
        if path is None:
            self.failed_plans += 1
            return None
        self.reservations.reserve(robot.robot_id, path, self.tick)
        return path

    def affordable_detour(self, robot: Robot, goal: Cell) -> int:
        """Extra cells this robot can drive on the way to goal and still reach a charger after.

        Found by property-based testing: a robot with little battery left, heading to park or
        to charge, could be given a very long detour around traffic and run flat on the way.
        """
        after = self.distance(goal, self.nearest_charger(goal))
        spare = robot.battery - SAFETY_MARGIN - energy_for(self.distance(robot.cell, goal) + after)
        return max(0, int(spare / MOVE_COST))

    def free_chargers(self) -> list[Cell]:
        """Chargers that no robot is standing on or driving to. One robot per charger."""
        taken = self.claimed_cells()
        return [c for c in self.warehouse.chargers if c not in taken]

    def send_to_charger(self, robot: Robot) -> bool:
        """Send the robot to the nearest free charger. Returns False if all chargers are taken."""
        free = self.free_chargers()
        if not free:
            return False
        charger = min(free, key=lambda c: self.distance(robot.cell, c))
        path = self.plan(robot, charger, battery_limited=True)
        if path is None:
            return False
        robot.assign_route(path, to_charger=True)
        self._log(robot, f"battery {robot.battery:.0f}%: going to charger {charger}")
        return True

    # ----- time -----------------------------------------------------------------

    def step(self) -> None:
        """Advance the whole fleet by one tick."""
        self.tick += 1
        self._inject_faults()
        before = [r.cell for r in self.robots]
        for robot in self.robots:
            message = robot.step()
            if robot.state != RobotState.BROKEN:
                robot.last_heartbeat = self.tick
            if message:
                self._log(robot, message)
                if "STRANDED" in message and self.traffic == "reserve":
                    self.reservations.reserve(robot.robot_id, [robot.cell], self.tick)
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
        self._share_chargers()
        self.conflicts += count_conflicts(before, [r.cell for r in self.robots])
        self._record()

    def run(self, ticks: int) -> None:
        for _ in range(ticks):
            self.step()

    # ----- faults ---------------------------------------------------------------

    def watchdog(self) -> list[Robot]:
        """Robots that have been silent for longer than the heartbeat timeout (each reported once)."""
        silent = []
        for robot in self.robots:
            if robot.robot_id in self._reported:
                continue
            if self.tick - robot.last_heartbeat > self.heartbeat_timeout:
                self._reported.add(robot.robot_id)
                silent.append(robot)
        return silent

    def break_robot(self, robot: Robot, repair_time: int) -> bool:
        """Freeze a robot right now, as if a fault happened. Returns False if it can't break."""
        if robot.state in (RobotState.STRANDED, RobotState.BROKEN):
            return False
        robot.state = RobotState.BROKEN  # frozen in place; its route and bookings stay as they were
        self._repair_at[robot.robot_id] = self.tick + repair_time
        self.broken_since[robot.robot_id] = self.tick
        self._log(robot, f"BREAKDOWN at {robot.cell}")
        return True

    def _inject_faults(self) -> None:
        while self._next_breakdown < len(self.breakdowns):
            fault = self.breakdowns[self._next_breakdown]
            if fault.tick > self.tick:
                break
            self._next_breakdown += 1
            self.break_robot(self.robots[fault.robot_id], fault.repair_time)

        for robot in self.robots:
            if robot.state == RobotState.BROKEN and self.tick >= self._repair_at[robot.robot_id]:
                robot.state = RobotState.IDLE
                robot.route = []
                robot.going_to_charge = False
                robot.homing = False
                robot.last_heartbeat = self.tick
                self._reported.discard(robot.robot_id)
                del self.broken_since[robot.robot_id]
                if self.traffic == "reserve":
                    self.reservations.reserve(robot.robot_id, [robot.cell], self.tick)
                self._log(robot, "repaired")

    def _share_chargers(self) -> None:
        """If a robot is waiting for a charger and none is free, the most charged robot
        that is above SHARE_LEVEL stops charging and makes room (it then drives away)."""
        waiting = [
            r
            for r in self.robots
            if r.state == RobotState.IDLE and r.job is None and not r.going_to_charge and self.needs_charge(r)
        ]
        if not waiting or self.free_chargers():
            return
        charging = [r for r in self.robots if r.state == RobotState.CHARGING and r.battery >= SHARE_LEVEL]
        if charging:
            leaver = max(charging, key=lambda r: r.battery)
            leaver.state = RobotState.IDLE
            self._log(leaver, f"left the charger at {leaver.battery:.0f}% to make room")
            if self.traffic == "none" or self.send(leaver, self._step_aside(leaver), check=False):
                return

    def _step_aside(self, robot: Robot) -> Cell:
        """A nearby free cell that isn't a charger, so the robot can clear the charger."""
        taken = self.claimed_cells(ignore=robot)
        options = [
            c for c in self.warehouse.free_cells() if c not in taken and c not in self.warehouse.chargers
        ]
        return min(options, key=lambda c: self.distance(robot.cell, c))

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
