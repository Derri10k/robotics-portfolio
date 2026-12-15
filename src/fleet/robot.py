"""One warehouse robot: where it is, where it's going, and how much battery it has.

Time moves in ticks of one second. A moving robot drives one cell (1 m) per
tick, so it travels at 1 m/s.

Battery model (percent of a full charge):
    driving one cell      costs MOVE_COST
    waiting one tick      costs IDLE_COST (electronics stay on)
    one tick on a charger adds CHARGE_RATE
A robot whose battery reaches 0 stops where it is and is stranded: someone
has to go and fetch it, which is exactly what a fleet manager must avoid.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from fleet.warehouse import Cell

MOVE_COST = 0.5
IDLE_COST = 0.02
CHARGE_RATE = 2.0
FULL = 100.0


class RobotState(Enum):
    IDLE = "idle"
    MOVING = "moving"
    CHARGING = "charging"
    STRANDED = "stranded"
    BROKEN = "broken"  # frozen by a fault until repaired


@dataclass
class Robot:
    robot_id: int
    cell: Cell
    battery: float = FULL
    state: RobotState = RobotState.IDLE
    route: list[Cell] = field(default_factory=list)  # cells still to visit, next one first
    distance: int = 0  # cells driven in total
    going_to_charge: bool = False
    job: int | None = None  # id of the job this robot is working on, if any
    homing: bool = False  # driving to a parking spot; can be given a job on the way
    last_heartbeat: int = 0  # last tick this robot reported "I'm alive"

    def assign_route(self, path: list[Cell], to_charger: bool = False, homing: bool = False) -> None:
        """Follow a path from the planner. path[0] must be the robot's current cell."""
        if self.state == RobotState.STRANDED:
            raise RuntimeError(f"robot {self.robot_id} is stranded and cannot move")
        if not path or path[0] != self.cell:
            raise ValueError("a route must start at the robot's current cell")
        self.route = list(path[1:])
        self.going_to_charge = to_charger
        self.homing = homing
        self.state = RobotState.MOVING if self.route else RobotState.IDLE

    def start_charging(self) -> None:
        self.state = RobotState.CHARGING

    def step(self) -> str | None:
        """Advance one tick. Returns a short event message, or None if nothing notable happened."""
        if self.state in (RobotState.STRANDED, RobotState.BROKEN):
            return None

        if self.state == RobotState.CHARGING:
            self.battery = min(FULL, self.battery + CHARGE_RATE)
            if self.battery >= FULL:
                self.state = RobotState.IDLE
                return "fully charged"
            return None

        if self.state == RobotState.MOVING:
            nxt = self.route.pop(0)
            if nxt == self.cell:  # a planned wait: let another robot pass
                self.battery = max(0.0, self.battery - IDLE_COST)
            else:
                if self.battery < MOVE_COST:
                    self.route.insert(0, nxt)
                    return self._strand()
                self.cell = nxt
                self.battery -= MOVE_COST
                self.distance += 1
            if not self.route:
                self.state = RobotState.IDLE
                self.homing = False
                return "arrived"
            return None

        # IDLE
        self.battery = max(0.0, self.battery - IDLE_COST)
        if self.battery <= 0:
            return self._strand()
        return None

    def _strand(self) -> str:
        self.state = RobotState.STRANDED
        self.route = []
        self.battery = 0.0
        return f"battery empty at {self.cell}: STRANDED"


def energy_for(moves: int) -> float:
    """Battery percentage needed to drive a number of cells."""
    return moves * MOVE_COST
