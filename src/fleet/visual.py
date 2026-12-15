"""Turning the fleet's state into things a viewer can draw (used by the ROS 2 node).

Kept free of ROS so it can be unit-tested anywhere. Coordinates follow the ROS
convention for maps: x to the right, y up, 1 m per cell, with the map's origin
at the bottom-left corner. Row 0 of the text layout is the top of the map.
"""

from __future__ import annotations

from fleet.jobs import JobStatus
from fleet.manager import FleetManager
from fleet.robot import Robot, RobotState
from fleet.warehouse import Cell, Warehouse

# RGB colours, 0-1
COLORS = {
    "idle": (0.6, 0.6, 0.6),
    "moving": (0.12, 0.47, 0.71),
    "carrying": (1.0, 0.5, 0.05),
    "charging": (0.17, 0.63, 0.17),
    "broken": (0.84, 0.15, 0.16),
    "stranded": (0.1, 0.1, 0.1),
}


def cell_center(cell: Cell, warehouse: Warehouse) -> tuple[float, float]:
    """Map coordinates (x, y) in metres of the centre of a grid cell."""
    r, c = cell
    return c + 0.5, (warehouse.rows - 1 - r) + 0.5


def occupancy_data(warehouse: Warehouse) -> list[int]:
    """OccupancyGrid data: 100 = blocked, 0 = free, row by row from the bottom of the map."""
    data = []
    for y in range(warehouse.rows):
        r = warehouse.rows - 1 - y
        data.extend(0 if warehouse.is_free((r, c)) else 100 for c in range(warehouse.cols))
    return data


def robot_activity(robot: Robot, manager: FleetManager) -> str:
    """A one-word description of what the robot is doing, used for colour and labels."""
    if robot.state == RobotState.BROKEN:
        return "broken"
    if robot.state == RobotState.STRANDED:
        return "stranded"
    if robot.state == RobotState.CHARGING:
        return "charging"
    if robot.job is not None and manager.jobs[robot.job].status == JobStatus.CARRYING:
        return "carrying"
    if robot.state == RobotState.MOVING:
        return "moving"
    return "idle"


def status(manager: FleetManager) -> dict:
    """A summary of the whole fleet, for the /fleet/status topic."""
    sim = manager.sim
    return {
        "time_s": sim.tick,
        "delivered": sum(1 for j in manager.orders if j.status == JobStatus.DONE),
        "waiting": len(manager.queue),
        "collisions": sim.conflicts,
        "robots": [
            {
                "id": r.robot_id,
                "cell": list(r.cell),
                "battery": round(r.battery, 1),
                "activity": robot_activity(r, manager),
                "job": r.job,
            }
            for r in sim.robots
        ],
    }
