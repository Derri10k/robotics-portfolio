"""Adapters: run one system once, with given parameters, faults and seed, and return its metrics.

Arm (the 2-link arm from the Motion-Control Lab, PID-controlled):
    params:  kp, ki, kd, torque_limit, start, goal (joint angles, rad), duration (s), load_scale
    faults:  sensor_noise {std (rad)}   random error on every joint reading
             sensor_bias {offset (rad)} a constant offset on joint 1's reading (a miscalibrated encoder)
             weak_motor {factor}        motors deliver only this fraction of the commanded torque
             payload {scale}            multiply the load (a heavier object in the gripper)
    metrics: max_error_deg, rms_error_deg, final_error_deg, peak_torque

Fleet (the warehouse fleet):
    params:  robots, drop_offs (2 or 4), orders_per_hour, duration_s, traffic, strategy, recovery, backend
    faults:  breakdowns {mtbf, repair_time}
    metrics: delivered, delivered_per_hour, collisions, stranded, mean_order_time_s, p95_wait_s,
             backlog, utilisation
"""

from __future__ import annotations

import numpy as np

from fleet import cpp_available
from fleet.faults import generate_breakdowns
from fleet.jobs import generate_orders
from fleet.manager import FleetManager
from fleet.simulator import FleetSimulator, make_fleet
from fleet.warehouse import default_warehouse, four_drop_off_warehouse
from motion_control.joint_sim import JointMotorSim
from motion_control.pid import PIDController
from motion_control.trajectory import QuinticTrajectory

ARM_DT = 0.001
ARM_BASE_LOAD = np.array([-1.5, -0.5])
ARM_FAULTS = {"sensor_noise", "sensor_bias", "weak_motor", "payload"}
FLEET_FAULTS = {"breakdowns"}


def _check_faults(faults: list[dict], allowed: set[str], system: str) -> None:
    for fault in faults:
        if fault["type"] not in allowed:
            raise ValueError(f"unknown {system} fault {fault['type']!r}; known: {sorted(allowed)}")


def run_arm(params: dict, faults: list[dict], seed: int) -> dict[str, float]:
    _check_faults(faults, ARM_FAULTS, "arm")
    rng = np.random.default_rng(seed)
    start = np.array(params.get("start", [0.2, -1.1]), dtype=float)
    goal = np.array(params.get("goal", [2.3, -1.4]), dtype=float)
    duration = float(params.get("duration", 3.0))
    settle = float(params.get("settle_time", 2.0))
    load = ARM_BASE_LOAD * float(params.get("load_scale", 1.0))
    noise_std, bias, torque_factor = 0.0, np.zeros(2), 1.0
    for fault in faults:
        if fault["type"] == "sensor_noise":
            noise_std = float(fault.get("std", 0.002))
        elif fault["type"] == "sensor_bias":
            bias[0] = float(fault.get("offset", 0.01))
        elif fault["type"] == "weak_motor":
            torque_factor = float(fault.get("factor", 0.5))
        elif fault["type"] == "payload":
            load = load * float(fault.get("scale", 2.0))

    pid = PIDController(
        kp=params.get("kp", 160), ki=params.get("ki", 100), kd=params.get("kd", 16),
        output_limit=params.get("torque_limit", 50),
    )  # fmt: skip
    sim = JointMotorSim(inertia=[0.5, 0.2], damping=[0.1, 0.1], load=load, initial_position=start)
    trajectory = QuinticTrajectory(start, goal, duration)
    errors, peak = [], 0.0
    for t in np.arange(0, duration + settle, ARM_DT):
        ref = trajectory.sample(t)
        measured = sim.position + bias + rng.normal(0, noise_std, 2)
        measured_vel = sim.velocity + rng.normal(0, noise_std / ARM_DT * 0.05, 2)
        torque = pid.update(ref.position - measured, ref.velocity - measured_vel, ARM_DT)
        peak = max(peak, float(np.abs(torque).max()))
        sim.step(torque * torque_factor, ARM_DT)
        errors.append(np.abs(ref.position - sim.position))
    errors = np.degrees(np.array(errors))
    return {
        "max_error_deg": float(errors.max()),
        "rms_error_deg": float(np.sqrt(np.mean(errors**2))),
        "final_error_deg": float(errors[-1].max()),
        "peak_torque": peak,
    }


def run_fleet(params: dict, faults: list[dict], seed: int) -> dict[str, float]:
    _check_faults(faults, FLEET_FAULTS, "fleet")
    w = four_drop_off_warehouse() if int(params.get("drop_offs", 2)) == 4 else default_warehouse()
    robots = int(params.get("robots", 6))
    ticks = int(params.get("duration_s", 3600))
    breakdowns = []
    for fault in faults:
        breakdowns = generate_breakdowns(
            robots, ticks, float(fault.get("mtbf", 1800)), int(fault.get("repair_time", 300)), seed=seed
        )
    backend = params.get("backend", "cpp" if cpp_available() else "python")
    sim = FleetSimulator(
        w,
        make_fleet(w, robots),
        charge_threshold=15,
        traffic=params.get("traffic", "reserve"),
        reserve=15,
        breakdowns=breakdowns,
        backend=backend,
    )
    orders = generate_orders(w, float(params.get("orders_per_hour", 250)), ticks, seed=seed)
    manager = FleetManager(
        sim, orders, params.get("strategy", "optimal"), recovery=bool(params.get("recovery", True))
    )
    manager.run(ticks)
    report = manager.report()
    return {
        "delivered": report["delivered"],
        "delivered_per_hour": report["per_hour"],
        "collisions": report["collisions"],
        "stranded": report["stranded"],
        "mean_order_time_s": report["mean_completion"],
        "p95_wait_s": report["p95_wait"],
        "backlog": report["backlog"],
        "utilisation": report["utilisation"],
    }


ADAPTERS = {"arm": run_arm, "fleet": run_fleet}
