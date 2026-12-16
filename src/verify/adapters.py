"""Adapters: run one system once, with given parameters, faults and seed, and return its metrics.

Arm (the 2-link arm from the Motion-Control Lab, PID-controlled):
    params:  kp, ki, kd, torque_limit, start, goal (joint angles, rad), duration (s), settle_time (s),
             load_scale
    metrics: max_error_deg, rms_error_deg, final_error_deg, peak_torque

Fleet (the warehouse fleet):
    params:  robots, drop_offs (2 or 4), orders_per_hour, duration_s, traffic, strategy, recovery, backend
    metrics: delivered, delivered_per_hour, collisions, stranded, mean_order_time_s, p95_wait_s,
             backlog, utilisation

The faults for each system are in verify/faults.py (python -m verify faults lists them).
"""

from __future__ import annotations

import numpy as np

from fleet import cpp_available
from fleet.jobs import generate_orders
from fleet.manager import FleetManager
from fleet.simulator import FleetSimulator, make_fleet
from fleet.warehouse import default_warehouse, four_drop_off_warehouse
from motion_control.joint_sim import JointMotorSim
from motion_control.pid import PIDController
from motion_control.trajectory import QuinticTrajectory
from verify.faults import DemandSurge, make_faults

ARM_DT = 0.001
ARM_BASE_LOAD = np.array([-1.5, -0.5])


def run_arm(params: dict, faults: list[dict], seed: int) -> dict[str, float]:
    injected = make_faults(faults, "arm")
    rng = np.random.default_rng(seed)
    start = np.array(params.get("start", [0.2, -1.1]), dtype=float)
    goal = np.array(params.get("goal", [2.3, -1.4]), dtype=float)
    duration = float(params.get("duration", 3.0))
    settle = float(params.get("settle_time", 2.0))
    base_load = ARM_BASE_LOAD * float(params.get("load_scale", 1.0))

    pid = PIDController(
        kp=params.get("kp", 160), ki=params.get("ki", 100), kd=params.get("kd", 16),
        output_limit=params.get("torque_limit", 50),
    )  # fmt: skip
    sim = JointMotorSim(inertia=[0.5, 0.2], damping=[0.1, 0.1], load=base_load, initial_position=start)
    trajectory = QuinticTrajectory(start, goal, duration)
    errors, peak = [], 0.0
    for t in np.arange(0, duration + settle, ARM_DT):
        ref = trajectory.sample(t)
        measured, measured_vel = sim.position.copy(), sim.velocity.copy()
        load = base_load
        for fault in injected:  # sensors: what the controller sees
            measured, measured_vel = fault.measure(t, measured, measured_vel, rng)
            load = fault.load(t, load)
        sim.load = load
        torque = pid.update(ref.position - measured, ref.velocity - measured_vel, ARM_DT)
        peak = max(peak, float(np.abs(torque).max()))
        for fault in injected:  # actuators: what the motors actually deliver
            torque = fault.command(t, torque)
        sim.step(torque, ARM_DT)
        errors.append(np.abs(ref.position - sim.position))
    errors = np.degrees(np.array(errors))
    return {
        "max_error_deg": float(errors.max()),
        "rms_error_deg": float(np.sqrt(np.mean(errors**2))),
        "final_error_deg": float(errors[-1].max()),
        "peak_torque": peak,
    }


def run_fleet(params: dict, faults: list[dict], seed: int) -> dict[str, float]:
    injected = make_faults(faults, "fleet")
    w = four_drop_off_warehouse() if int(params.get("drop_offs", 2)) == 4 else default_warehouse()
    robots = int(params.get("robots", 6))
    ticks = int(params.get("duration_s", 3600))
    per_hour = float(params.get("orders_per_hour", 250))
    for fault, spec in zip(injected, faults):
        if isinstance(fault, DemandSurge) and "per_hour" not in spec:
            fault.per_hour = per_hour  # the surge multiplies this scenario's normal rate
    breakdowns = sorted(
        (b for fault in injected for b in fault.breakdowns(robots, ticks, seed)),
        key=lambda b: (b.tick, b.robot_id),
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
    orders = generate_orders(w, per_hour, ticks, seed=seed)
    for fault in injected:
        orders = fault.orders(orders, w, ticks, seed)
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
