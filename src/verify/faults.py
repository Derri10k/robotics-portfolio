"""Fault-injection library: things that go wrong on purpose, for the arm and for the fleet.

Every fault has a name, the system it applies to, a short summary and parameters with
defaults. Scenario files use them like this:

    faults:
      - type: sensor_freeze    # the name
        joint: 2               # parameters (anything left out uses the default)
        start: 1.2             # arm faults can start late and stop early, to model
        duration: 0.05         # a short glitch instead of a permanent fault

How faults reach the system:
    arm faults change what the controller MEASURES (sensors), what the motors DELIVER
    (actuators) or the LOAD the arm carries, at each 1 ms control step.
    fleet faults change the BREAKDOWNS injected into the simulator or the ORDERS that arrive.

`python -m verify faults` lists the catalogue; docs/FAULT_CATALOG.md is written from it.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from fleet.faults import Breakdown, generate_breakdowns
from fleet.jobs import Job, generate_orders

FOREVER = None


@dataclass(frozen=True)
class Param:
    default: object
    unit: str
    meaning: str


class Fault:
    """Base class. Subclasses set NAME, SYSTEM, CATEGORY, SUMMARY and PARAMS."""

    NAME = ""
    SYSTEM = ""
    CATEGORY = ""
    SUMMARY = ""
    PARAMS: dict[str, Param] = {}

    def __init__(self, **values):
        unknown = set(values) - set(self.PARAMS)
        if unknown:
            raise ValueError(
                f"fault {self.NAME!r} has no parameter {sorted(unknown)}; it takes {sorted(self.PARAMS)}"
            )
        for key, param in self.PARAMS.items():
            setattr(self, key, values.get(key, param.default))


# --- arm faults ----------------------------------------------------------------------------------

TIMING = {
    "start": Param(0.0, "s", "when the fault begins"),
    "duration": Param(FOREVER, "s", "how long it lasts (leave out: until the end)"),
}


class ArmFault(Fault):
    SYSTEM = "arm"

    def active(self, t: float) -> bool:
        return t >= self.start and (self.duration is None or t < self.start + self.duration)

    @staticmethod
    def _joints(joint, n: int) -> list[int]:
        """Joints are numbered from 1 in scenario files; 'all' (None) means every joint."""
        return list(range(n)) if joint is None else [int(joint) - 1]

    # The three hooks. The default is "no effect".
    def measure(self, t, position, velocity, rng):
        return position, velocity

    def command(self, t, torque):
        return torque

    def load(self, t, load):
        return load


class SensorNoise(ArmFault):
    NAME, CATEGORY = "sensor_noise", "sensor"
    SUMMARY = "Random error on every joint reading (electrical noise, a cheap encoder)."
    PARAMS = {"std": Param(0.002, "rad", "standard deviation of the noise"), **TIMING}

    def measure(self, t, position, velocity, rng):
        noise_p = rng.normal(0, self.std, position.shape)
        noise_v = rng.normal(0, self.std / 0.001 * 0.05, velocity.shape)
        if not self.active(t):
            return position, velocity
        return position + noise_p, velocity + noise_v


class SensorBias(ArmFault):
    NAME, CATEGORY = "sensor_bias", "sensor"
    SUMMARY = "A constant offset on one joint's reading (a miscalibrated or slipped encoder)."
    PARAMS = {
        "offset": Param(0.01, "rad", "how far off the reading is"),
        "joint": Param(1, "", "which joint"),
        **TIMING,
    }

    def measure(self, t, position, velocity, rng):
        if self.active(t):
            position = position.copy()
            position[self._joints(self.joint, len(position))] += self.offset
        return position, velocity


class SensorFreeze(ArmFault):
    NAME, CATEGORY = "sensor_freeze", "sensor"
    SUMMARY = "A joint reading stops updating and repeats its last value (lost packets, a hung driver)."
    PARAMS = {
        "joint": Param(None, "", "which joint (leave out: all)"),
        "start": Param(1.0, "s", "when the fault begins"),
        "duration": Param(0.05, "s", "how long the reading is stuck"),
    }

    def __init__(self, **values):
        super().__init__(**values)
        self._held = None

    def measure(self, t, position, velocity, rng):
        if not self.active(t):
            self._held = None
            return position, velocity
        if self._held is None:
            self._held = position.copy()
        position, velocity = position.copy(), velocity.copy()
        for j in self._joints(self.joint, len(position)):
            position[j], velocity[j] = self._held[j], 0.0
        return position, velocity


class SensorSpike(ArmFault):
    NAME, CATEGORY = "sensor_spike", "sensor"
    SUMMARY = "One wild reading for a single control step (an electrical glitch)."
    PARAMS = {
        "size": Param(0.2, "rad", "how wrong the one reading is"),
        "joint": Param(1, "", "which joint"),
        "start": Param(1.0, "s", "when it happens"),
    }

    def measure(self, t, position, velocity, rng):
        if self.start <= t < self.start + 0.001:
            position = position.copy()
            position[self._joints(self.joint, len(position))] += self.size
        return position, velocity


class WeakMotor(ArmFault):
    NAME, CATEGORY = "weak_motor", "actuator"
    SUMMARY = "Motors deliver only part of the commanded torque (wear, overheating, low supply voltage)."
    PARAMS = {
        "factor": Param(0.5, "", "fraction of the torque delivered (1 = healthy)"),
        "joint": Param(None, "", "which joint (leave out: all)"),
        **TIMING,
    }

    def command(self, t, torque):
        if self.active(t):
            torque = torque.copy()
            torque[self._joints(self.joint, len(torque))] *= self.factor
        return torque


class MotorDropout(ArmFault):
    NAME, CATEGORY = "motor_dropout", "actuator"
    SUMMARY = "One motor delivers no torque at all for a while (a driver fault or brown-out)."
    PARAMS = {
        "joint": Param(2, "", "which joint"),
        "start": Param(1.0, "s", "when the fault begins"),
        "duration": Param(0.1, "s", "how long the motor is off"),
    }

    def command(self, t, torque):
        if self.active(t):
            torque = torque.copy()
            torque[self._joints(self.joint, len(torque))] = 0.0
        return torque


class ControlDelay(ArmFault):
    NAME, CATEGORY = "control_delay", "timing"
    SUMMARY = "Torque commands reach the motors late (a slow network or an overloaded computer)."
    PARAMS = {"delay_ms": Param(5, "ms", "how late each command arrives")}

    def __init__(self, **values):
        super().__init__(**values)
        self._queue: deque = deque()

    def command(self, t, torque):
        steps = int(round(float(self.delay_ms)))  # one control step is 1 ms
        if steps <= 0:
            return torque
        if not self._queue:
            self._queue.extend([np.zeros_like(torque)] * steps)
        self._queue.append(torque)
        return self._queue.popleft()


class Payload(ArmFault):
    NAME, CATEGORY = "payload", "environment"
    SUMMARY = "A heavier load on the arm; with a start time, an object picked up in the middle of the move."
    PARAMS = {"scale": Param(2.0, "x", "load compared with normal"), **TIMING}

    def load(self, t, load):
        return load * self.scale if self.active(t) else load


# --- fleet faults --------------------------------------------------------------------------------


class FleetFault(Fault):
    SYSTEM = "fleet"

    def breakdowns(self, robots: int, ticks: int, seed: int) -> list[Breakdown]:
        return []

    def orders(self, orders: list[Job], warehouse, ticks: int, seed: int) -> list[Job]:
        return orders


class RandomBreakdowns(FleetFault):
    NAME, CATEGORY = "breakdowns", "robot"
    SUMMARY = "Every robot breaks down at random times and waits for a technician."
    PARAMS = {
        "mtbf": Param(1800, "s", "mean time between failures, per robot"),
        "repair_time": Param(300, "s", "time to repair"),
    }

    def breakdowns(self, robots, ticks, seed):
        return generate_breakdowns(robots, ticks, float(self.mtbf), int(self.repair_time), seed=seed)


class RobotBreakdown(FleetFault):
    NAME, CATEGORY = "robot_breakdown", "robot"
    SUMMARY = "One chosen robot breaks down at a chosen time (a repeatable worst case)."
    PARAMS = {
        "robot": Param(0, "", "which robot (0 is the first)"),
        "at": Param(600, "s", "when it breaks"),
        "repair_time": Param(600, "s", "time to repair"),
    }

    def breakdowns(self, robots, ticks, seed):
        if not 0 <= int(self.robot) < robots:
            raise ValueError(f"robot_breakdown: robot {self.robot} doesn't exist (fleet has {robots})")
        return [Breakdown(int(self.at), int(self.robot), int(self.repair_time))]


class DemandSurge(FleetFault):
    NAME, CATEGORY = "demand_surge", "environment"
    SUMMARY = "Orders arrive faster for a while (a flash sale, a delayed truck unloaded at once)."
    PARAMS = {
        "factor": Param(2.0, "x", "order rate during the surge, compared with normal"),
        "start": Param(1200, "s", "when the surge begins"),
        "duration": Param(600, "s", "how long it lasts"),
        "per_hour": Param(250, "orders/h", "normal order rate (set automatically from the scenario)"),
    }

    def orders(self, orders, warehouse, ticks, seed):
        extra_rate = float(self.per_hour) * (float(self.factor) - 1)
        if extra_rate <= 0:
            return orders
        window = int(min(self.duration, ticks - self.start))
        extra = generate_orders(warehouse, extra_rate, window, seed=seed + 10_000) if window > 0 else []
        merged = [(j.created, j.pick, j.drop) for j in orders]
        merged += [(j.created + int(self.start), j.pick, j.drop) for j in extra]
        merged.sort(key=lambda m: m[0])
        return [Job(i, pick, drop, created) for i, (created, pick, drop) in enumerate(merged)]


CATALOGUE: dict[str, type[Fault]] = {
    cls.NAME: cls
    for cls in (
        SensorNoise,
        SensorBias,
        SensorFreeze,
        SensorSpike,
        WeakMotor,
        MotorDropout,
        ControlDelay,
        Payload,
        RandomBreakdowns,
        RobotBreakdown,
        DemandSurge,
    )
}


def make_faults(specs: list[dict], system: str) -> list[Fault]:
    """Turn the 'faults:' list of a scenario into fault objects, with clear errors for typos."""
    faults = []
    for spec in specs:
        values = dict(spec)
        name = values.pop("type")
        cls = CATALOGUE.get(name)
        if cls is None or cls.SYSTEM != system:
            known = sorted(n for n, c in CATALOGUE.items() if c.SYSTEM == system)
            raise ValueError(f"unknown {system} fault {name!r}; known: {known}")
        faults.append(cls(**values))
    return faults


def _param_text(name: str, param: Param) -> str:
    if param.default is None:
        return f"`{name}`: {param.meaning}"
    unit = f" {param.unit}" if param.unit else ""
    return f"`{name}` = {param.default}{unit}: {param.meaning}"


def catalogue_markdown() -> str:
    lines = [
        "# Fault catalogue",
        "",
        "_Written by `python -m verify faults --markdown docs/FAULT_CATALOG.md`._",
        "",
        "Faults are injected on purpose in verification scenarios, to check that the arm and the fleet "
        "cope with things going wrong. Add one to a scenario under `faults:` with its `type` and any "
        "parameters; parameters left out use the default.",
        "",
    ]
    for system, title in (("arm", "Robot arm"), ("fleet", "Warehouse fleet")):
        lines += [
            f"## {title}",
            "",
            "| Fault | Category | What it models | Parameters (default) |",
            "|---|---|---|---|",
        ]
        for cls in CATALOGUE.values():
            if cls.SYSTEM != system:
                continue
            params = "<br>".join(_param_text(k, p) for k, p in cls.PARAMS.items())
            lines.append(f"| `{cls.NAME}` | {cls.CATEGORY} | {cls.SUMMARY} | {params} |")
        lines.append("")
    return "\n".join(lines)
