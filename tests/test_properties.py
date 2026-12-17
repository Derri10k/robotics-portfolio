"""Property-based tests (Hypothesis): rules that must hold for EVERY input, not just a few examples.

An example-based test checks one case: "IK of (1.0, 0.5) gives these angles". A property says
something about all cases: "for any reachable target, the IK answer puts the tool on the target".
Hypothesis then generates hundreds of random inputs, including nasty edge cases, and if one
breaks the property it shrinks it to the smallest failing example.

These tests found real bugs in the fleet and the scenario parser; see docs/PROPERTY_TESTING.md.
How many examples run is set by the profile in tests/conftest.py.
"""

import math
import tempfile
from collections import deque
from pathlib import Path

import numpy as np
import pytest
from hypothesis import assume, given
from hypothesis import strategies as st

from fleet import cpp_available
from fleet.allocation import greedy, optimal
from fleet.jobs import Job
from fleet.planner import astar
from fleet.simulator import FleetSimulator, make_fleet
from fleet.traffic import ReservationTable, distances_to, space_time_astar
from fleet.warehouse import Warehouse, default_warehouse
from motion_control.inverse_kinematics import UnreachableError, all_solutions_2link, inverse_kinematics_2link
from motion_control.kinematics import end_effector_position
from motion_control.numerical_ik import solve_ik
from motion_control.pid import PIDController
from motion_control.robot_model import two_link_arm
from motion_control.safety import default_limits, safe_stop_target, validate_trajectory
from motion_control.serial_arm import six_dof_arm
from motion_control.trajectory import QuinticTrajectory
from verify.adapters import run_fleet
from verify.scenario import Requirement, Scenario, ScenarioError
from verify.trace import load_requirements

ARM = two_link_arm()
L1, L2 = ARM.link_lengths
finite = st.floats(allow_nan=False, allow_infinity=False)


# ================================================================================================
# Robot arm
# ================================================================================================


@given(
    radius=st.floats(abs(L1 - L2) + 1e-3, L1 + L2 - 1e-3),
    angle=st.floats(-math.pi, math.pi),
)
def test_every_ik_solution_puts_the_tool_on_the_target(radius, angle):
    target = np.array([radius * math.cos(angle), radius * math.sin(angle)])
    for q in all_solutions_2link(ARM, target):
        assert end_effector_position(ARM, q) == pytest.approx(target, abs=1e-9)
        assert ARM.within_limits(q)


@given(radius=st.one_of(st.floats(L1 + L2 + 1e-6, 100), st.floats(0, abs(L1 - L2) - 1e-6)), angle=finite)
def test_ik_refuses_targets_out_of_reach(radius, angle):
    target = [radius * math.cos(angle), radius * math.sin(angle)]
    with pytest.raises(UnreachableError):
        inverse_kinematics_2link(ARM, target)


@given(q=st.lists(st.floats(-10, 10), min_size=2, max_size=2))
def test_the_tool_is_always_within_reach(q):
    distance = float(np.linalg.norm(end_effector_position(ARM, q)))
    assert abs(L1 - L2) - 1e-9 <= distance <= L1 + L2 + 1e-9


joint_angles = st.lists(st.floats(-3, 3), min_size=2, max_size=2)


@given(start=joint_angles, goal=joint_angles, duration=st.floats(0.1, 10))
def test_planned_moves_start_and_end_at_rest_and_never_overshoot(start, goal, duration):
    traj = QuinticTrajectory(start, goal, duration)
    low, high = np.minimum(start, goal) - 1e-9, np.maximum(start, goal) + 1e-9
    for t in np.linspace(0, duration, 40):
        p = traj.sample(t).position
        assert np.all(p >= low) and np.all(p <= high)
    for t in (0.0, duration):
        assert traj.sample(t).velocity == pytest.approx([0, 0], abs=1e-9)
    assert traj.sample(duration).position == pytest.approx(goal, abs=1e-9)


@given(
    gains=st.tuples(st.floats(0, 500), st.floats(0, 500), st.floats(0, 100)),
    limit=st.floats(1, 100),
    errors=st.lists(st.tuples(st.floats(-1e3, 1e3), st.floats(-1e3, 1e3)), min_size=1, max_size=50),
)
def test_pid_never_commands_more_than_the_torque_limit(gains, limit, errors):
    pid = PIDController(*gains, output_limit=limit)
    for error, rate in errors:
        torque = pid.update([error, -error], [rate, -rate], 0.001)
        assert np.all(np.abs(torque) <= limit + 1e-9)


@given(
    position=st.lists(st.floats(-3, 3), min_size=6, max_size=6),
    velocity=st.lists(st.floats(-3, 3), min_size=6, max_size=6),
    deceleration=st.floats(0.5, 20),
)
def test_safe_stop_always_brakes_forwards(position, velocity, deceleration):
    """The arm keeps moving the way it was going while it brakes; it never jerks backwards."""
    target, stop_time = safe_stop_target(position, velocity, deceleration)
    travel = np.asarray(target) - position
    assert stop_time >= 0.1
    assert np.all(travel * np.asarray(velocity) >= 0)


SIX = six_dof_arm()
LIMITS = default_limits()
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
GOAL = np.array([0.3, -1.2, 1.8, -2.0, -1.5708, 0.3])


@given(
    index=st.integers(0, 49), joint=st.integers(0, 5), bad=st.sampled_from([math.nan, math.inf, -math.inf])
)
def test_any_non_number_in_a_command_is_rejected(index, joint, bad):
    traj = QuinticTrajectory(HOME, GOAL, 2.5)
    times = np.linspace(0.05, 2.5, 50)
    positions = np.array([traj.sample(t).position for t in times])
    positions[index, joint] = bad
    assert validate_trajectory(SIX, LIMITS, times, positions)


@given(q=st.lists(st.floats(-math.pi, math.pi), min_size=6, max_size=6))
def test_numerical_ik_reaches_any_pose_the_arm_can_reach(q):
    target = SIX.forward_kinematics(np.array(q))
    result = solve_ik(SIX, target, seed=0)
    assume(result.success)  # a few poses near singularities can fail: the example tests count those
    assert SIX.forward_kinematics(result.q)[:3, 3] == pytest.approx(target[:3, 3], abs=1e-4)


# ================================================================================================
# Warehouse fleet
# ================================================================================================


@st.composite
def warehouses(draw, min_free=2):
    """Random warehouse maps: up to 7 x 9 cells, each one a shelf or open floor."""
    rows, cols = draw(st.integers(2, 7)), draw(st.integers(2, 9))
    blocked = draw(st.lists(st.booleans(), min_size=rows * cols, max_size=rows * cols))
    grid = ["".join("#" if blocked[r * cols + c] else "." for c in range(cols)) for r in range(rows)]
    w = Warehouse.from_layout("\n".join(grid))
    assume(len(w.free_cells()) >= min_free)
    return w


def bfs_distance(w: Warehouse, a, b) -> int | None:
    seen, frontier = {a: 0}, deque([a])
    while frontier:
        cell = frontier.popleft()
        if cell == b:
            return seen[cell]
        for nxt in w.neighbors(cell):
            if nxt not in seen:
                seen[nxt] = seen[cell] + 1
                frontier.append(nxt)
    return None


@given(w=warehouses(), data=st.data())
def test_astar_finds_a_shortest_valid_route_on_any_map(w, data):
    start, goal = data.draw(st.sampled_from(w.free_cells())), data.draw(st.sampled_from(w.free_cells()))
    path = astar(w, start, goal).path
    expected = bfs_distance(w, start, goal)
    if expected is None:
        assert path == []
        return
    assert path[0] == start and path[-1] == goal and len(path) - 1 == expected
    assert all(b in w.neighbors(a) for a, b in zip(path, path[1:]))


@given(w=warehouses(), data=st.data())
def test_distance_maps_belong_to_their_own_map(w, data):
    """Regression test: the distance cache used to mix up maps (see docs/PROPERTY_TESTING.md)."""
    goal = data.draw(st.sampled_from(w.free_cells()))
    dist = distances_to(w, goal)
    for cell in w.free_cells():
        assert dist.get(cell) == bfs_distance(w, cell, goal)


@pytest.mark.skipif(not cpp_available(), reason="C++ core not built")
@given(w=warehouses(), data=st.data())
def test_cpp_planner_matches_python_on_any_map(w, data):
    from fleet import fleet_core

    grid = fleet_core.Grid(
        w.rows, w.cols, [1 if w.is_free((r, c)) else 0 for r in range(w.rows) for c in range(w.cols)]
    )
    start, goal = data.draw(st.sampled_from(w.free_cells())), data.draw(st.sampled_from(w.free_cells()))
    path, expanded = fleet_core.astar(grid, start, goal)
    python = astar(w, start, goal)
    assert path == python.path and expanded == python.expanded


@given(w=warehouses(min_free=4), data=st.data())
def test_booked_routes_never_collide_on_any_map(w, data):
    """Robots plan one after another through the reservation table. Whatever the map and
    wherever they start and go, no two may ever share a cell or swap cells head-on."""
    free = w.free_cells()
    n = data.draw(st.integers(2, min(5, len(free) // 2)))
    starts = data.draw(st.lists(st.sampled_from(free), min_size=n, max_size=n, unique=True))
    goals = data.draw(st.lists(st.sampled_from(free), min_size=n, max_size=n, unique=True))
    table = ReservationTable()
    for i, cell in enumerate(starts):
        table.reserve(i, [cell], 0)  # everyone is parked where they start
    routes = {}
    for i in range(n):
        path = space_time_astar(w, table, i, starts[i], goals[i], 0)
        if path:
            assert path[0] == starts[i] and path[-1] == goals[i]
            table.reserve(i, path, 0)
        routes[i] = path or [starts[i]]
    end = max(len(p) for p in routes.values()) + 1

    def at(i, t):
        return routes[i][min(t, len(routes[i]) - 1)]

    for t in range(end):
        for i in range(n):
            if t + 1 < end:
                assert at(i, t + 1) == at(i, t) or at(i, t + 1) in w.neighbors(at(i, t))
            for j in range(i + 1, n):
                assert at(i, t) != at(j, t), f"robots {i} and {j} meet at {at(i, t)}, t={t}"
                if t + 1 < end:
                    assert not (at(i, t + 1) == at(j, t) and at(j, t + 1) == at(i, t)), "head-on swap"


@given(data=st.data())
def test_optimal_allocation_never_drives_further_than_greedy(data):
    w = default_warehouse()
    n_robots, n_jobs = data.draw(st.integers(1, 6)), data.draw(st.integers(1, 6))
    cells = data.draw(
        st.lists(st.sampled_from(w.free_cells()), min_size=n_robots, max_size=n_robots, unique=True)
    )
    picks = data.draw(st.lists(st.sampled_from(w.pick_points()), min_size=n_jobs, max_size=n_jobs))
    robots = make_fleet(w, n_robots)
    for robot, cell in zip(robots, cells):
        robot.cell = cell
    sim = FleetSimulator(w, robots, charge_threshold=15, reserve=15)
    jobs = [Job(i, pick, w.drop_offs[0], 0) for i, pick in enumerate(picks)]
    best, quick = optimal(sim, jobs, robots), greedy(sim, jobs, robots)

    def total(pairs):
        return sum(sim.distance(r.cell, j.pick) for r, j in pairs)

    assert len(best) == len(quick) == min(n_robots, n_jobs)
    assert len({r.robot_id for r, _ in best}) == len({j.job_id for _, j in best}) == len(best)
    assert total(best) <= total(quick)


CAPACITY = {2: 360, 4: 570}  # orders/hour each layout can deliver at best (results/fleet_sizing.md)


@given(
    robots=st.integers(1, 10),
    drop_offs=st.sampled_from([2, 4]),
    load=st.floats(0.05, 1.0),
    strategy=st.sampled_from(["first-free", "greedy", "optimal"]),
    seed=st.integers(0, 10**6),
)
def test_any_fleet_up_to_full_capacity_never_collides_or_runs_flat(robots, drop_offs, load, strategy, seed):
    params = {
        "robots": robots,
        "drop_offs": drop_offs,
        "orders_per_hour": load * CAPACITY[drop_offs],
        "strategy": strategy,
        "duration_s": 1800,
    }
    metrics = run_fleet(params, [], seed)
    assert metrics["collisions"] == 0
    assert metrics["stranded"] == 0


@given(
    robots=st.integers(2, 10),
    drop_offs=st.sampled_from([2, 4]),
    load=st.floats(0.05, 0.75),
    mtbf=st.integers(1200, 3600),
    seed=st.integers(0, 10**6),
)
def test_breakdowns_never_leave_a_robot_with_a_flat_battery(robots, drop_offs, load, mtbf, seed):
    params = {
        "robots": robots,
        "drop_offs": drop_offs,
        "orders_per_hour": load * CAPACITY[drop_offs],
        "duration_s": 1800,
    }
    metrics = run_fleet(params, [{"type": "breakdowns", "mtbf": mtbf, "repair_time": 300}], seed)
    assert metrics["stranded"] == 0


# ================================================================================================
# Verification platform: its own parsers must never crash on bad input
# ================================================================================================

metric_names = st.from_regex(r"[a-z_][a-z0-9_]{0,20}", fullmatch=True)


@given(
    metric=metric_names,
    op=st.sampled_from(["==", "!=", "<=", ">=", "<", ">"]),
    value=st.integers(-(10**6), 10**6),
)
def test_requirement_text_round_trips(metric, op, value):
    req = Requirement.parse(f"{metric} {op} {value}")
    assert Requirement.parse(str(req)) == req


anything = st.recursive(
    st.none() | st.booleans() | st.integers() | st.floats() | st.text(max_size=8),
    lambda inner: st.lists(inner, max_size=3) | st.dictionaries(st.text(max_size=6), inner, max_size=3),
    max_leaves=6,
)


@given(
    st.fixed_dictionaries(
        {"name": anything, "system": st.sampled_from(["arm", "fleet"]), "requirements": anything},
        optional={key: anything for key in ("seeds", "params", "faults", "expect", "tags", "description")},
    )
)
def test_scenario_parser_rejects_bad_files_cleanly(data):
    """Any scenario file either loads or gives a clear ScenarioError, never a Python crash."""
    try:
        Scenario.from_dict(data)
    except ScenarioError:
        pass


VALID_REQUIREMENT = {
    "id": "FLT-SAF-01",
    "title": "No collisions",
    "text": "Robots never collide.",
    "priority": "must",
    "verified_by": ["scenario:fleet_nominal"],
}


@given(field=st.sampled_from(sorted(VALID_REQUIREMENT)), value=anything)
def test_requirements_parser_rejects_bad_files_cleanly(field, value):
    """A valid requirement with one field replaced by anything: loads, or a clear error."""
    import yaml

    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "reqs.yaml"
        path.write_text(yaml.safe_dump({"requirements": [{**VALID_REQUIREMENT, field: value}]}))
        try:
            load_requirements(path)
        except ScenarioError:
            pass
