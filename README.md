# Robotics Software Portfolio

[![CI](https://github.com/Derri10k/robotics-portfolio/actions/workflows/ci.yml/badge.svg)](https://github.com/Derri10k/robotics-portfolio/actions/workflows/ci.yml)
[![Gazebo simulation](https://github.com/Derri10k/robotics-portfolio/actions/workflows/gazebo-sim.yml/badge.svg)](https://github.com/Derri10k/robotics-portfolio/actions/workflows/gazebo-sim.yml)
[![Verification dashboard](https://img.shields.io/badge/verification-dashboard-blue)](https://derri10k.github.io/robotics-portfolio/)

Motion control, multi-robot fleet management and automated verification for simulated robots, written in Python and C++ on ROS 2 Jazzy, ros2_control, MoveIt 2 and Gazebo Harmonic.

The repository holds three projects that build on each other:

| Project | Scope | Report |
|---|---|---|
| Motion-Control Laboratory | Kinematics, trajectory generation, PID control, a C++ ros2_control controller, MoveIt 2 planning and a safety supervisor for a 6-DOF arm | [LAB_REPORT.md](docs/LAB_REPORT.md) |
| Fleet Management System | Warehouse robots with job allocation, battery management, space-time traffic control, breakdown recovery, a ROS 2 node and a C++ planner core | [FLEET_REPORT.md](docs/FLEET_REPORT.md) |
| Verification Platform | Requirements traceability, scenario testing, fault injection, property-based testing, Monte Carlo campaigns, regression baselines and ROS 2 launch tests for both systems | [VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md) |

The fleet reuses the motion-control package, and the verification platform tests both.

![Arm following waypoints under PID control](docs/arm_demo.gif)

## Key results

| Area | Result |
|---|---|
| 6-DOF inverse kinematics | 99.7% success on random poses, 0.80 ms median solve time (warm start) |
| PID tuning | kp = 160, ki = 100, kd = 16: 0.16 s rise time, 3.2% overshoot |
| Gazebo tracking | 0.46 deg worst joint error with the position controller, 1.71 deg with the C++ torque controller |
| MoveIt 2 | 7 of 7 moves planned around an obstacle that the straight-line path hits |
| Safety supervisor | 8 of 8 fault-injection scenarios handled on the live Gazebo arm |
| Fleet traffic control | Collisions reduced from about 350 per hour to 0 with 8 robots, at a 4% throughput cost |
| Breakdown recovery | Collisions after breakdowns reduced from about 13 per hour to 0.5 |
| Task allocation | Hungarian assignment delivers 19% more orders than first-free under overload |
| C++ planner core | 6x to 12x faster than Python, with identical results |
| Verification | 27 of 27 requirements verified; 7 bugs found by property-based testing and fixed |

## Getting started

Requires Ubuntu 24.04. ROS 2 Jazzy and Gazebo Harmonic are needed only for the ROS parts.

```bash
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
pip install -e ".[dev]"
python -m pytest
```

## Motion-Control Laboratory

The core library (`src/motion_control`) has no ROS dependency and is unit-tested on its own. ROS 2 nodes wrap it.

| Module | Purpose |
|---|---|
| `robot_model.py`, `kinematics.py` | Arm geometry, joint limits and forward kinematics |
| `inverse_kinematics.py` | Closed-form IK for the 2-link arm, with elbow-up/down solutions and reachability checks |
| `serial_arm.py`, `numerical_ik.py` | Denavit-Hartenberg kinematics, the geometric Jacobian, and damped-least-squares IK for 6-D poses with joint limits and random restarts |
| `trajectory.py` | Quintic trajectories with zero velocity and acceleration at both ends |
| `joint_sim.py` | Motor model: `J·a = τ − b·v + load` |
| `pid.py` | Vectorised PID with output limits and anti-windup |
| `tracking.py`, `metrics.py` | Closed-loop tracking runs and step-response metrics |
| `safety.py` | Command validation and runtime monitoring rules |

### PID control

Shoulder joint, 3 s move, constant load:

| Controller | Max error | RMS error | Final error |
|---|---|---|---|
| P (kp=20) | 0.193 rad | 0.092 rad | 0.026 rad (does not settle) |
| PD (kp=60, kd=8) | 0.038 rad | 0.026 rad | 0.025 rad (offset from the load) |
| PID (kp=60, ki=100, kd=8) | 0.028 rad | 0.009 rad | 0.00001 rad |

A sweep of 36 (kp, kd) pairs on a 1 rad step selected kp = 160, ki = 100, kd = 16 as the fastest-settling gains with under 5% overshoot ([tuning report](results/tuning_report.md)).

### 6-DOF arm in Gazebo

The 6-DOF arm has cobot-like dimensions (about 0.85 m reach). Its URDF is generated from the same DH table as the Python kinematics, and a test checks that the two agree. It runs in Gazebo Harmonic under `ros2_control`. A pick-and-place routine is planned with the numerical IK and quintic trajectories and sent as a `FollowJointTrajectory` action ([results](results/gazebo_tracking.md), [IK benchmark](results/ik_benchmark.md)).

![6-DOF arm reaching a target pose](docs/six_dof_arm.png)

```bash
ros2 launch ros/six_dof/gazebo.launch.py
python3 ros/six_dof/send_trajectory.py
```

### C++ torque controller

`ros/rmcl_controllers` is a ros2_control controller plugin in C++17. It tracks joint trajectories by commanding torques, with one PID loop per joint at 1 kHz, so it has to hold the arm against gravity itself.

- Trajectories arrive through a `RealtimeBuffer` and state is published through a `RealtimePublisher`. The control loop does not allocate memory.
- Waypoints are joined by cubic Hermite interpolation, so the reference is continuous in position and velocity.
- It implements anti-windup, integral clamping and torque limits, and commands zero torque on invalid sensor data or deactivation.
- The PID and trajectory sampler are covered by gtest unit tests.

Its tracking is compared with the standard position controller in [results/gazebo_tracking_pid_controller.md](results/gazebo_tracking_pid_controller.md).

```bash
colcon build --base-paths ros && source install/setup.bash
ros2 launch ros/six_dof/gazebo.launch.py controller:=pid
python3 ros/six_dof/send_trajectory.py --controller pid
```

### MoveIt 2

The MoveIt 2 configuration (SRDF, kinematics, joint limits, controller mapping) is written by hand and runs on the same Gazebo and ros2_control stack. In the demo, a wall separates the pick and place positions and the straight-line joint path collides with it. The numerical IK selects each joint goal, OMPL plans a collision-free path, and ros2_control executes it ([results](results/moveit_demo.md)).

```bash
ros2 launch ros/six_dof/moveit/moveit.launch.py
python3 ros/six_dof/moveit/obstacle_demo.py
```

### Safety supervisor

All commands pass through a supervisor node before reaching the controller.

- Before motion, trajectories are checked for joint limits, velocity and acceleration limits, discontinuities, NaN values, timestamp ordering and minimum tool height. Invalid commands are rejected.
- During motion, the supervisor monitors over-speed, tracking error (which detects collisions), NaN readings and stale data. A fault triggers a coordinated stop that latches until `/safety/reset` is called with the arm at rest.

Eight fault-injection scenarios run against the live Gazebo arm in CI. They cover a valid move, a joint-limit violation, over-speed, a NaN command, the tool below the table, a sensor dropout, an emergency stop and an unexpected collision ([results](results/fault_injection.md)).

```bash
ros2 launch ros/six_dof/safety/safety.launch.py
python3 ros/six_dof/safety/fault_injection.py
```

## Fleet Management System

A tick-based simulation of warehouse robots on a grid map with shelves, chargers and drop-off stations, where each cell is one square metre (`src/fleet`).

| Module | Purpose |
|---|---|
| `warehouse.py`, `planner.py` | Map loading, A* with a Manhattan heuristic, and Dijkstra as a baseline |
| `robot.py`, `simulator.py` | Robot state and battery model, the fleet simulator, and naive and energy-aware charging policies |
| `jobs.py`, `allocation.py`, `manager.py` | Order generation, first-free, greedy and Hungarian allocation, and the fleet manager with KPIs |
| `traffic.py` | Space-time reservation table and space-time A* (prioritised planning) |
| `faults.py` | Random breakdowns with MTBF and repair time |

![Six robots with reservation-based traffic control](docs/fleet_traffic.gif)

Findings from the experiments, all reported in [FLEET_REPORT.md](docs/FLEET_REPORT.md):

- A* expands 83% fewer cells than Dijkstra and finds paths of the same length.
- An energy-aware charging policy, which accepts a job only if a charger is still reachable afterwards, never stranded a robot. It completed 7% more work than the best safe threshold policy.
- Under overload, Hungarian allocation delivers 19% more orders than first-free. Because it minimises distance only, distant orders can wait a long time.
- Space-time reservations remove all collisions in normal operation. Beyond 6 robots, the drop-off stations limit throughput, not the number of robots.
- Each robot sends a 1 s heartbeat. When a robot goes silent, the manager releases its reservations, re-plans affected robots and reassigns its order. The remaining collisions happen within the first second after a breakdown, before the watchdog can detect it.
- With 2 drop-off stations, throughput peaks at about 360 orders per hour, and 10 robots cause gridlock. With 4 stations, the same floor reaches about 572 per hour.

The route planners are also implemented in C++17 with pybind11 bindings (`cpp/fleet_core`). Tests check that both backends produce identical routes and identical full simulations, so experiments can select either with `backend="cpp"` ([benchmark](results/cpp_benchmark.md)).

### ROS 2 and RViz

The fleet manager also runs as a ROS 2 node. It publishes the map as `nav_msgs/OccupancyGrid`, robots, routes and stations as `visualization_msgs/MarkerArray`, and a JSON status on `/fleet/status`. It accepts breakdowns and extra orders at runtime.

![The live fleet in RViz](docs/fleet_rviz.png)

```bash
ros2 launch ros/fleet/fleet.launch.py robots:=8 drop_offs:=4 speed:=8.0
ros2 topic pub --once /fleet/breakdown std_msgs/msg/Int32 "{data: 2}"
ros2 topic pub --once /fleet/add_orders std_msgs/msg/Int32 "{data: 20}"
```

In RViz, blue robots are driving, orange ones carry an item, green ones are charging, red ones are broken and grey ones are idle. The line ahead of each robot is its reserved route.

## Verification Platform

The verification platform (`src/verify`) tests both systems against written requirements on every push. The [verification dashboard](https://derri10k.github.io/robotics-portfolio/) shows the results for the latest commit.

| Component | Description |
|---|---|
| [Requirements](requirements/system_requirements.yaml) | 27 system requirements, each linked to the scenarios, campaigns and tests that verify it. The [traceability matrix](docs/TRACEABILITY.md) is rebuilt in CI, and the build fails if a mandatory requirement is not verified. |
| [Scenarios](scenarios/) | 19 YAML test cases. Each sets parameters and faults and lists pass criteria such as `collisions == 0`, and runs over several seeds. Five are negative tests that must fail. |
| [Fault injection](docs/FAULT_CATALOG.md) | 11 faults covering sensors, actuators, latency, payload, breakdowns and demand surges, with optional time windows. Severity sweeps find the [tolerance limit](results/fault_tolerance.md) of each fault. |
| [Property-based tests](docs/PROPERTY_TESTING.md) | 18 Hypothesis properties, such as "reserved routes never collide on any map". They found 7 bugs, which have been fixed. |
| [Monte Carlo campaigns](results/montecarlo.md) | 700 randomised runs per push, judged by one-sided confidence bounds rather than point estimates |
| [Regression baselines](baselines/) | 85 metrics compared with the last accepted values, with a per-metric tolerance policy. A regression fails the build even when every requirement still passes. |
| [Launch tests](ros/test/) | `launch_testing` suites that start the real ROS 2 nodes and check their behaviour through topics and TF |

Example scenario:

```yaml
name: Fleet recovers from robot breakdowns
system: fleet
seeds: 5
params: {robots: 6, orders_per_hour: 250, recovery: true}
faults:
  - {type: breakdowns, mtbf: 1800, repair_time: 300}
requirements:
  - collisions <= 2
  - stranded == 0
  - delivered_per_hour >= 200
```

Measured tolerance limits include 16 ms of control latency (the arm is unstable at 18 ms), a 20 ms sensor freeze, 3 times the nominal payload and 30% motor strength. The fleet tolerates a breakdown every 15 minutes per robot and a 10-minute surge at twice the normal demand.

![Requirement usage as each fault gets worse](results/fault_tolerance.png)

```bash
python -m verify run scenarios/        # scenarios -> results/verification.md
python -m verify campaign campaigns/   # Monte Carlo campaigns
python -m verify trace                 # traceability matrix (after pytest and the scenarios)
python -m verify baseline check        # compare with the accepted baseline
python -m verify dashboard             # results/dashboard/index.html
python -m verify sweep scenarios/arm_control_delay.yaml --fault control_delay --param delay_ms --values 0,10,20
launch_test ros/test/test_fleet_launch.py
```

## Continuous integration

Two GitHub Actions workflows run on every push to `main`:

- **CI** runs ruff, the unit and property tests with coverage, the C++ planner core and its tests, and the scenarios, campaigns, traceability matrix and regression check. It also publishes the dashboard, runs the ROS 2 launch tests for the arm and the fleet, and builds and tests the C++ controller.
- **Gazebo simulation** runs the Gazebo tracking run, the MoveIt obstacle demo and the safety fault-injection scenarios headless.

All simulations are seeded, so a CI failure can be reproduced locally.

## Repository layout

```
src/motion_control/   arm kinematics, trajectories, control and safety rules
src/fleet/            fleet simulation, planning, allocation and traffic control
src/verify/           verification platform
cpp/fleet_core/       C++ planner core with pybind11 bindings
ros/                  ROS 2 nodes and launch files, C++ controller, Gazebo and MoveIt configuration
ros/test/             ROS 2 launch tests
requirements/         system requirements
scenarios/            verification scenarios
campaigns/            Monte Carlo campaigns
baselines/            accepted metrics and tolerance policy
tests/                unit and property tests
experiments/          experiment scripts that write to results/
scripts/              plotting and animation scripts
results/              experiment outputs and reports
docs/                 technical reports and figures
```
