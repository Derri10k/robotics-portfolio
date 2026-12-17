# Robotics Software Portfolio

[![CI](https://github.com/Derri10k/robotics-portfolio/actions/workflows/ci.yml/badge.svg)](https://github.com/Derri10k/robotics-portfolio/actions/workflows/ci.yml)
[![Gazebo simulation](https://github.com/Derri10k/robotics-portfolio/actions/workflows/gazebo-sim.yml/badge.svg)](https://github.com/Derri10k/robotics-portfolio/actions/workflows/gazebo-sim.yml)

A simulated robotics software stack, built from first principles in Python and C++, with ROS 2, ros2_control and Gazebo.
It's organised as three connected projects:

| # | Project | Status |
|---|---|---|
| 1 | **Motion-Control Laboratory**: kinematics, trajectory planning, PID control and performance evaluation for a robot arm | Complete: see the [lab report](docs/LAB_REPORT.md) |
| 2 | **Fleet Management System**: warehouse robots that take jobs, navigate, avoid conflicts and recover from failures | Complete: simulation, ROS 2 with RViz and a C++ planner core. See the [fleet report](docs/FLEET_REPORT.md) |
| 3 | **Verification Platform**: automated scenario testing, fault injection and CI reports for projects 1 and 2 | Complete: see the [verification report](docs/VERIFICATION_REPORT.md). Includes the scenario runner, [verification report](results/verification.md), [traceability matrix](docs/TRACEABILITY.md), [fault tolerance limits](results/fault_tolerance.md), [property-based testing](docs/PROPERTY_TESTING.md), [Monte Carlo campaigns](results/montecarlo.md), [regression baselines](results/regression.md) and the [live verification dashboard](https://derri10k.github.io/robotics-portfolio/) |

The fleet system reuses the motion-control package, and the verification platform tests both.

> **Lab report:** [docs/LAB_REPORT.md](docs/LAB_REPORT.md) covers the methods, every measured result, a discussion and the limitations, all in one place.
>
> **Fleet report:** [docs/FLEET_REPORT.md](docs/FLEET_REPORT.md) does the same for the Fleet Management System: architecture, simulation model, six experiments, discussion and limitations.
>
> **Verification report:** [docs/VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md) covers how both are verified: requirements, scenarios, fault tolerance limits, property-based testing, Monte Carlo campaigns, regression baselines and ROS 2 launch tests.

## Demo

_Demo video coming soon: the 6-DOF arm doing pick-and-place over a wall in Gazebo, planned by MoveIt 2._


![Arm following waypoints under PID control](docs/arm_demo.gif)

## Motion-Control Laboratory

A two-link planar arm (link lengths 1.0 m and 0.7 m) driven by simulated motors that have inertia, friction and a constant gravity-like load.

| Module | What it does |
|---|---|
| `robot_model.py` | Arm geometry and joint limits |
| `kinematics.py` | Forward kinematics: joint angles to positions |
| `inverse_kinematics.py` | Analytic inverse kinematics with elbow-up/down solutions and reachability checks |
| `trajectory.py` | Quintic (5th-order) trajectories with zero velocity and acceleration at both ends |
| `joint_sim.py` | Motor dynamics: `J·a = τ − b·v + load` |
| `pid.py` | Vectorised PID with output limits and anti-windup |
| `tracking.py` | Runs a controller along a trajectory and reports max, RMS and final tracking error |
| `metrics.py` | Step-response metrics: rise time, overshoot, settling time, steady-state error |

### Results

**Controller comparison (shoulder joint, 3 s move, constant load):**

| Controller | Max error | RMS error | Final error |
|---|---|---|---|
| P (kp=20) | 0.193 rad | 0.092 rad | 0.026 rad (never settles) |
| PD (kp=60, kd=8) | 0.038 rad | 0.026 rad | 0.025 rad (held off by the load) |
| PID (kp=60, ki=100, kd=8) | 0.028 rad | 0.009 rad | 0.00001 rad |

**Tuning sweep:** 36 (kp, kd) combinations on a 1 rad step. The best gains with under 5% overshoot were kp=160, ki=100, kd=16, which gave a 0.16 s rise time and 3.2% overshoot. Full report: [results/tuning_report.md](results/tuning_report.md).

### 6-DOF arm and numerical IK

A 6-joint arm with the dimensions of a common industrial cobot (about 0.85 m reach), modelled with Denavit-Hartenberg parameters. Its inverse kinematics is solved numerically with damped least squares, which is how production robot software handles arms that have no simple formula.

| Module | What it does |
|---|---|
| `serial_arm.py` | DH-based forward kinematics for any serial arm, plus the geometric Jacobian |
| `numerical_ik.py` | Damped-least-squares IK for full 6-D poses (position and orientation), with joint limits and random restarts |

![6-DOF arm reaching a target pose](docs/six_dof_arm.png)

IK benchmark: see [results/ik_benchmark.md](results/ik_benchmark.md) for the success rate and solve times on random poses, from both a cold start and a warm start.

### Gazebo physics with ros2_control

The 6-DOF arm runs in Gazebo Harmonic, with gravity, link masses and joint friction, driven by the standard ROS 2 `ros2_control` stack (`joint_trajectory_controller`). The URDF is generated from the same DH table that the Python maths uses, and a test proves that the two agree.

A pick-and-place routine is planned with our numerical IK and quintic trajectories, sent as a standard `FollowJointTrajectory` action, and its tracking error is recorded from the controller.

```bash
ros2 launch ros/six_dof/gazebo.launch.py        # terminal 1
python3 ros/six_dof/send_trajectory.py          # terminal 2
```

Results: [results/gazebo_tracking.md](results/gazebo_tracking.md). A second CI workflow runs this whole simulation headless on every push.

### Custom C++ ros2_control controller

`ros/rmcl_controllers` is a ros2_control controller plugin written in C++17. It follows a joint trajectory by commanding motor **torques**, with one PID loop per joint running at 1 kHz. That means it has to hold the arm up against gravity by itself, with no position control from Gazebo to lean on.

- Real-time safe design: trajectories arrive through a `RealtimeBuffer`, state goes out through a `RealtimePublisher`, and nothing in the 1 kHz loop allocates memory.
- Cubic Hermite interpolation between waypoints, so the reference is continuous in both position and velocity.
- Anti-windup, integral clamping, torque limits, and zero torque on bad sensor data or on deactivation.
- The PID maths and the trajectory sampler are pure C++ with **gtest unit tests**, which CI builds and runs.

```bash
colcon build --base-paths ros && source install/setup.bash
ros2 launch ros/six_dof/gazebo.launch.py controller:=pid     # terminal 1
python3 ros/six_dof/send_trajectory.py --controller pid      # terminal 2
```

Results: [standard position controller](results/gazebo_tracking.md) compared with [our C++ torque controller](results/gazebo_tracking_pid_controller.md), on the same pick-and-place routine.

### MoveIt 2 motion planning around obstacles

A full MoveIt 2 setup for the 6-DOF arm (SRDF, kinematics, joint limits and controller mapping). It's configured by hand with no setup assistant, and it runs on top of the same Gazebo and ros2_control stack.

The demo puts a wall between the pick and place spots. Our straight-line joint path from the earlier steps would drive the forearm through the wall, and MoveIt confirms this by collision-checking states along that path. For each move, **our numerical IK chooses the joint goal**, MoveIt's OMPL planner finds a collision-free path to it, and ros2_control executes that path in Gazebo.

```bash
ros2 launch ros/six_dof/moveit/moveit.launch.py      # terminal 1: Gazebo + MoveIt + RViz
python3 ros/six_dof/moveit/obstacle_demo.py          # terminal 2
```

Results: [results/moveit_demo.md](results/moveit_demo.md). This also runs in CI on every push.

### Safety layer and fault injection

Every command goes through a **safety supervisor** before it can reach the arm, the same way an industrial robot's safety controller sits between programs and motors.

- **Before motion:** each trajectory is checked against soft joint limits, speed and acceleration limits, sudden jumps, NaN values, time ordering, and a minimum tool height above the table (using forward kinematics). Bad commands are rejected and never reach the motors.
- **During motion:** the supervisor watches the live controller state for over-speed, tracking error (for example a collision), NaN readings and missing data (a watchdog). Any fault triggers a controlled stop that brakes every joint together and then holds. The stop **latches** until a person calls `/safety/reset`, which is only allowed once the arm is still.
- The rules are pure Python with unit tests (`src/motion_control/safety.py`).

**Fault-injection campaign:** 8 scenarios on the live Gazebo arm, run in CI on every push. They cover a valid move, a joint-limit violation, an over-speed command, NaN in a command, the tool going below the table, a sensor dropout, an emergency stop mid-move, and a surprise collision with a box. Results: [results/fault_injection.md](results/fault_injection.md).

```bash
ros2 launch ros/six_dof/safety/safety.launch.py     # terminal 1
python3 ros/six_dof/safety/fault_injection.py       # terminal 2
```

## Run it yourself

```bash
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
pip install -e ".[dev]"

python -m pytest                        # run all tests
python scripts/compare_pid.py           # P vs PD vs PID plot
python experiments/tuning_sweep.py      # tuning experiment + report
python scripts/animate_arm.py           # docs/arm_demo.gif
python scripts/plot_six_dof.py          # 3D arm picture
python experiments/ik_benchmark.py      # IK benchmark report
python experiments/robustness.py        # noise and payload experiment
python experiments/fault_tolerance.py   # fault severity sweeps (Verification Platform)
python experiments/build_report.py      # docs/LAB_REPORT.md from all results
python scripts/animate_arm.py --kp 20 --ki 0 --kd 0 --out wobbly.gif   # try your own gains
```

## Fleet Management System

A fleet of warehouse robots on a grid map: shelves, charging docks and drop-off stations, with each cell one square metre of floor.

| Module | What it does |
|---|---|
| `fleet/warehouse.py` | The warehouse map, loaded from a readable text layout, with chargers, drop-offs and shelf pick points |
| `fleet/planner.py` | A* shortest-path search with a Manhattan heuristic, with Dijkstra as the baseline |
| `fleet/robot.py` | One robot: position, route, state (idle, moving, charging, stranded) and a battery model |
| `fleet/simulator.py` | Tick-based fleet simulator: one charger per robot, event log, and two battery policies |
| `fleet/jobs.py` | Orders (pick at a shelf, deliver to a drop-off) arriving at random times, with timestamps for every stage |
| `fleet/allocation.py` | Three ways to pair jobs with robots: first-free, greedy nearest, and optimal (Hungarian algorithm) |
| `fleet/manager.py` | The fleet manager: queues orders, assigns robots, tracks each job to delivery, reports KPIs |
| `fleet/traffic.py` | Traffic control: a space-time reservation table and a planner that waits or detours so robots never collide |
| `fleet/faults.py` | Random robot breakdowns (MTBF and repair time) for fault-injection experiments |

![Four robots doing errands and charging](docs/fleet_demo.gif)

![A* vs Dijkstra on the warehouse map](docs/fleet_planner.png)

**Planner benchmark** (500 random routes): both planners always find a shortest path, but A* searches far fewer cells. See [results/planner_benchmark.md](results/planner_benchmark.md).

```bash
python scripts/plot_warehouse.py         # docs/fleet_planner.png
python experiments/planner_benchmark.py  # A* vs Dijkstra report
python scripts/animate_fleet.py          # docs/fleet_demo.gif
python experiments/battery_policy.py     # battery policy experiment
python experiments/allocation.py         # task allocation experiment
python experiments/traffic.py            # traffic control experiment
python scripts/animate_traffic.py        # docs/fleet_traffic.gif
python experiments/failures.py           # breakdown and recovery experiment
python experiments/fleet_sizing.py       # fleet sizing experiment (about 3 minutes)
python experiments/build_fleet_report.py # docs/FLEET_REPORT.md from all fleet results
```

**Battery policy experiment:** when should a robot stop working and go to charge? A *naive* rule (work until the battery drops below a threshold) strands robots unless it keeps a large 25% margin. An *energy-aware* rule (only accept an errand if the robot can still reach a charger afterwards) never stranded a robot at any setting, and got more work done. See [results/battery_policy.md](results/battery_policy.md).

![Battery policy results](results/battery_policy.png)

**Task allocation experiment:** which robot should take which order? At light load it barely matters. When the fleet is overloaded, optimal assignment (the Hungarian algorithm) delivers clearly more orders than first-free, because it wastes less driving to reach the shelves. It also shows the trade-off: pure distance-optimal assignment can leave far-away orders waiting a long time. See [results/allocation.md](results/allocation.md).

![Task allocation results](results/allocation.png)

**Traffic control experiment:** robots book every cell of their route for the exact second they'll be there, and a space-time A* planner finds routes that wait or detour around other robots' bookings (prioritised planning). Without it, 8 robots would collide hundreds of times an hour. With it, there are zero collisions, for a few percent of throughput. It also shows that past 6 robots the drop-off stations, not the robots, limit throughput. See [results/traffic.md](results/traffic.md).

![Six robots with reservation-based traffic control](docs/fleet_traffic.gif)

![Traffic control results](results/traffic.png)

**Breakdown and recovery experiment:** robots break down at random and freeze where they stand. Every robot sends a heartbeat once a second, and a watchdog reports any robot that goes silent. The manager then recovers: it replaces the broken robot's stale route bookings, re-plans every robot that was about to drive through it, and hands its order to another robot. Without recovery, breakdowns cause regular collisions. With it, almost none are left, and the ones that remain happen in the second before anything could notice, which is the gap a robot's own safety sensors cover. See [results/failures.md](results/failures.md).

![Breakdown and recovery results](results/failures.png)

**Fleet sizing experiment:** how many robots does the warehouse need? Under heavy demand, throughput stops growing early with 2 drop-off stations, because robots queue to hand over their items. Too many robots even cause gridlock. With 4 stations the same floor delivers far more. Fixing the bottleneck beats buying robots. See [results/fleet_sizing.md](results/fleet_sizing.md).

![Fleet sizing results](results/fleet_sizing.png)

### Live in ROS 2 with RViz

The same fleet manager runs as a ROS 2 node, in real time (or faster), using standard message types: the floor as a `nav_msgs/OccupancyGrid`, robots, booked routes, loads and stations as `visualization_msgs/MarkerArray`, and a JSON status on `/fleet/status`. You can break robots and add orders while it runs. A [launch test](ros/test/test_fleet_launch.py) in CI starts it headless, breaks a robot and adds a burst of orders over ROS, and checks every status message for collisions.

```bash
ros2 launch ros/fleet/fleet.launch.py                                    # terminal 1: fleet + RViz
ros2 topic pub --once /fleet/breakdown std_msgs/msg/Int32 "{data: 2}"     # terminal 2: break robot 2
ros2 topic pub --once /fleet/add_orders std_msgs/msg/Int32 "{data: 20}"   # a rush of 20 orders
ros2 topic echo /fleet/status                                            # live status
ros2 launch ros/fleet/fleet.launch.py robots:=8 drop_offs:=4 speed:=8.0  # bigger fleet, faster
```

![The live fleet in RViz](docs/fleet_rviz.png)

Robot colours in RViz: blue = driving, orange with a yellow box = carrying an item, green = charging, red = broken, grey = idle. The line in front of each robot is its booked route.

### C++ planner core

The route planners (grid A*, the reservation table and space-time A*) are also written in C++17 and called from Python through pybind11 bindings. The C++ version gives exactly the same answers as the Python one, which tests check route by route and across a whole simulation, so any experiment can switch with `backend="cpp"`. It has its own C++ unit tests (ctest), and CI builds and tests it on every push. See [results/cpp_benchmark.md](results/cpp_benchmark.md) for the speed-up.

```bash
cmake -S cpp/fleet_core -B build/fleet_core -Dpybind11_DIR=$(python -m pybind11 --cmakedir) -DPython_EXECUTABLE=$(which python)
cmake --build build/fleet_core -j          # writes src/fleet/fleet_core*.so
ctest --test-dir build/fleet_core          # C++ unit tests
python experiments/cpp_benchmark.py        # C++ vs Python
```

## Verification Platform

**[Open the live verification dashboard](https://derri10k.github.io/robotics-portfolio/)**, rebuilt by CI on every push.

The third project tests the first two automatically. Each test is a **scenario**: a short YAML file that sets up the arm or the fleet, injects faults on purpose, and lists the **requirements** that must hold in every run, such as `collisions == 0` or `final_error_deg <= 0.1`. The runner executes each scenario over several random seeds, checks every requirement and writes a [verification report](results/verification.md). CI runs every scenario on each push and fails the build if any scenario behaves differently than expected.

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

Some scenarios are **negative tests** (`expect: fail`): situations that should break a requirement, such as eight robots with no traffic control, or a PD controller holding a heavy payload. They prove the checks really catch problems instead of passing everything.

| Module | What it does |
|---|---|
| `verify/scenario.py` | Loads and validates scenario files, and parses requirements like `p95_wait_s <= 120` |
| `verify/adapters.py` | Runs the arm or the fleet once with given parameters, faults and seed, and returns its metrics |
| `verify/runner.py` | Runs every seed, checks each requirement, decides PASS or FAIL and writes the Markdown and JSON reports |
| `verify/trace.py` | Builds the requirements traceability matrix: links each system requirement to the scenarios and tests that prove it |
| `verify/faults.py` | The fault-injection library: 11 faults for the arm and the fleet, each with documented parameters and an optional time window |
| `verify/sweep.py` | Severity sweeps: turns one fault up step by step to find where a requirement breaks |
| `verify/montecarlo.py` | Monte Carlo campaigns: hundreds of runs under random conditions, judged with confidence bounds |
| `verify/baseline.py` | Regression baselines: compares every metric with the last accepted version and fails CI if one got worse |
| `verify/dashboard.py` | The verification dashboard: every result on one self-contained web page |
| `verify/__main__.py` | Command line, with exit codes for CI |

```bash
python -m verify list scenarios/    # what will run
python -m verify run scenarios/     # run them all and write results/verification.md
python -m verify trace              # write the traceability matrix (after pytest and the scenarios)
python -m verify faults             # list the faults that can be injected
python -m verify campaign campaigns/   # Monte Carlo campaigns (about 1 minute)
python -m verify baseline check       # has any metric got worse than the accepted baseline?
python -m verify dashboard            # every result on one web page: results/dashboard/index.html
python -m verify sweep scenarios/arm_control_delay.yaml --fault control_delay --param delay_ms --values 0,10,20
```

### Fault injection and tolerance limits

The [fault catalogue](docs/FAULT_CATALOG.md) has 11 faults that scenarios can inject. For the arm, they cover sensors (noise, a calibration offset, a frozen reading, a one-off spike), actuators (weak motors, a motor cutting out), timing (late torque commands) and the environment (a heavier payload, even one picked up mid-move). For the fleet, they cover random or planned robot breakdowns and surges in demand. Arm faults can be given a start time and a duration, so a short glitch can be tested as well as a permanent fault.

A **severity sweep** turns one fault up step by step until a requirement breaks. This shows how much margin the system has, beyond a simple pass or fail:

![Requirement usage as each fault gets worse](results/fault_tolerance.png)

Some of the limits found: the arm tolerates up to 16 ms of control latency and then goes unstable at 18 ms. It rides through a 20 ms sensor freeze, carries up to 3 times its normal payload, and still settles with motors at 30% strength. The fleet keeps up with robots breaking down every 15 minutes on average, and recovers from a 10-minute surge at double demand. Full results: [results/fault_tolerance.md](results/fault_tolerance.md).

### Requirements traceability

The [system requirements](requirements/system_requirements.yaml) say what the arm and the fleet must do, such as *FLT-SAF-01: robots never collide under traffic control*. Each one lists its evidence: the scenarios and unit tests that prove it. `python -m verify trace` reads the latest scenario and test results and writes the [traceability matrix](docs/TRACEABILITY.md), which shows, for every requirement, whether it is **VERIFIED** (all its evidence passed), **FAILED**, **INCOMPLETE** (a linked test was renamed or skipped) or **NOT COVERED**. CI builds the matrix on every push and fails if any *must* requirement is not verified. Unit tests also check that every linked test exists and that every scenario verifies at least one requirement.

### Monte Carlo campaigns

One scenario tests one situation. A **campaign** runs the system hundreds of times under random conditions, such as random goals and payloads for the arm, or random demand and breakdowns for the fleet. It then judges the results with statistics. A target like `success_rate >= 0.95` passes only if the cautious end of its confidence bound meets it. In other words, *we are 95% sure the true success rate is at least 95%*. With no failures, that takes at least 59 runs. Each failure pushes the number up, so campaigns here use 100 to 200 runs.

![Campaign results](results/montecarlo.png)

Four campaigns, 700 runs in all, run on every push:
- **Arm:** 200 out of 200 random moves succeeded.
- **Fleet:** 197 out of 200 random working hours succeeded, and so did every random rush hour with four drop-off stations.
- **Negative campaign:** the same rush hour with two stations succeeded only 1% of the time. This shows the statistics can tell a good layout from a weak one.

Details: [results/montecarlo.md](results/montecarlo.md).

### Regression baselines

Requirements say what is good enough. But a change can make the arm track 30% worse, or the fleet deliver fewer orders, and still pass every requirement. A **regression baseline** catches that kind of quiet decline. [baselines/metrics.json](baselines/metrics.json) stores 85 numbers from the last accepted version: the tracking errors and torques from every arm scenario, the throughput, waits and collisions from every fleet scenario, and the estimates from every campaign. On each push, CI compares the new results with them, metric by metric.

[baselines/policy.yaml](baselines/policy.yaml) says, for each metric, which way is better and how much change counts as noise. For example, tracking error may rise by 5%, but collisions may not rise at all. If anything gets worse beyond its tolerance, the build goes red and [the regression report](results/regression.md) lists exactly which numbers moved. A test shows this working: halving the arm's proportional gain still passes the scenario's requirements, but the baseline check fails.

When a change is worse on purpose, such as a safer but slower planner, accept it and commit the new baseline. The diff then shows reviewers exactly what was traded away.

```bash
python -m verify baseline check    # compare the latest results with the baseline
python -m verify baseline update   # accept the latest results as the new baseline
```

### Verification dashboard

The [verification dashboard](https://derri10k.github.io/robotics-portfolio/) puts every result on one page: a verdict for the commit, the status of all 27 requirements with their evidence, every scenario with a bar showing how much of each limit it used, each Monte Carlo target drawn as an estimate with its confidence range against the target line, the regression check, and the fault tolerance limits. CI builds it on every push and publishes it with GitHub Pages, even when something fails, so the page always shows the latest state, red or green. It is one self-contained HTML file, with no internet or JavaScript libraries needed, and it follows the system's light or dark mode. It is also saved with each CI run as part of the `verification-report` download.

```bash
python -m verify dashboard   # then open results/dashboard/index.html in a browser
```

### ROS 2 launch tests

The scenarios test the Python code directly. [Launch tests](ros/test/) test the real system as ROS sees it. Each one starts a launch file in a clean ROS 2 Jazzy container, then drives the nodes only through ROS topics and TF, exactly as another robot program would:

- **Arm:** joint states stream at about 50 Hz. A target sent on `/target_point` is reached to within 2 mm, checked through TF. An unreachable target is refused, and the arm holds still and keeps working.
- **Fleet:** the map reaches late subscribers, orders get delivered, and a breakdown sent over ROS is handled while the other robots keep delivering. A burst of 30 orders is worked off, and a bad robot id doesn't crash the node. There are no collisions in any status message.
- **Both:** every process shuts down cleanly.

```bash
source /opt/ros/jazzy/setup.bash
launch_test ros/test/test_arm_launch.py
launch_test ros/test/test_fleet_launch.py
```

### Property-based testing

Example tests check a few hand-picked cases. [Property-based tests](tests/test_properties.py) state a rule that must hold for **every** input, and the [Hypothesis](https://hypothesis.readthedocs.io) library tries hundreds of random inputs to break it. For example: "on any random warehouse map, routes booked through the reservation table never collide", or "any fleet, up to full capacity, never runs a battery flat".

There are 18 properties across the arm, the fleet and the verification tools. They found **7 real bugs**, including a cache that mixed up warehouse maps, a robot that stopped off its booked route and got driven into, and robots running flat after long detours. All were fixed. In 3,000 random fleets, safety failures fell from 12 to 2, and the 2 left are a documented rare case. Full write-up: [docs/PROPERTY_TESTING.md](docs/PROPERTY_TESTING.md).

```bash
python -m pytest tests/test_properties.py                               # 50 examples per property
HYPOTHESIS_PROFILE=thorough python -m pytest tests/test_properties.py   # 2,000 fresh random examples
```

## Project layout

```
src/motion_control/   the motion-control package
src/fleet/            the fleet management package
src/verify/           the verification platform
scenarios/            verification scenarios (YAML)
campaigns/            Monte Carlo campaigns (YAML)
baselines/            accepted metrics and the regression policy
requirements/         system requirements with their evidence (YAML)
tests/                pytest test suite
ros/                  ROS 2 nodes, launch files, the C++ controller, Gazebo and MoveIt (ros/test: launch tests)
scripts/              plots and animations
experiments/          tuning experiments
results/              experiment outputs (CSV, plots, reports)
docs/                 the three technical reports, and images for this README
```

## Roadmap

- [x] Forward and inverse kinematics
- [x] Trajectory planning
- [x] PID control with a motor simulation
- [x] Evaluation metrics and a tuning experiment
- [x] 6-DOF arm with numerical IK
- [x] ROS 2 wrapper with RViz visualisation (`ros2 launch ros/arm.launch.py`)
- [x] C++ ros2_control controller (PID torque control)
- [x] Gazebo simulation with ros2_control
- [x] MoveIt 2 obstacle-aware planning
- [x] Safety layer: limits, command validation, safe-stop, fault injection
- [x] Lab report with robustness experiment
- [x] Fleet Management System
  - [x] Warehouse map and A* path planning
  - [x] Robot simulator with battery model
  - [x] Job queue and task allocation
  - [x] Multi-robot conflict avoidance (space-time planning)
  - [x] Failure detection and recovery
  - [x] Fleet experiments: throughput vs fleet size, and the fleet report
  - [x] ROS 2 fleet manager with RViz
  - [x] C++ planner core with Python bindings
- [x] Verification Platform with CI
  - [x] Scenario files, requirement checks and a test runner with reports
  - [x] Requirements traceability matrix
  - [x] Fault-injection library for the arm and the fleet
  - [x] Property-based testing (Hypothesis)
  - [x] Monte Carlo campaigns with confidence intervals
  - [x] Regression baselines in CI
  - [x] HTML verification dashboard
  - [x] ROS 2 launch tests and final wrap-up
