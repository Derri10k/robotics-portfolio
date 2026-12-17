# Verification Platform: Technical Report

The third project of this portfolio. It verifies the first two, the robot arm of the [Motion-Control Laboratory](LAB_REPORT.md) and the warehouse robots of the [Fleet Management System](FLEET_REPORT.md), automatically, on every push.

**[Live verification dashboard](https://derri10k.github.io/robotics-portfolio/)**: the latest results for every requirement, scenario and campaign, rebuilt by CI.

## Summary

- **27 system requirements**, 22 of them *must*, are each linked to the evidence that proves them. CI fails if any *must* requirement is not verified. All 27 are verified.
- **19 scenarios** run the arm and the fleet under set conditions and faults. 5 are negative tests that must fail, which proves the checks can catch real problems.
- **11 injectable faults**, such as sensor noise, control latency, motor cut-outs, robot breakdowns and demand surges. Severity sweeps found where each one breaks the system. For example, the arm is stable up to 16 ms of control latency and goes unstable at 18 ms.
- **18 property-based tests** tried thousands of random inputs and found **7 real bugs**, all fixed. In 3,000 random fleets, safety failures fell from 12 to 2.
- **4 Monte Carlo campaigns** run 700 randomised runs per push. Each is judged with confidence bounds, so a pass means *we are 95% sure*, not *it passed once*.
- **85 performance metrics** are compared with an accepted baseline. A change that makes any of them worse turns CI red, even if every requirement still passes.
- **ROS 2 launch tests** start the real nodes, then drive and check them over ROS topics.
- **254 unit and property tests** cover the Python packages, plus C++ unit tests for the controller and the planner core.

## 1. How it fits together

```mermaid
flowchart LR
    R[System requirements<br/>YAML] --> T[Traceability matrix]
    S[Scenarios<br/>YAML] --> RUN[Scenario runner]
    F[Fault library] --> RUN
    C[Campaigns<br/>YAML] --> MC[Monte Carlo engine]
    F --> MC
    RUN --> A[Adapters: arm and fleet]
    MC --> A
    RUN --> T
    MC --> T
    P[pytest: unit + property tests] --> T
    RUN --> B[Regression check]
    MC --> B
    BL[Accepted baseline] --> B
    T --> D[Dashboard]
    B --> D
    RUN --> D
    MC --> D
    D --> GH[GitHub Pages]
```

Everything is plain data that can be reviewed in a pull request: requirements, scenarios, campaigns, the baseline and its policy are all YAML or JSON files. The tools are a small Python package, `verify`, with one command per job:

| Command | What it does | Fails CI when |
|---|---|---|
| `python -m verify run scenarios/` | runs every scenario over its seeds | a scenario behaves differently than expected |
| `python -m verify campaign campaigns/` | runs the Monte Carlo campaigns | a target's confidence bound misses it |
| `python -m verify trace` | builds the [traceability matrix](TRACEABILITY.md) | a *must* requirement is not verified |
| `python -m verify baseline check` | compares 85 metrics with the baseline | any metric got worse beyond its tolerance |
| `python -m verify dashboard` | writes the HTML dashboard | never: it shows the failures instead |
| `python -m verify sweep ...` | turns one fault up until something breaks | (an experiment, not a gate) |

## 2. Layers of testing

Each layer catches a different kind of problem, and none of them is enough on its own.

| Layer | Question it answers | Size | Where |
|---|---|---|---|
| Unit tests | Does each function do what it says? | 236 tests | `tests/` |
| Property-based tests | Does a rule hold for *every* input, not just the examples I thought of? | 18 properties, 300 random inputs each in CI | [tests/test_properties.py](../tests/test_properties.py) |
| Scenarios | Does the whole system meet its requirements in a given situation, including faults? | 19 scenarios, 1 to 5 seeds each | [scenarios/](../scenarios) |
| Monte Carlo campaigns | Does it meet them *reliably*, across a realistic spread of conditions? | 4 campaigns, 700 runs | [campaigns/](../campaigns) |
| Regression baselines | Did anything get quietly worse? | 85 metrics | [baselines/](../baselines) |
| ROS 2 launch tests | Does the real system work end to end over ROS? | 10 tests and 2 shutdown checks | [ros/test/](../ros/test) |
| Simulation in Gazebo | Do the controllers work with real physics and MoveIt? | 3 CI jobs | [gazebo-sim.yml](../.github/workflows/gazebo-sim.yml) |

## 3. Results

### Requirements

All 27 requirements are **VERIFIED** ([matrix](TRACEABILITY.md)). They cover the arm's kinematics, trajectory, tracking, torque limits, robustness, timing, safety and reliability, and the fleet's navigation, collision safety, batteries, throughput, allocation, recovery and the C++ core. Two requirements cover the verification tools themselves: bad test files are rejected clearly (VER-INP-01), and performance never gets quietly worse (VER-REG-01).

### Fault tolerance

Severity sweeps turned each fault up step by step until a requirement broke ([full results](../results/fault_tolerance.md)):

| Fault | Tolerated up to | Breaks at |
|---|---|---|
| Control latency | 16 ms | 18 ms (unstable) |
| Encoder noise | 0.0075 rad | 0.01 rad |
| Sensor freeze | 20 ms | 30 ms |
| Motor cut-out | 0.1 s | 0.15 s |
| Payload | 3 x normal | 4 x normal |
| Motor strength | 30% of normal | 20% of normal |
| Robot breakdowns | one every 15 min per robot (MTBF 900 s) | MTBF 600 s |
| Demand surge for 10 min | 2 x demand | 2.5 x demand |

### Bugs found by property-based testing

Seven bugs were found and fixed ([write-up](PROPERTY_TESTING.md)). The most serious: a cache that mixed up warehouse maps, and a robot that stopped off its booked route and was driven into. Two parsers also crashed on wrongly typed input. In 3,000 random fleets, safety failures fell from 12 to 2. The remaining 2 are a documented rare case under very frequent breakdowns.

### Monte Carlo campaigns

[Full results](../results/montecarlo.md).

| Campaign | Runs | Succeeded | Verdict |
|---|---|---|---|
| Arm: random moves, payloads and sensor noise | 200 | 200 | PASS |
| Fleet: random hours of a working day | 200 | 197 | PASS |
| Fleet: rush hour with 4 drop-off stations | 200 | 200 | PASS |
| Fleet: rush hour with 2 drop-off stations (negative) | 100 | 1 | FAIL, as expected |

The negative campaign shows that the statistics can tell a good warehouse layout from a weak one.

### ROS 2 launch tests

These start the real launch files in a clean ROS 2 Jazzy container. They talk to the nodes only through ROS topics and TF, exactly as another robot program would:

- **Arm:** joint states stream at about 50 Hz. A target sent on `/target_point` is reached to within 2 mm, checked through TF, and tracking error stays under 5 cm during the move. An unreachable target is refused, and the arm holds still and keeps working afterwards.
- **Fleet:** the map reaches late subscribers. The fleet delivers orders. A breakdown sent over ROS is handled, and the other robots keep delivering. A burst of 30 orders is queued and then worked off. A bad robot id doesn't crash the node. Across every status message received, there are no collisions, no flat batteries, and time never goes backwards.
- **Both:** every process shuts down cleanly.

## 4. Continuous integration

Every push to `main` runs 10 jobs across two workflows:

| Job | What it checks |
|---|---|
| Lint | ruff style and lint rules |
| Tests | unit and property tests with coverage, plus the C++ planner core and its tests |
| Scenario verification | scenarios, campaigns, traceability, the regression check, and the dashboard |
| Dashboard | publishes the dashboard to GitHub Pages, even when something failed |
| ROS 2 arm launch test | the arm launch tests in `ros:jazzy-ros-base` |
| ROS 2 fleet launch test | the fleet launch tests in `ros:jazzy-ros-base` |
| C++ controller | builds the ros2_control PID controller plugin and runs its tests |
| Gazebo, MoveIt, safety | physics simulation, motion planning around an obstacle, and safe-stop under faults |

Every report is saved with each CI run and shown on the run's summary page.

## 5. Design decisions

- **Seeded and repeatable.** Every random choice comes from a seed, so a failure on CI can be replayed exactly on a laptop. The baseline numbers match exactly between my machine and GitHub's.
- **Negative tests.** A checker that never fails proves nothing. Each kind of check has at least one case that must fail.
- **Statistics, not anecdotes.** Reliability targets are judged by the cautious end of a one-sided confidence bound, so 59 runs is the minimum to claim 95% success with 95% confidence.
- **Plain files for everything reviewable.** Changing a requirement, a tolerance or the baseline shows up as a readable diff.
- **The dashboard is always published.** A red build still publishes, because the page is most useful exactly when something is broken.

## 6. Limitations and next steps

- The arm and fleet are simulations. The same scenarios could drive a real robot through ROS, which the launch tests already use, but this has not been tried on hardware.
- The launch tests run in CI's ROS jobs and are not yet counted as evidence in the traceability matrix, which is built in a separate job without ROS.
- Under very frequent breakdowns (MTBF under 20 minutes at high load), the fleet can still have rare collisions. This is documented and excluded from the safety property.
- The tolerances in the regression policy were set by judgement. With more history, they could be set from the measured run-to-run spread.
