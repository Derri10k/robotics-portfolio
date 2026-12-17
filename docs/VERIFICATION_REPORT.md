# Verification Platform: Technical Report

This report describes how the Motion-Control Laboratory ([LAB_REPORT.md](LAB_REPORT.md)) and the Fleet Management System ([FLEET_REPORT.md](FLEET_REPORT.md)) are verified, and summarises the results. Current results for the latest commit are on the [verification dashboard](https://derri10k.github.io/robotics-portfolio/).

## Summary

| Measure | Value |
|---|---|
| System requirements | 27 (21 must, 6 should), all verified |
| Scenarios | 19, including 5 negative tests |
| Injectable faults | 11 |
| Property-based tests | 18 properties, 7 bugs found and fixed |
| Monte Carlo campaigns | 4 campaigns, 700 runs per push |
| Regression baselines | 85 tracked metrics |
| Unit and property tests | 254 (Python), plus gtest and ctest suites for the C++ code |
| ROS 2 launch tests | 10 behavioural checks and 2 shutdown checks |

## 1. Architecture

```mermaid
flowchart LR
    R[Requirements] --> T[Traceability]
    S[Scenarios] --> RUN[Scenario runner]
    C[Campaigns] --> MC[Monte Carlo engine]
    F[Fault library] --> RUN
    F --> MC
    RUN --> A[System adapters]
    MC --> A
    P[pytest JUnit results] --> T
    RUN --> T
    MC --> T
    RUN --> B[Regression check]
    MC --> B
    BL[Baseline] --> B
    T --> D[Dashboard]
    B --> D
```

Requirements, scenarios, campaigns, the baseline and its tolerance policy are stored as YAML or JSON, so every change to them can be reviewed as a diff. The `verify` package provides one command per stage:

| Command | Function | CI gate |
|---|---|---|
| `verify run` | Runs scenarios over their seeds | Fails if any scenario's outcome differs from its expectation |
| `verify campaign` | Runs Monte Carlo campaigns | Fails if a target's confidence bound does not meet it |
| `verify trace` | Builds the [traceability matrix](TRACEABILITY.md) | Fails if a *must* requirement is not verified |
| `verify baseline check` | Compares metrics with the baseline | Fails if a metric degrades beyond its tolerance |
| `verify dashboard` | Writes the HTML dashboard | None. The dashboard is published even when other gates fail. |
| `verify sweep` | Increases one fault's severity until a requirement fails | None (analysis tool) |

## 2. Test levels

| Level | Purpose | Location |
|---|---|---|
| Unit tests | Function-level correctness | `tests/` |
| Property-based tests | Invariants over generated inputs; 300 examples per property in CI | `tests/test_properties.py` |
| Scenarios | System behaviour under defined conditions and faults | `scenarios/` |
| Monte Carlo campaigns | Reliability across randomised conditions, with statistical confidence | `campaigns/` |
| Regression baselines | Detection of performance degradation within requirement limits | `baselines/` |
| Launch tests | End-to-end behaviour of the ROS 2 nodes through topics and TF | `ros/test/` |
| Gazebo integration | Controllers, MoveIt and the safety supervisor with physics simulation | `.github/workflows/gazebo-sim.yml` |

## 3. Results

### 3.1 Requirements

All 27 requirements are verified. The arm requirements cover kinematics, trajectories, tracking accuracy, torque limits, robustness, latency, safety and reliability. The fleet requirements cover navigation, collision avoidance, energy, throughput, allocation, recovery and the equivalence of the C++ core. Two further requirements apply to the tooling itself: malformed input files must be rejected with a clear error (VER-INP-01), and performance must not regress silently (VER-REG-01).

### 3.2 Fault tolerance

Each fault was swept in steps until a requirement failed ([full results](../results/fault_tolerance.md)).

| Fault | Tolerated | Fails at |
|---|---|---|
| Control latency | 16 ms | 18 ms (unstable) |
| Encoder noise | 0.0075 rad | 0.01 rad |
| Sensor freeze | 20 ms | 30 ms |
| Motor cut-out | 0.1 s | 0.15 s |
| Payload | 3x nominal | 4x nominal |
| Motor strength | 30% of nominal | 20% of nominal |
| Robot breakdowns | MTBF 900 s per robot | MTBF 600 s |
| Demand surge (10 min) | 2x demand | 2.5x demand |

### 3.3 Property-based testing

Property-based testing found seven defects, described in [PROPERTY_TESTING.md](PROPERTY_TESTING.md). The two most serious were a distance cache keyed on object identity, which could return results for the wrong map, and a robot that could stop outside its reserved route and be hit by another robot. Across the same 3,000 random fleets, safety violations fell from 12 before the fixes to 2 after. The two remaining cases are a documented limitation under very frequent breakdowns.

### 3.4 Monte Carlo campaigns

| Campaign | Runs | Successes | Verdict |
|---|---|---|---|
| Arm: random moves, payloads and sensor noise | 200 | 200 | Pass |
| Fleet: random hours of a working day | 200 | 197 | Pass |
| Fleet: rush hour, 4 drop-off stations | 200 | 200 | Pass |
| Fleet: rush hour, 2 drop-off stations (negative) | 100 | 1 | Fail, as expected |

Targets are judged by the lower end of a one-sided 95% confidence bound (Clopper-Pearson for success rates, Student t for means, bootstrap for 95th percentiles). Claiming a 95% success rate with 95% confidence requires at least 59 runs without a failure. The negative campaign confirms that the method separates an adequate layout from an inadequate one ([details](../results/montecarlo.md)).

### 3.5 Launch tests

The launch tests start the production launch files in a `ros:jazzy-ros-base` container and interact with the nodes only through ROS interfaces.

| Suite | Checks |
|---|---|
| Arm | `/joint_states` is published at about 50 Hz. A target on `/target_point` is reached within 2 mm, measured through TF. Tracking error stays below 5 cm. An unreachable target is rejected without motion, and the node continues to accept targets. |
| Fleet | The latched map is received by a late subscriber. Orders are delivered. A breakdown injected over ROS is handled and delivery continues. A burst of 30 orders is processed. An invalid robot id is ignored. No status message reports a collision, a flat battery or time moving backwards. |
| Both | All processes exit with code 0 on shutdown. |

## 4. Continuous integration

| Workflow | Job | Content |
|---|---|---|
| CI | Lint | ruff |
| CI | Tests | Unit and property tests with coverage, C++ planner core build and tests |
| CI | Scenario verification | Scenarios, campaigns, traceability, regression check, dashboard |
| CI | Dashboard | Deployment to GitHub Pages |
| CI | ROS 2 arm launch test | Arm launch test |
| CI | ROS 2 fleet launch test | Fleet launch test |
| CI | C++ controller | colcon build and tests of the ros2_control plugin |
| Gazebo simulation | Gazebo, MoveIt, safety | Physics-based tracking, obstacle-aware planning and fault injection |

Reports are attached to each run as artifacts and written to the job summary.

## 5. Design decisions

- **Determinism.** All randomness is seeded. Results are identical between a local machine and CI, so a failure can be reproduced exactly.
- **Negative tests.** Each type of check includes at least one case that is expected to fail, which shows that the check can detect a violation.
- **Statistical acceptance.** Reliability targets are accepted on confidence bounds rather than on observed rates.
- **Reviewable data.** Requirements, tolerances and baselines are text files, so changes to them go through code review.
- **Always publish.** The dashboard is deployed on failing builds as well, because those are the builds where it is most needed.

## 6. Limitations

- Both systems are simulations. The launch tests exercise the ROS interfaces that hardware would use, but nothing has been run on a physical robot.
- The launch tests run in separate CI jobs and are not yet included as evidence in the traceability matrix.
- At high load with very frequent breakdowns (MTBF below 20 minutes), rare collisions can still occur. The breakdown property is scoped to exclude this case.
- Regression tolerances were set by engineering judgement. With a longer history, they could be derived from measured run-to-run variation.
