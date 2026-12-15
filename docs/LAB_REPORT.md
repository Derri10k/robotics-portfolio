# Robot Motion-Control Laboratory: Lab Report

_Generated 2026-12-15 by `experiments/build_report.py` from the files in `results/`._

## Summary

A robot-arm motion-control stack built from first principles and then integrated with the standard ROS 2 tools: kinematics, trajectory planning, PID control, a custom C++ ros2_control controller, MoveIt 2 planning, Gazebo physics, and a safety layer verified by fault injection. Every result below is reproducible from this repository, and most of it is re-run automatically in CI.

**Key results**

- **Numerical IK (6-DOF):** 99.7 % success, 0.80 ms median solve time (warm start).
- **PID tuning:** best gains kp = 160, ki = 100, kd = 16, rise time 0.163 s, overshoot 3.18 %.
- **Gazebo tracking, standard position controller:** worst joint error 0.46 deg.
- **Gazebo tracking, our C++ torque controller:** worst joint error 1.71 deg, peak torque 44.20 N·m.
- **MoveIt 2 around a wall:** 7 of 7 moves planned and executed; the naive path had 10 of 41 states in collision.
- **Fault injection:** 8 of 8 scenarios passed.

## 1. System architecture

```mermaid
flowchart LR
    subgraph Python["motion_control (pure Python, unit-tested)"]
        K[Kinematics<br/>FK, IK, Jacobian] --> T[Trajectory planner<br/>quintic]
        S[Safety rules<br/>validation + monitor]
    end
    P[Task script<br/>pick-and-place] --> K
    P --> M[MoveIt 2<br/>OMPL planning]
    T --> SUP[Safety supervisor<br/>ROS 2 node]
    S --> SUP
    SUP --> C[C++ PID torque controller<br/>ros2_control plugin, 1 kHz]
    M --> J[joint_trajectory_controller]
    C --> G[(Gazebo physics)]
    J --> G
    G -->|joint states| C
    G -->|joint states| SUP
```

The core maths lives in a plain Python package with no ROS dependency, so it can be unit-tested in milliseconds. ROS 2 nodes wrap it. The URDF is generated from the same DH table the maths uses, and a test proves that the two agree.

## 2. Methods

- **Kinematics:** forward kinematics from Denavit-Hartenberg parameters. Inverse kinematics is closed-form for the 2-link arm and damped least squares (Levenberg-Marquardt) for the 6-DOF arm, with random restarts.
- **Trajectories:** quintic polynomials, so velocity and acceleration are zero at both ends, with no jerk spikes. Our C++ controller uses cubic Hermite interpolation between waypoints.
- **Control:** PID with anti-windup, integral clamping and output limits, implemented in both Python (analysis) and C++ (real-time ros2_control plugin at 1 kHz, commanding joint torques).
- **Simulation:** a 2-link motor model (inertia, friction, gravity-like load) for fast experiments, and Gazebo Harmonic with a 6-DOF arm of realistic link masses for integration tests.
- **Planning:** MoveIt 2 with OMPL, configured by hand (SRDF, kinematics, limits, controller mapping).
- **Safety:** pre-motion validation (limits, speed, acceleration, jumps, NaN, tool height) and runtime monitoring (over-speed, tracking error, NaN, watchdog), with a latched, controlled safe stop.

## 3. Results

### 3.1 PID tuning (2-link arm, step response)

Shoulder joint, 1 rad step command, ki fixed at 100, torque limit 50.0 N·m.
Tested 36 combinations of kp [20, 40, 60, 80, 120, 160] and kd [2, 4, 6, 8, 12, 16].

Selection rule: fastest settling time (2% band) with overshoot below 5%.

**Best gains:** kp = 160, ki = 100, kd = 16

| metric | value |
|---|---|
| rise time | 0.163 s |
| overshoot | 3.18 % |
| settling time | 1.120 s |
| steady-state error | 0.00291 rad |

#### Observations

- Higher kp makes the joint respond faster, but with too little kd it overshoots and rings.
- Higher kd reduces overshoot, but too much makes the response sluggish.
- ki removes the steady-state error caused by the constant load (gravity stand-in).

![Tuning heatmaps](../results/tuning_heatmaps.png)

Full data: [tuning_results.csv](../results/tuning_results.csv)

### 3.2 Robustness to sensor noise and payload

2-link arm, 3 s move, shoulder joint, mean of 5 random seeds per setting.

#### Sensor noise (RMS tracking error, degrees)

| noise (rad) | PD (kp=60, kd=8) | PID (kp=60, ki=100, kd=8) |
|---|---|---|
| 0 | 1.460 | 0.509 |
| 0.001 | 1.462 | 0.510 |
| 0.002 | 1.464 | 0.513 |
| 0.005 | 1.472 | 0.528 |
| 0.01 | 1.494 | 0.576 |
| 0.02 | 1.591 | 0.746 |

#### Payload (final error after settling, degrees)

| load (x normal) | PD (kp=60, kd=8) | PID (kp=60, ki=100, kd=8) |
|---|---|---|
| 0.5 | 0.716 | 0.001 |
| 1 | 1.432 | 0.001 |
| 2 | 2.865 | 0.001 |
| 3 | 4.297 | 0.001 |
| 4 | 5.730 | 0.001 |

![Robustness](../results/robustness.png)

### 3.3 Numerical inverse kinematics (6-DOF)

6-DOF arm, damped least squares, 300 random reachable poses per scenario.
Tolerances: 0.1 mm position, 0.001 rad orientation. Up to 10 random restarts.

| scenario | success rate | median time | 95th percentile time | median iterations | median position error |
|---|---|---|---|---|---|
| cold start | 98.7 % | 4.41 ms | 171.16 ms | 24 | 0.0610 mm |
| warm start | 99.7 % | 0.80 ms | 14.95 ms | 5 | 0.0587 mm |

Warm starting is what a real controller does when the target moves a little each cycle,
which is why it is far faster than solving from scratch.

![IK solve time histogram](../results/ik_benchmark.png)

### 3.4 Gazebo: standard position controller

Pick-and-place routine planned with our numerical IK and quintic trajectories,
executed by ros2_control's joint_trajectory_controller in Gazebo with gravity and joint friction.

| joint | max error (deg) | RMS error (deg) |
|---|---|---|
| joint1 | 0.404 | 0.064 |
| joint2 | 0.319 | 0.064 |
| joint3 | 0.464 | 0.076 |
| joint4 | 0.349 | 0.101 |
| joint5 | 0.349 | 0.115 |
| joint6 | 0.349 | 0.109 |

![Tracking error](../results/gazebo_tracking.png)

### 3.5 Gazebo: our C++ PID torque controller

Pick-and-place routine planned with our numerical IK and quintic trajectories,
executed by our C++ PidEffortController (torque commands, one PID per joint) in Gazebo with gravity and joint friction.

| joint | max error (deg) | RMS error (deg) | peak torque (N·m) |
|---|---|---|---|
| joint1 | 0.234 | 0.064 | 3.9 |
| joint2 | 0.696 | 0.324 | 44.2 |
| joint3 | 0.712 | 0.344 | 22.2 |
| joint4 | 0.441 | 0.182 | 2.4 |
| joint5 | 0.000 | 0.000 | 0.0 |
| joint6 | 1.711 | 0.511 | 6.7 |

![Tracking error](../results/gazebo_tracking_pid_controller.png)

### 3.6 MoveIt 2 obstacle avoidance

A 0.40 x 0.06 x 0.40 m wall stands between the pick and place spots.
Joint targets come from our numerical IK; MoveIt (OMPL) plans collision-free paths and
ros2_control executes them in Gazebo.

**Direct straight-line joint path (lift to above place):** 10 of 41 sampled states hit the wall.

**MoveIt:** 7 of 7 moves planned and executed.

| move | result | planning time (s) | waypoints | joint path length (rad) | motion time (s) |
|---|---|---|---|---|---|
| above pick | OK | 0.067 | 13 | 0.62 | 1.1 |
| pick | OK | 0.033 | 13 | 0.66 | 1.2 |
| lift | OK | 0.019 | 13 | 0.65 | 1.2 |
| above place | OK | 0.049 | 47 | 5.37 | 4.6 |
| place | OK | 0.032 | 12 | 0.53 | 1.1 |
| retreat | OK | 0.029 | 12 | 0.52 | 1.1 |
| home | OK | 0.041 | 18 | 1.61 | 1.7 |

### 3.7 Safety fault injection

Live Gazebo arm, our C++ PID torque controller, and the safety supervisor.
Each scenario does something wrong on purpose and checks the response.

**8 of 8 scenarios passed.**

| scenario | expected | result | observed |
|---|---|---|---|
| 1. normal move | accepted, arrives | PASS | ACCEPTED 50 points, 2.5 s; final error 0.26 deg |
| 2. joint limit | rejected (joint_limit) | PASS | REJECTED joint_limit, tool_height: tool at z = 0.040 m, below 0.05 m (point 42, 124 problems total); arm moved 0.24 deg |
| 3. too fast | rejected (velocity) | PASS | REJECTED acceleration, jump, velocity: joints move 0.257 rad between two points (point 2, 22 problems total); arm moved 0.05 deg |
| 4. NaN in command | rejected (not_a_number) | PASS | REJECTED not_a_number: trajectory contains NaN or infinite values (point 10, 1 problems total); arm moved 0.12 deg |
| 5. tool below table | rejected (tool_height) | PASS | REJECTED tool_height: tool at z = 0.042 m, below 0.05 m (point 57, 63 problems total); arm moved 0.19 deg |
| 6. sensor dropout | watchdog stop | PASS | STOPPED: watchdog: no joint data for 0.52 s after 0.51 s |
| 7. emergency stop | halts, refuses new moves until reset | PASS | was moving at 0.69 rad/s, halted in 0.26 s; new command refused: True |
| 8. collision | monitor stops the arm | PASS | STOPPED: tracking error: joint2 is 5.1 deg off the plan (1.55 s after the move started) |

## 4. Discussion

- **Integral action matters under load.** PD control leaves a steady error that grows in proportion to the load, while PID removes it (section 3.2). Sensor noise degrades both, but only gradually.
- **Position control versus torque control.** The standard controller lets Gazebo move each joint directly, so its errors are small but it chatters slightly. Our torque controller has to hold the arm up against gravity itself, which is closer to real hardware, and it tracks smoothly. Its largest errors are on the light wrist joints, where joint friction is large compared with the gains.
- **Warm-started IK** is roughly 5x faster than a cold start and almost always succeeds, which is why real controllers seed IK with the previous solution.
- **Safety in layers:** most bad commands are stopped before any motion. Collisions are caught by the tracking-error and over-speed monitors within about 1.5 s of the move starting.

## 5. Limitations and next steps

- The controllers have no gravity compensation or dynamics feed-forward. Adding them would reduce the integral term's workload and the shoulder error.
- The collision response depends on the tracking-error threshold (5 deg). A torque-based contact detector would react faster.
- Everything is simulated. Real hardware would add backlash, encoder quantisation and communication delays.
- Next: the Fleet Management System will reuse this motion stack for several robots.

## 6. Reproducing these results

```bash
python -m pytest                                  # unit tests
python experiments/tuning_sweep.py                 # 3.1
python experiments/robustness.py                   # 3.2
python experiments/ik_benchmark.py                 # 3.3
ros2 launch ros/six_dof/gazebo.launch.py           # 3.4, then: python3 ros/six_dof/send_trajectory.py
ros2 launch ros/six_dof/gazebo.launch.py controller:=pid   # 3.5, then: ... --controller pid
ros2 launch ros/six_dof/moveit/moveit.launch.py    # 3.6, then: python3 ros/six_dof/moveit/obstacle_demo.py
ros2 launch ros/six_dof/safety/safety.launch.py    # 3.7, then: python3 ros/six_dof/safety/fault_injection.py
python experiments/build_report.py                 # this report
```
