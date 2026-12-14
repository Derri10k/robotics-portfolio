# Robotics Software Portfolio

[![CI](https://github.com/Derri10k/robotics-portfolio/actions/workflows/ci.yml/badge.svg)](https://github.com/Derri10k/robotics-portfolio/actions/workflows/ci.yml)

A simulated robotics software stack, built from first principles in Python (with C++ and ROS 2 to come).
It's organised as three connected projects:

| # | Project | Status |
|---|---|---|
| 1 | **Motion-Control Laboratory**: kinematics, trajectory planning, PID control and performance evaluation for a robot arm | Core complete, ROS 2 next |
| 2 | **Fleet Management System**: warehouse robots that take jobs, navigate, avoid conflicts and recover from failures | Planned |
| 3 | **Verification Platform**: automated scenario testing, fault injection and CI reports for projects 1 and 2 | Planned |

The fleet system reuses the motion-control package, and the verification platform tests both.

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

## Run it yourself

```bash
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
pip install -e ".[dev]"

python -m pytest                        # run all tests
python scripts/compare_pid.py           # P vs PD vs PID plot
python experiments/tuning_sweep.py      # tuning experiment + report
python scripts/animate_arm.py           # docs/arm_demo.gif
python scripts/animate_arm.py --kp 20 --ki 0 --kd 0 --out wobbly.gif   # try your own gains
```

## Project layout

```
src/motion_control/   the motion-control package
tests/                pytest test suite
scripts/              plots and animations
experiments/          tuning experiments
results/              experiment outputs (CSV, plots, reports)
docs/                 images for this README
```

## Roadmap

- [x] Forward and inverse kinematics
- [x] Trajectory planning
- [x] PID control with a motor simulation
- [x] Evaluation metrics and a tuning experiment
- [x] ROS 2 wrapper with RViz visualisation (`ros2 launch ros/arm.launch.py`)
- [ ] C++ controller node
- [ ] Gazebo simulation
- [ ] Fleet Management System
- [ ] Verification Platform with CI
