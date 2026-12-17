# Gazebo Tracking Results: pid_controller

Pick-and-place routine planned with the numerical IK and quintic trajectories,
executed by the C++ PidEffortController (torque commands, one PID per joint) in Gazebo with gravity and joint friction.

| joint | max error (deg) | RMS error (deg) | peak torque (N·m) |
|---|---|---|---|
| joint1 | 0.234 | 0.064 | 3.9 |
| joint2 | 0.696 | 0.324 | 44.2 |
| joint3 | 0.712 | 0.344 | 22.2 |
| joint4 | 0.441 | 0.182 | 2.4 |
| joint5 | 0.000 | 0.000 | 0.0 |
| joint6 | 1.711 | 0.511 | 6.7 |

![Tracking error](gazebo_tracking_pid_controller.png)
