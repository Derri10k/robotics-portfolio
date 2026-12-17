# Gazebo Tracking Results

Pick-and-place routine planned with the numerical IK and quintic trajectories,
executed by ros2_control's joint_trajectory_controller in Gazebo with gravity and joint friction.

| joint | max error (deg) | RMS error (deg) |
|---|---|---|
| joint1 | 0.404 | 0.064 |
| joint2 | 0.319 | 0.064 |
| joint3 | 0.464 | 0.076 |
| joint4 | 0.349 | 0.101 |
| joint5 | 0.349 | 0.115 |
| joint6 | 0.349 | 0.109 |

![Tracking error](gazebo_tracking.png)
