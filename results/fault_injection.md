# Fault Injection Results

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
