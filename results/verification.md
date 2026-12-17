# Verification report

_Generated on 2026-12-17 by `python -m verify run`._

**19/19 scenarios behaved as expected.** Negative tests (expected: FAIL) are situations that should break a requirement; they prove the checks catch real problems.

| Scenario | System | Seeds | Expected | Verdict | OK | Time (s) |
|---|---|---|---|---|---|---|
| Arm stays stable with 10 ms of control latency | arm | 1 | PASS | PASS | yes | 0.1 |
| Negative test: a miscalibrated encoder shifts the arm | arm | 1 | FAIL | FAIL | yes | 0.1 |
| Arm carries a payload three times heavier (PID) | arm | 3 | PASS | PASS | yes | 0.3 |
| Negative test: a 100 ms sensor freeze throws the arm off course | arm | 1 | FAIL | FAIL | yes | 0.1 |
| Arm recovers when a motor cuts out for 100 ms | arm | 1 | PASS | PASS | yes | 0.1 |
| Arm tracks a fast move with no faults | arm | 3 | PASS | PASS | yes | 0.3 |
| Arm absorbs a payload picked up in the middle of a move | arm | 1 | PASS | PASS | yes | 0.1 |
| Negative test: PD controller cannot hold a heavy payload | arm | 3 | FAIL | FAIL | yes | 0.3 |
| Arm rides through a 20 ms sensor dropout | arm | 1 | PASS | PASS | yes | 0.1 |
| Arm stays accurate with noisy encoders | arm | 5 | PASS | PASS | yes | 0.5 |
| One wild sensor reading does not disturb the arm | arm | 1 | PASS | PASS | yes | 0.1 |
| Arm still reaches the goal with motors at 30% strength | arm | 3 | PASS | PASS | yes | 0.3 |
| Negative test: breakdowns without recovery cause collisions | fleet | 3 | FAIL | FAIL | yes | 0.5 |
| Fleet recovers from robot breakdowns | fleet | 5 | PASS | PASS | yes | 0.7 |
| Fleet catches up after a 10-minute surge at double demand | fleet | 5 | PASS | PASS | yes | 1.0 |
| Negative test: 8 robots without traffic control | fleet | 2 | FAIL | FAIL | yes | 0.4 |
| Fleet of 6 handles 250 orders/hour safely | fleet | 5 | PASS | PASS | yes | 0.8 |
| Rush hour, 8 robots and 4 drop-off stations | fleet | 3 | PASS | PASS | yes | 0.7 |
| Fleet works around one robot breaking at the busiest time | fleet | 5 | PASS | PASS | yes | 0.8 |

## Requirement details

### Arm stays stable with 10 ms of control latency

Every torque command reaches the motors 10 ms late (a slow network or a busy computer). Delay eats into the stability margin of a feedback loop; at 10 ms the arm must still track as well as it does with no delay.
Faults: control_delay.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1` | 0.626 | pass |
| `rms_error_deg <= 0.3` | 0.194 | pass |
| `final_error_deg <= 0.1` | 0.0352 | pass |

### Negative test: a miscalibrated encoder shifts the arm

Joint 1's encoder reads 0.02 rad (about 1.1 degrees) too high. The controller trusts the sensor, so the real arm settles about a degree off target. Feedback control cannot fix a sensor it believes, so this scenario must FAIL. Calibration is the fix, not tuning.
Faults: sensor_bias.

| Requirement | Worst value | Result |
|---|---|---|
| `final_error_deg <= 0.5` | 1.18 | FAIL |

### Arm carries a payload three times heavier (PID)

The gripper holds an object that triples the gravity load. The integral term should remove the steady-state error, so the arm still ends on target.
Faults: payload.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 2` | 1.61 | pass |
| `final_error_deg <= 0.1` | 0.079 | pass |
| `peak_torque <= 50` | 5.45 | pass |

### Negative test: a 100 ms sensor freeze throws the arm off course

The same freeze, but five times longer. Acting on 100 ms of stale readings, the controller saturates the motors and the arm swings about 20 degrees off its path. This scenario must FAIL: it shows why stale sensor data has to be caught by a watchdog that stops the arm.
Faults: sensor_freeze.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1.5` | 20.1 | FAIL |

### Arm recovers when a motor cuts out for 100 ms

Joint 2's motor delivers no torque for 100 ms in the middle of the move (a driver fault). The arm drifts, and the controller must pull it back and still finish on target.
Faults: motor_dropout.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1.5` | 0.807 | pass |
| `final_error_deg <= 0.1` | 0.0355 | pass |

### Arm tracks a fast move with no faults

The PID-controlled 2-link arm follows a 3-second quintic move from [0.2, -1.1] to [2.3, -1.4] rad. This is the baseline every other arm scenario is compared with.
Faults: none.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1` | 0.627 | pass |
| `rms_error_deg <= 0.3` | 0.193 | pass |
| `final_error_deg <= 0.1` | 0.0355 | pass |
| `peak_torque <= 50` | 2.24 | pass |

### Arm absorbs a payload picked up in the middle of a move

Halfway through the move the gravity load suddenly triples, as if the gripper had just closed on a heavy object. The arm must stay close to its path and settle on the goal.
Faults: payload.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1.5` | 0.997 | pass |
| `final_error_deg <= 0.2` | 0.154 | pass |
| `peak_torque <= 50` | 4.98 | pass |

### Negative test: PD controller cannot hold a heavy payload

The same heavy payload, but with a PD controller (no integral term) and softer gains. Without the integral term the arm sags and ends several degrees off target, so this scenario must FAIL. It proves the requirement checks catch a real controller weakness.
Faults: payload.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 2` | 4.95 | FAIL |
| `final_error_deg <= 0.1` | 4.3 | FAIL |

### Arm rides through a 20 ms sensor dropout

In the middle of the move, every joint reading freezes for 20 ms (20 control steps), as if sensor packets were lost. The controller acts on stale data, then catches up when readings return.
Faults: sensor_freeze.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1.5` | 0.847 | pass |
| `final_error_deg <= 0.1` | 0.044 | pass |
| `peak_torque <= 50` | 22.4 | pass |

### Arm stays accurate with noisy encoders

Every joint reading carries random noise (standard deviation 0.005 rad, about 0.3 degrees). The controller must still track the move and stay within the torque limit.
Faults: sensor_noise.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1.5` | 0.883 | pass |
| `rms_error_deg <= 0.4` | 0.232 | pass |
| `final_error_deg <= 0.6` | 0.291 | pass |
| `peak_torque <= 50` | 17.6 | pass |

### One wild sensor reading does not disturb the arm

For a single 1 ms control step, joint 1 reads 0.2 rad (11 degrees) wrong. The derivative term reacts with a short torque kick, which must stay within the motor limit and must not push the arm off its path.
Faults: sensor_spike.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 1` | 0.627 | pass |
| `final_error_deg <= 0.1` | 0.0354 | pass |
| `peak_torque <= 50` | 29.9 | pass |

### Arm still reaches the goal with motors at 30% strength

A degraded motor delivers only 30% of the torque the controller asks for. Tracking gets worse during the move, but the arm must still settle on the goal.
Faults: weak_motor.

| Requirement | Worst value | Result |
|---|---|---|
| `max_error_deg <= 3` | 2.48 | pass |
| `final_error_deg <= 0.2` | 0.118 | pass |

### Negative test: breakdowns without recovery cause collisions

The same breakdowns with recovery switched off. Robots keep planning through a broken robot's cell, so collisions appear. This scenario must FAIL, which shows why recovery is needed.
Faults: breakdowns.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions <= 2` | 14 | FAIL |

### Fleet recovers from robot breakdowns

Robots break down at random (on average every 30 minutes each, 5 minutes to repair). The heartbeat watchdog spots them and the manager re-books, re-plans and re-queues their orders.
Faults: breakdowns.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions <= 2` | 1 | pass |
| `stranded == 0` | 0 | pass |
| `delivered_per_hour >= 200` | 232 | pass |

### Fleet catches up after a 10-minute surge at double demand

Twenty minutes in, orders arrive twice as fast for ten minutes (500 per hour instead of 250). Waiting times rise during the surge, but the fleet must work through the queue by the end of the hour, safely.
Faults: demand_surge.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions == 0` | 0 | pass |
| `stranded == 0` | 0 | pass |
| `backlog <= 15` | 6 | pass |

### Negative test: 8 robots without traffic control

Eight robots plan on their own with no reservation table. They collide hundreds of times per hour, so this scenario must FAIL.
Faults: none.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions == 0` | 349 | FAIL |

### Fleet of 6 handles 250 orders/hour safely

Six robots, two drop-off stations, reservation-based traffic control and optimal (Hungarian) allocation, for one simulated hour. The fleet must keep up with demand without a collision.
Faults: none.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions == 0` | 0 | pass |
| `stranded == 0` | 0 | pass |
| `delivered_per_hour >= 220` | 237 | pass |
| `backlog <= 15` | 5 | pass |
| `p95_wait_s <= 150` | 85 | pass |

### Rush hour, 8 robots and 4 drop-off stations

Demand rises to 450 orders/hour. With four drop-off stations (the layout recommended by the fleet sizing study) eight robots must keep up, with no collisions and short waits.
Faults: none.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions == 0` | 0 | pass |
| `stranded == 0` | 0 | pass |
| `delivered_per_hour >= 400` | 432 | pass |
| `p95_wait_s <= 120` | 60 | pass |

### Fleet works around one robot breaking at the busiest time

Robot 2 breaks down halfway through the hour and is out for 20 minutes. Its work must be handed over, other robots must plan around it, and the fleet must keep up with demand.
Faults: robot_breakdown.

| Requirement | Worst value | Result |
|---|---|---|
| `collisions == 0` | 0 | pass |
| `stranded == 0` | 0 | pass |
| `delivered_per_hour >= 220` | 233 | pass |
| `backlog <= 15` | 9 | pass |
