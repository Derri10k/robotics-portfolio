# Robustness Experiment

2-link arm, 3 s move, shoulder joint, mean of 5 random seeds per setting.

## Sensor noise (RMS tracking error, degrees)

| noise (rad) | PD (kp=60, kd=8) | PID (kp=60, ki=100, kd=8) |
|---|---|---|
| 0 | 1.460 | 0.509 |
| 0.001 | 1.462 | 0.510 |
| 0.002 | 1.464 | 0.513 |
| 0.005 | 1.472 | 0.528 |
| 0.01 | 1.494 | 0.576 |
| 0.02 | 1.591 | 0.746 |

## Payload (final error after settling, degrees)

| load (x normal) | PD (kp=60, kd=8) | PID (kp=60, ki=100, kd=8) |
|---|---|---|
| 0.5 | 0.716 | 0.001 |
| 1 | 1.432 | 0.001 |
| 2 | 2.865 | 0.001 |
| 3 | 4.297 | 0.001 |
| 4 | 5.730 | 0.001 |

![Robustness](robustness.png)
