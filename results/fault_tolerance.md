# Fault tolerance limits

_Written by `python experiments/fault_tolerance.py`._

Each fault is turned up step by step on a verification scenario until one of the scenario's requirements fails. The **tolerance limit** is the worst setting where every requirement still held. The **breaking point** is the first setting where one failed. Faults come from the [fault catalogue](../docs/FAULT_CATALOG.md).

| Fault | Parameter | Tolerated up to | Breaks at | First broken requirement |
|---|---|---|---|---|
| Encoder noise | `sensor_noise.std` | 0.0075 rad | 0.01 rad | `final_error_deg <= 0.6` |
| Control latency | `control_delay.delay_ms` | 16 ms | 18 ms | `max_error_deg <= 1`, `rms_error_deg <= 0.3`, `final_error_deg <= 0.1` |
| Sensor freeze | `sensor_freeze.duration` | 0.02 s | 0.03 s | `max_error_deg <= 1.5` |
| Motor cut-out (joint 2) | `motor_dropout.duration` | 0.1 s | 0.15 s | `max_error_deg <= 1.5` |
| Payload | `payload.scale` | 3 x normal | 4 x normal | `max_error_deg <= 2`, `final_error_deg <= 0.1` |
| Motor strength | `weak_motor.factor` | 0.3 of normal | 0.2 of normal | `max_error_deg <= 3` |
| Robot breakdowns | `breakdowns.mtbf` | 900 s MTBF | 600 s MTBF | `delivered_per_hour >= 200` |
| Demand surge (10 min) | `demand_surge.factor` | 2 x demand | 2.5 x demand | `backlog <= 15` |

![Requirement usage as each fault gets worse](fault_tolerance.png)

## Sweeps

### Encoder noise

Scenario: `arm_sensor_noise` (5 seeds per step).

| std | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 0 | pass | 48% | - |
| 0.002 | pass | 51% | - |
| 0.005 | pass | 59% | - |
| 0.0075 | pass | 76% | - |
| 0.01 | **FAIL** | 103% | final_error_deg <= 0.6 |
| 0.015 | **FAIL** | 157% | final_error_deg <= 0.6 |
| 0.02 | **FAIL** | 200% | max_error_deg <= 1.5, rms_error_deg <= 0.4, final_error_deg <= 0.6 |

### Control latency

Scenario: `arm_control_delay` (1 seeds per step).

| delay_ms | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 0 | pass | 64% | - |
| 5 | pass | 64% | - |
| 10 | pass | 65% | - |
| 14 | pass | 65% | - |
| 16 | pass | 65% | - |
| 18 | **FAIL** | 200% | max_error_deg <= 1, rms_error_deg <= 0.3, final_error_deg <= 0.1 |
| 20 | **FAIL** | 200% | max_error_deg <= 1, rms_error_deg <= 0.3, final_error_deg <= 0.1 |
| 25 | **FAIL** | 200% | max_error_deg <= 1, rms_error_deg <= 0.3, final_error_deg <= 0.1 |

### Sensor freeze

Scenario: `arm_sensor_dropout` (1 seeds per step).

| duration | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 0 | pass | 42% | - |
| 0.01 | pass | 42% | - |
| 0.02 | pass | 56% | - |
| 0.03 | **FAIL** | 120% | max_error_deg <= 1.5 |
| 0.04 | **FAIL** | 200% | max_error_deg <= 1.5 |
| 0.05 | **FAIL** | 200% | max_error_deg <= 1.5 |
| 0.1 | **FAIL** | 200% | max_error_deg <= 1.5, final_error_deg <= 0.1 |

### Motor cut-out (joint 2)

Scenario: `arm_motor_dropout` (1 seeds per step).

| duration | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 0 | pass | 42% | - |
| 0.05 | pass | 42% | - |
| 0.1 | pass | 54% | - |
| 0.15 | **FAIL** | 108% | max_error_deg <= 1.5 |
| 0.2 | **FAIL** | 181% | max_error_deg <= 1.5 |
| 0.3 | **FAIL** | 200% | max_error_deg <= 1.5 |

### Payload

Scenario: `arm_heavy_payload` (3 seeds per step).

| scale | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 1 | pass | 35% | - |
| 2 | pass | 57% | - |
| 3 | pass | 81% | - |
| 4 | **FAIL** | 106% | max_error_deg <= 2, final_error_deg <= 0.1 |
| 5 | **FAIL** | 130% | max_error_deg <= 2, final_error_deg <= 0.1 |
| 6 | **FAIL** | 155% | max_error_deg <= 2, final_error_deg <= 0.1 |
| 8 | **FAIL** | 200% | max_error_deg <= 2, final_error_deg <= 0.1 |

### Motor strength

Scenario: `arm_weak_motor` (3 seeds per step).

| factor | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 1 | pass | 21% | - |
| 0.5 | pass | 45% | - |
| 0.3 | pass | 83% | - |
| 0.2 | **FAIL** | 134% | max_error_deg <= 3 |
| 0.1 | **FAIL** | 200% | max_error_deg <= 3, final_error_deg <= 0.2 |
| 0.05 | **FAIL** | 200% | max_error_deg <= 3, final_error_deg <= 0.2 |

### Robot breakdowns

Scenario: `fleet_breakdowns_recovery` (5 seeds per step).

| mtbf | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 3600 | pass | 87% | - |
| 1800 | pass | 86% | - |
| 1200 | pass | 87% | - |
| 900 | pass | 100% | - |
| 600 | **FAIL** | 133% | delivered_per_hour >= 200 |
| 300 | **FAIL** | 113% | delivered_per_hour >= 200 |

### Demand surge (10 min)

Scenario: `fleet_demand_surge` (5 seeds per step).

| factor | Verdict | Worst requirement usage | Broken |
|---|---|---|---|
| 1 | pass | 33% | - |
| 1.5 | pass | 40% | - |
| 2 | pass | 40% | - |
| 2.5 | **FAIL** | 133% | backlog <= 15 |
| 3 | **FAIL** | 200% | backlog <= 15 |
| 4 | **FAIL** | 200% | backlog <= 15 |
