# Fault catalogue

_Written by `python -m verify faults --markdown docs/FAULT_CATALOG.md`._

Faults are injected on purpose in verification scenarios, to check that the arm and the fleet cope with things going wrong. Add one to a scenario under `faults:` with its `type` and any parameters; parameters left out use the default.

## Robot arm

| Fault | Category | What it models | Parameters (default) |
|---|---|---|---|
| `sensor_noise` | sensor | Random error on every joint reading (electrical noise, a cheap encoder). | `std` = 0.002 rad: standard deviation of the noise<br>`start` = 0.0 s: when the fault begins<br>`duration`: how long it lasts (leave out: until the end) |
| `sensor_bias` | sensor | A constant offset on one joint's reading (a miscalibrated or slipped encoder). | `offset` = 0.01 rad: how far off the reading is<br>`joint` = 1: which joint<br>`start` = 0.0 s: when the fault begins<br>`duration`: how long it lasts (leave out: until the end) |
| `sensor_freeze` | sensor | A joint reading stops updating and repeats its last value (lost packets, a hung driver). | `joint`: which joint (leave out: all)<br>`start` = 1.0 s: when the fault begins<br>`duration` = 0.05 s: how long the reading is stuck |
| `sensor_spike` | sensor | One wild reading for a single control step (an electrical glitch). | `size` = 0.2 rad: how wrong the one reading is<br>`joint` = 1: which joint<br>`start` = 1.0 s: when it happens |
| `weak_motor` | actuator | Motors deliver only part of the commanded torque (wear, overheating, low supply voltage). | `factor` = 0.5: fraction of the torque delivered (1 = healthy)<br>`joint`: which joint (leave out: all)<br>`start` = 0.0 s: when the fault begins<br>`duration`: how long it lasts (leave out: until the end) |
| `motor_dropout` | actuator | One motor delivers no torque at all for a while (a driver fault or brown-out). | `joint` = 2: which joint<br>`start` = 1.0 s: when the fault begins<br>`duration` = 0.1 s: how long the motor is off |
| `control_delay` | timing | Torque commands reach the motors late (a slow network or an overloaded computer). | `delay_ms` = 5 ms: how late each command arrives |
| `payload` | environment | A heavier load on the arm; with a start time, an object picked up in the middle of the move. | `scale` = 2.0 x: load compared with normal<br>`start` = 0.0 s: when the fault begins<br>`duration`: how long it lasts (leave out: until the end) |

## Warehouse fleet

| Fault | Category | What it models | Parameters (default) |
|---|---|---|---|
| `breakdowns` | robot | Every robot breaks down at random times and waits for a technician. | `mtbf` = 1800 s: mean time between failures, per robot<br>`repair_time` = 300 s: time to repair |
| `robot_breakdown` | robot | One chosen robot breaks down at a chosen time (a repeatable worst case). | `robot` = 0: which robot (0 is the first)<br>`at` = 600 s: when it breaks<br>`repair_time` = 600 s: time to repair |
| `demand_surge` | environment | Orders arrive faster for a while (a flash sale, a delayed truck unloaded at once). | `factor` = 2.0 x: order rate during the surge, compared with normal<br>`start` = 1200 s: when the surge begins<br>`duration` = 600 s: how long it lasts<br>`per_hour` = 250 orders/h: normal order rate (set automatically from the scenario) |
