# Property-Based Testing

Example-based tests check chosen inputs. Property-based tests state an invariant and check it against generated inputs. This repository uses [Hypothesis](https://hypothesis.readthedocs.io), which also shrinks a failing input to a minimal counterexample.

The suite in [tests/test_properties.py](../tests/test_properties.py) has 18 properties. A selection:

| Area | Property |
|---|---|
| Arm | Every IK solution places the tool on the target. Unreachable targets are rejected. |
| Arm | Planned trajectories start and end at rest and do not overshoot. |
| Arm | PID output never exceeds the torque limit. |
| Arm | Any NaN or infinite value in a command is rejected by the safety layer. |
| Fleet | On random maps, A* returns a valid shortest route, and the C++ planner returns the same route. |
| Fleet | On random maps, routes booked in the reservation table never collide or swap cells. |
| Fleet | Hungarian allocation never travels further than greedy allocation. |
| Fleet | Fleets of 1 to 10 robots, with 2 or 4 drop-off stations, any allocation strategy and loads up to capacity, never collide or run a battery flat. |
| Fleet | With breakdowns, no robot runs its battery flat. |
| Tooling | The scenario and requirements parsers reject malformed files with an error message and never raise an unhandled exception. |

## Defects found

| # | Defect | Symptom | Fix |
|---|---|---|---|
| 1 | Distance maps were cached by `id(warehouse)`. Python reuses the ids of freed objects, so a new map could receive an old map's distances. | `KeyError` in the collision property. In a direct test, 97 of 200 maps received wrong distances. | The cache is stored on the warehouse object. Earlier results were unaffected, because all previous layouts shared the same floor plan. |
| 2 | A robot driving to a parking cell could be assigned a job it could not route to. It stopped outside its reserved route, where the reservation table showed the cell as free. | Collisions without injected faults in about 1 in 500 random fleets. | A parking robot accepts a job only if a route to the shelf exists. Otherwise the job stays queued. |
| 3 | With all chargers occupied, a low robot was sent to the nearest free parking cell regardless of distance. | A stranded robot with 8 robots at 476 orders per hour. | A low robot parks only if a charger remains reachable afterwards. Otherwise it waits for a charger. |
| 4 | A robot holding an order without a route waited indefinitely while its battery drained. | A robot stranded after waiting 30 minutes. | Below the battery threshold, the robot returns the order to the queue and goes to charge. |
| 5 | Trips to park or charge could detour without limit. | Strandings after long detours, including at low load after a repair. | Detours on these trips are limited by the remaining battery. |
| 6 | The scenario parser raised `TypeError` and `ValueError` on mistyped fields such as `seeds: abc`. | Parser fuzz test failure on first run. | All fields are type-checked, with descriptive errors. |
| 7 | The requirements parser failed when `verified_by` was not a list. | Parser fuzz test failure. | Type-checked, with a descriptive error. |

The same 3,000 random fleets were run before and after the fixes. They had 1 to 10 robots and loads up to capacity, and half of them had a breakdown every 15 minutes per robot on average. Before the fixes, 12 fleets violated a safety property, including collisions without injected faults. After the fixes, 2 did, both with frequent breakdowns at 84% to 94% of capacity.

## Known limitation

Routes on job legs (to a shelf or a drop-off) may still take long detours when traffic blocks the shorter routes. Limiting these detours caused starvation at the drop-off stations in testing. The battery check plans jobs on shortest distances, and the 15% reserve covers normal detours. Near full capacity, with a breakdown every 10 minutes per robot, a robot can run flat in rare cases. The breakdown property is therefore checked for an MTBF of 20 minutes or more and loads up to 75% of capacity. Budgeting detours on job legs would remove this limitation.

## Running the properties

```bash
python -m pytest tests/test_properties.py                                # dev profile: 50 examples
HYPOTHESIS_PROFILE=ci python -m pytest tests/test_properties.py          # ci profile: 300 examples
HYPOTHESIS_PROFILE=thorough python -m pytest tests/test_properties.py    # 2,000 random examples
```

The `dev` and `ci` profiles are derandomised, so CI results are reproducible. The `thorough` profile draws new examples on each run and is intended for exploratory testing. All properties passed 2,000 examples in the `thorough` profile at the time of writing.
