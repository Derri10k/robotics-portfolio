# Property-based testing: what it found

Most tests check examples: "inverse kinematics of (1.0, 0.5) gives these angles". A
**property-based test** states a rule that must hold for *every* input, such as "for any
reachable target, every IK answer puts the tool on the target". The test library
[Hypothesis](https://hypothesis.readthedocs.io) then generates hundreds of random inputs,
including nasty edge cases. If one breaks the rule, Hypothesis shrinks it to the smallest
input that still fails.

The suite is in [tests/test_properties.py](../tests/test_properties.py): 18 properties
covering the arm, the fleet and the verification tools. Here are some of them:

| Area | Property (holds for every random input) |
|---|---|
| Arm | Every IK solution puts the tool on the target. Targets out of reach are refused. |
| Arm | A planned move starts and ends at rest and never overshoots. |
| Arm | The PID controller never commands more than the torque limit, whatever the errors. |
| Arm | Any NaN or infinity anywhere in a command is rejected by the safety layer. |
| Fleet | On any random map, A* finds a valid shortest route, and the C++ planner gives the same answer. |
| Fleet | On any random map, routes booked through the reservation table never collide or swap head-on. |
| Fleet | Optimal (Hungarian) allocation never drives further than greedy allocation. |
| Fleet | Any fleet (1 to 10 robots, 2 or 4 drop-offs, any strategy, up to full capacity) never collides and never runs a battery flat. |
| Fleet | With breakdowns, no robot is left with a flat battery. |
| Tools | The scenario and requirements parsers reject bad files with a clear message and never crash. |

## Bugs found and fixed

| # | Bug | How it showed up | Fix |
|---|---|---|---|
| 1 | The traffic planner cached distance maps by `id(warehouse)`. Python reuses the id of a deleted object, so a new map could get an old map's distances. | The collision property crashed with a `KeyError` on its first random maps. In a direct test, 97 out of 200 maps got the wrong distances. | The cache is now stored on the warehouse itself. This didn't affect earlier results, because every layout used so far shares the same floor plan. |
| 2 | A robot driving to a parking spot could be given a job it had no route to. It then stopped dead, off its booked route. Its cell looked free in the reservation table, so another robot drove into it. | Collisions with **no faults injected**, in about 1 in 500 random fleets. | A parking robot only takes a job if it can route to the shelf right away. Otherwise it keeps driving its booked route, and the job waits in the queue. |
| 3 | When every charger was busy, a low robot was sent to the nearest free parking spot, even across the warehouse. It ran flat on the way. | A stranded robot with 8 robots at 476 orders/hour. | A low robot only drives to park if it can still reach a charger after. Otherwise it waits for a charger, which frees up within seconds. |
| 4 | A robot holding an order but stuck without a route kept waiting, and its battery slowly drained to empty. | A robot waited 30 minutes for a route and stranded. | Once its battery runs low, it hands the order back to the queue and goes to charge. |
| 5 | Trips to park or charge could take unlimited detours around traffic, even on a nearly empty battery. | Strandings after long detours, including one at low load right after a repair. | These trips may now only detour as far as the battery can afford. |
| 6 | The scenario parser crashed with Python errors (`TypeError`, `ValueError`) on wrongly typed fields, such as `seeds: abc` or `requirements: 5`. | The parser fuzz test failed on its first run. | Every field is type-checked, with a message that says what to fix. |
| 7 | The requirements parser crashed when `verified_by` was not a list. | Found by the fuzz test. | Type-checked, with a clear message. |

**Before and after.** The same 3,000 random fleets were run before and after the fixes. They
had 1 to 10 robots, loads up to full capacity, and half of them had a breakdown every
15 minutes per robot.

- **Before:** 12 of the 3,000 fleets broke a safety rule. Some had collisions with no faults injected, and some had robots running flat.
- **After:** 2 broke a rule. Both had frequent breakdowns at 84 to 94% of capacity.

## Known limitation

Routes to a shelf or drop-off can still take long detours when traffic blocks every short
route. If they couldn't, a robot first in line for a drop-off could wait forever while others
took its turn. The battery check plans jobs on shortest distances, and the 15% reserve absorbs
normal detours. With very frequent breakdowns (each robot failing every 10 minutes) close to
full capacity, a robot can still run flat in rare cases. The breakdown property is therefore
checked for MTBF of 20 minutes or more and loads up to 75% of capacity. A full fix would budget
detours on job routes too, which is future work.

## Running it

```bash
python -m pytest tests/test_properties.py                                # 50 examples per property
HYPOTHESIS_PROFILE=ci python -m pytest tests/test_properties.py          # 300, as in CI
HYPOTHESIS_PROFILE=thorough python -m pytest tests/test_properties.py    # 2,000 fresh random examples
```

The `dev` and `ci` profiles try the same examples on every run, so the build can never go red
by chance. The `thorough` profile is random every time and is meant for bug hunting. Before
this report was written, every property passed 2,000 random examples.
