# Numerical IK Benchmark

6-DOF arm, damped least squares, 300 random reachable poses per scenario.
Tolerances: 0.1 mm position, 0.001 rad orientation. Up to 10 random restarts.

| scenario | success rate | median time | 95th percentile time | median iterations | median position error |
|---|---|---|---|---|---|
| cold start | 98.7 % | 4.41 ms | 171.16 ms | 24 | 0.0610 mm |
| warm start | 99.7 % | 0.80 ms | 14.95 ms | 5 | 0.0587 mm |

Warm starting is what a real controller does when the target moves a little each cycle,
which is why it is far faster than solving from scratch.

![IK solve time histogram](ik_benchmark.png)
