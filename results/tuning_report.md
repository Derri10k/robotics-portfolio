# PID Tuning Report

Shoulder joint, 1 rad step command, ki fixed at 100, torque limit 50.0 N·m.
Tested 36 combinations of kp [20, 40, 60, 80, 120, 160] and kd [2, 4, 6, 8, 12, 16].

Selection rule: fastest settling time (2% band) with overshoot below 5%.

**Best gains:** kp = 160, ki = 100, kd = 16

| metric | value |
|---|---|
| rise time | 0.163 s |
| overshoot | 3.18 % |
| settling time | 1.120 s |
| steady-state error | 0.00291 rad |

## Observations

- Higher kp makes the joint respond faster, but with too little kd it overshoots and rings.
- Higher kd reduces overshoot, but too much makes the response sluggish.
- ki removes the steady-state error caused by the constant load (gravity stand-in).

![Tuning heatmaps](tuning_heatmaps.png)

Full data: [tuning_results.csv](tuning_results.csv)
