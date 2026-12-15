# MoveIt 2 Obstacle Demo

A 0.40 x 0.06 x 0.40 m wall stands between the pick and place spots.
Joint targets come from our numerical IK; MoveIt (OMPL) plans collision-free paths and
ros2_control executes them in Gazebo.

**Direct straight-line joint path (lift to above place):** 10 of 41 sampled states hit the wall.

**MoveIt:** 7 of 7 moves planned and executed.

| move | result | planning time (s) | waypoints | joint path length (rad) | motion time (s) |
|---|---|---|---|---|---|
| above pick | OK | 0.067 | 13 | 0.62 | 1.1 |
| pick | OK | 0.033 | 13 | 0.66 | 1.2 |
| lift | OK | 0.019 | 13 | 0.65 | 1.2 |
| above place | OK | 0.049 | 47 | 5.37 | 4.6 |
| place | OK | 0.032 | 12 | 0.53 | 1.1 |
| retreat | OK | 0.029 | 12 | 0.52 | 1.1 |
| home | OK | 0.041 | 18 | 1.61 | 1.7 |
