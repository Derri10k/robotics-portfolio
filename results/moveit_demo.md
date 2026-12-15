# MoveIt 2 Obstacle Demo

A 0.40 x 0.06 x 0.40 m wall stands between the pick and place spots.
Joint targets come from our numerical IK; MoveIt (OMPL) plans collision-free paths and
ros2_control executes them in Gazebo.

**Direct straight-line joint path (lift to above place):** 10 of 41 sampled states hit the wall.

**MoveIt:** 0 of 7 moves planned and executed.

| move | result | planning time (s) | waypoints | joint path length (rad) | motion time (s) |
|---|---|---|---|---|---|
| above pick | FAILED | 0.041 | 13 | 0.63 | 1.1 |
