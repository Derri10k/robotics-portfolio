# Requirements traceability matrix

_Generated on 2026-12-17 by `python -m verify trace`, from [the requirements](../requirements/system_requirements.yaml), [the scenario results](../results/verification.md), [the Monte Carlo campaign results](../results/montecarlo.md) and the unit test results._

**27/27 requirements verified**, by 19 scenarios, 4 Monte Carlo campaigns and 69 unit tests.

A requirement is **VERIFIED** only when it has evidence and every piece of evidence passed. Negative scenarios and campaigns (expected to FAIL) count as passing evidence when they fail as expected: they show the check would catch the problem.

| ID | Requirement | Priority | Scenarios | Campaigns | Tests | Status |
|---|---|---|---|---|---|---|
| [ARM-KIN-01](#arm-kin-01) | Forward kinematics is exact | must | 0 | 0 | 7 | VERIFIED |
| [ARM-KIN-02](#arm-kin-02) | Inverse kinematics reaches the target or refuses it | must | 0 | 0 | 8 | VERIFIED |
| [ARM-TRJ-01](#arm-trj-01) | Planned moves start and stop smoothly | must | 0 | 0 | 4 | VERIFIED |
| [ARM-CTL-01](#arm-ctl-01) | The arm tracks a planned move accurately | must | 1 | 0 | 1 | VERIFIED |
| [ARM-CTL-02](#arm-ctl-02) | Motor torque stays within its limit | must | 2 | 0 | 2 | VERIFIED |
| [ARM-ROB-01](#arm-rob-01) | Robust to noisy joint sensors | must | 1 | 0 | 0 | VERIFIED |
| [ARM-ROB-02](#arm-rob-02) | Holds a payload three times heavier with no steady error | must | 3 | 0 | 1 | VERIFIED |
| [ARM-ROB-03](#arm-rob-03) | Copes with weak or briefly failing motors | should | 2 | 0 | 0 | VERIFIED |
| [ARM-ROB-04](#arm-rob-04) | Encoder calibration errors are visible in verification | should | 1 | 0 | 0 | VERIFIED |
| [ARM-ROB-05](#arm-rob-05) | Rides through a short sensor dropout | must | 2 | 0 | 0 | VERIFIED |
| [ARM-ROB-06](#arm-rob-06) | One wild sensor reading does not disturb the arm | should | 1 | 0 | 0 | VERIFIED |
| [ARM-TIM-01](#arm-tim-01) | Stable with up to 10 ms of control latency | must | 1 | 0 | 0 | VERIFIED |
| [ARM-REL-01](#arm-rel-01) | Reliable across random moves, payloads and sensor noise | must | 0 | 1 | 0 | VERIFIED |
| [ARM-SAF-01](#arm-saf-01) | Unsafe commands are rejected before they run | must | 0 | 0 | 7 | VERIFIED |
| [ARM-SAF-02](#arm-saf-02) | The arm safe-stops when something goes wrong while moving | must | 0 | 0 | 6 | VERIFIED |
| [FLT-NAV-01](#flt-nav-01) | Robots find the shortest route around shelves | must | 0 | 0 | 5 | VERIFIED |
| [FLT-SAF-01](#flt-saf-01) | Robots never collide under traffic control | must | 3 | 0 | 5 | VERIFIED |
| [FLT-ENR-01](#flt-enr-01) | No robot runs out of battery | must | 2 | 0 | 5 | VERIFIED |
| [FLT-PRF-01](#flt-prf-01) | Six robots keep up with 250 orders per hour | must | 1 | 0 | 1 | VERIFIED |
| [FLT-PRF-02](#flt-prf-02) | Eight robots handle rush hour with four drop-offs | should | 1 | 2 | 1 | VERIFIED |
| [FLT-PRF-03](#flt-prf-03) | The fleet catches up after a demand surge | should | 1 | 0 | 0 | VERIFIED |
| [FLT-REL-01](#flt-rel-01) | Reliable through a working day | must | 0 | 1 | 0 | VERIFIED |
| [FLT-ALC-01](#flt-alc-01) | Orders go to the best robots | should | 0 | 0 | 3 | VERIFIED |
| [FLT-REC-01](#flt-rec-01) | The fleet recovers from robot breakdowns | must | 3 | 0 | 3 | VERIFIED |
| [FLT-CPP-01](#flt-cpp-01) | The C++ planner gives exactly the same answers as Python | must | 0 | 0 | 4 | VERIFIED |
| [VER-INP-01](#ver-inp-01) | Bad test files are rejected with a clear message | must | 0 | 0 | 4 | VERIFIED |
| [VER-REG-01](#ver-reg-01) | Performance never gets quietly worse | must | 0 | 0 | 3 | VERIFIED |

## Evidence

### ARM-KIN-01

**Forward kinematics is exact.** The computed tool position must match the arm geometry for any joint angles, for both the 2-link and the 6-DOF arm.

| Evidence | Kind | Result |
|---|---|---|
| [`test_straight_arm_points_along_x`](../tests/test_kinematics.py) | test | pass |
| [`test_elbow_bent_90_degrees`](../tests/test_kinematics.py) | test | pass |
| [`test_tip_never_further_than_total_reach`](../tests/test_kinematics.py) | test | pass |
| [`test_zero_pose_matches_published_values`](../tests/test_six_dof.py) | test | pass |
| [`test_jacobian_matches_finite_differences`](../tests/test_six_dof.py) | test | pass |
| [`test_urdf_matches_dh_forward_kinematics`](../tests/test_urdf.py) | test | pass |
| [`test_the_tool_is_always_within_reach`](../tests/test_properties.py) | test | pass |

### ARM-KIN-02

**Inverse kinematics reaches the target or refuses it.** For a reachable target, inverse kinematics must return joint angles that put the tool on the target. For an unreachable target it must say so instead of returning a wrong answer.

| Evidence | Kind | Result |
|---|---|---|
| [`test_round_trip_random_targets`](../tests/test_inverse_kinematics.py) | test | pass |
| [`test_too_far_is_rejected`](../tests/test_inverse_kinematics.py) | test | pass |
| [`test_too_close_is_rejected`](../tests/test_inverse_kinematics.py) | test | pass |
| [`test_ik_round_trip_on_random_poses`](../tests/test_six_dof.py) | test | pass |
| [`test_unreachable_target_fails_cleanly`](../tests/test_six_dof.py) | test | pass |
| [`test_every_ik_solution_puts_the_tool_on_the_target`](../tests/test_properties.py) | test | pass |
| [`test_ik_refuses_targets_out_of_reach`](../tests/test_properties.py) | test | pass |
| [`test_numerical_ik_reaches_any_pose_the_arm_can_reach`](../tests/test_properties.py) | test | pass |

### ARM-TRJ-01

**Planned moves start and stop smoothly.** Every planned move must start and end at rest (zero velocity and acceleration) and must never overshoot the goal.

| Evidence | Kind | Result |
|---|---|---|
| [`test_starts_at_start_and_ends_at_goal`](../tests/test_trajectory.py) | test | pass |
| [`test_starts_and_stops_gently`](../tests/test_trajectory.py) | test | pass |
| [`test_never_overshoots`](../tests/test_trajectory.py) | test | pass |
| [`test_planned_moves_start_and_end_at_rest_and_never_overshoot`](../tests/test_properties.py) | test | pass |

### ARM-CTL-01

**The arm tracks a planned move accurately.** On a 3-second move with no faults, tracking error must stay within 1 degree and the arm must end within 0.1 degrees of the goal.

| Evidence | Kind | Result |
|---|---|---|
| [arm_nominal](../scenarios/arm_nominal.yaml) | scenario | pass (expected PASS, got PASS) |
| [`test_tuned_pid_tracks_closely`](../tests/test_pid.py) | test | pass |

### ARM-CTL-02

**Motor torque stays within its limit.** The controller must never command more than the 50 Nm actuator limit, and its integral term must not wind up while saturated.

| Evidence | Kind | Result |
|---|---|---|
| [arm_nominal](../scenarios/arm_nominal.yaml) | scenario | pass (expected PASS, got PASS) |
| [arm_sensor_noise](../scenarios/arm_sensor_noise.yaml) | scenario | pass (expected PASS, got PASS) |
| [`test_output_is_limited_and_integral_does_not_wind_up`](../tests/test_pid.py) | test | pass |
| [`test_pid_never_commands_more_than_the_torque_limit`](../tests/test_properties.py) | test | pass |

### ARM-ROB-01

**Robust to noisy joint sensors.** With encoder noise of 0.005 rad, tracking error must stay within 1.5 degrees and the arm must end within 0.6 degrees of the goal.

| Evidence | Kind | Result |
|---|---|---|
| [arm_sensor_noise](../scenarios/arm_sensor_noise.yaml) | scenario | pass (expected PASS, got PASS) |

### ARM-ROB-02

**Holds a payload three times heavier with no steady error.** With three times the normal gravity load, the arm must still end within 0.1 degrees of the goal. If the load triples in the middle of a move, the arm must stay within 1.5 degrees of its path. A controller without an integral term must be shown to fail this.

| Evidence | Kind | Result |
|---|---|---|
| [arm_heavy_payload](../scenarios/arm_heavy_payload.yaml) | scenario | pass (expected PASS, got PASS) |
| [arm_pd_heavy_payload](../scenarios/arm_pd_heavy_payload.yaml) | scenario | pass (expected FAIL, got FAIL) |
| [arm_payload_pickup](../scenarios/arm_payload_pickup.yaml) | scenario | pass (expected PASS, got PASS) |
| [`test_pd_leaves_steady_error_under_load_but_pid_removes_it`](../tests/test_pid.py) | test | pass |

### ARM-ROB-03

**Copes with weak or briefly failing motors.** With motors delivering only 30% of the commanded torque, the arm must still end within 0.2 degrees of the goal. If one motor cuts out for 100 ms, the arm must stay within 1.5 degrees of its path and still finish on target.

| Evidence | Kind | Result |
|---|---|---|
| [arm_weak_motor](../scenarios/arm_weak_motor.yaml) | scenario | pass (expected PASS, got PASS) |
| [arm_motor_dropout](../scenarios/arm_motor_dropout.yaml) | scenario | pass (expected PASS, got PASS) |

### ARM-ROB-04

**Encoder calibration errors are visible in verification.** A miscalibrated encoder (0.02 rad offset) cannot be corrected by feedback, so verification must detect the resulting final error instead of passing it.

| Evidence | Kind | Result |
|---|---|---|
| [arm_encoder_bias](../scenarios/arm_encoder_bias.yaml) | scenario | pass (expected FAIL, got FAIL) |

### ARM-ROB-05

**Rides through a short sensor dropout.** If every joint reading freezes for up to 20 ms, the arm must stay within 1.5 degrees of its path. A longer freeze (100 ms) must be shown to throw the arm off course, because that is the case the stale-data watchdog (ARM-SAF-02) exists for.

| Evidence | Kind | Result |
|---|---|---|
| [arm_sensor_dropout](../scenarios/arm_sensor_dropout.yaml) | scenario | pass (expected PASS, got PASS) |
| [arm_long_sensor_freeze](../scenarios/arm_long_sensor_freeze.yaml) | scenario | pass (expected FAIL, got FAIL) |

### ARM-ROB-06

**One wild sensor reading does not disturb the arm.** A single control step with a reading 0.2 rad wrong must not push the arm more than 1 degree off its path, and the torque kick it causes must stay within the 50 Nm limit.

| Evidence | Kind | Result |
|---|---|---|
| [arm_sensor_spike](../scenarios/arm_sensor_spike.yaml) | scenario | pass (expected PASS, got PASS) |

### ARM-TIM-01

**Stable with up to 10 ms of control latency.** With torque commands arriving 10 ms late, the arm must track as well as it does with no delay (error within 1 degree, final error within 0.1 degrees).

| Evidence | Kind | Result |
|---|---|---|
| [arm_control_delay](../scenarios/arm_control_delay.yaml) | scenario | pass (expected PASS, got PASS) |

### ARM-REL-01

**Reliable across random moves, payloads and sensor noise.** Over random goals, payloads from 1 to 3 times normal and encoder noise up to 0.004 rad, at least 95% of moves must track within 2 degrees, settle within 0.3 degrees and stay inside the torque limit, shown with 95% confidence.

| Evidence | Kind | Result |
|---|---|---|
| [arm_random_moves](../campaigns/arm_random_moves.yaml) | campaign | pass (expected PASS, got PASS) |

### ARM-SAF-01

**Unsafe commands are rejected before they run.** A trajectory must be rejected if it breaks a joint limit or speed limit, contains NaN, jumps suddenly, or puts the tool below the table.

| Evidence | Kind | Result |
|---|---|---|
| [`test_normal_trajectory_is_accepted`](../tests/test_safety.py) | test | pass |
| [`test_joint_limit_is_rejected`](../tests/test_safety.py) | test | pass |
| [`test_too_fast_is_rejected`](../tests/test_safety.py) | test | pass |
| [`test_nan_is_rejected`](../tests/test_safety.py) | test | pass |
| [`test_sudden_jump_is_rejected`](../tests/test_safety.py) | test | pass |
| [`test_tool_below_table_is_rejected`](../tests/test_safety.py) | test | pass |
| [`test_any_non_number_in_a_command_is_rejected`](../tests/test_properties.py) | test | pass |

### ARM-SAF-02

**The arm safe-stops when something goes wrong while moving.** The safety monitor must stop the arm, within its braking limits, on a large tracking error, over-speed, a NaN reading or stale sensor data, and must stay stopped until reset.

| Evidence | Kind | Result |
|---|---|---|
| [`test_safe_stop_brakes_within_limits`](../tests/test_safety.py) | test | pass |
| [`test_monitor_stops_on_tracking_error_and_latches`](../tests/test_safety.py) | test | pass |
| [`test_monitor_stops_on_over_speed`](../tests/test_safety.py) | test | pass |
| [`test_monitor_stops_on_nan_reading`](../tests/test_safety.py) | test | pass |
| [`test_watchdog_stops_when_data_goes_stale`](../tests/test_safety.py) | test | pass |
| [`test_safe_stop_always_brakes_forwards`](../tests/test_properties.py) | test | pass |

### FLT-NAV-01

**Robots find the shortest route around shelves.** The planner must return a shortest route that avoids shelves and walls, and must report when no route exists.

| Evidence | Kind | Result |
|---|---|---|
| [`test_path_goes_around_a_shelf`](../tests/test_planner.py) | test | pass |
| [`test_unreachable_goal_returns_empty_path`](../tests/test_planner.py) | test | pass |
| [`test_astar_matches_dijkstra_and_expands_fewer_cells`](../tests/test_planner.py) | test | pass |
| [`test_astar_finds_a_shortest_valid_route_on_any_map`](../tests/test_properties.py) | test | pass |
| [`test_distance_maps_belong_to_their_own_map`](../tests/test_properties.py) | test | pass |

### FLT-SAF-01

**Robots never collide under traffic control.** With reservation-based traffic control, no two robots may occupy or swap the same cell at the same time, at normal load and at rush hour. Without traffic control, verification must detect the collisions.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_nominal](../scenarios/fleet_nominal.yaml) | scenario | pass (expected PASS, got PASS) |
| [fleet_rush_hour_four_drop_offs](../scenarios/fleet_rush_hour_four_drop_offs.yaml) | scenario | pass (expected PASS, got PASS) |
| [fleet_no_traffic_control](../scenarios/fleet_no_traffic_control.yaml) | scenario | pass (expected FAIL, got FAIL) |
| [`test_head_on_swap_is_not_allowed`](../tests/test_traffic.py) | test | pass |
| [`test_planner_waits_for_a_crossing_robot`](../tests/test_traffic.py) | test | pass |
| [`test_busy_fleet_with_reservations_never_collides`](../tests/test_traffic.py) | test | pass |
| [`test_booked_routes_never_collide_on_any_map`](../tests/test_properties.py) | test | pass |
| [`test_any_fleet_up_to_full_capacity_never_collides_or_runs_flat`](../tests/test_properties.py) | test | pass |

### FLT-ENR-01

**No robot runs out of battery.** Robots must never strand with an empty battery, must refuse trips they cannot return from, and must share chargers one robot at a time.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_nominal](../scenarios/fleet_nominal.yaml) | scenario | pass (expected PASS, got PASS) |
| [fleet_breakdowns_recovery](../scenarios/fleet_breakdowns_recovery.yaml) | scenario | pass (expected PASS, got PASS) |
| [`test_energy_aware_policy_refuses_a_trip_it_cannot_return_from`](../tests/test_fleet_sim.py) | test | pass |
| [`test_only_one_robot_per_charger`](../tests/test_fleet_sim.py) | test | pass |
| [`test_energy_aware_fleet_never_strands_but_naive_low_threshold_does`](../tests/test_fleet_sim.py) | test | pass |
| [`test_any_fleet_up_to_full_capacity_never_collides_or_runs_flat`](../tests/test_properties.py) | test | pass |
| [`test_breakdowns_never_leave_a_robot_with_a_flat_battery`](../tests/test_properties.py) | test | pass |

### FLT-PRF-01

**Six robots keep up with 250 orders per hour.** At 250 orders per hour, six robots must deliver at least 220 per hour, with at most 15 orders waiting at the end and 95% of orders picked up within 150 seconds.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_nominal](../scenarios/fleet_nominal.yaml) | scenario | pass (expected PASS, got PASS) |
| [`test_manager_delivers_every_order_at_light_load`](../tests/test_jobs_allocation.py) | test | pass |

### FLT-PRF-02

**Eight robots handle rush hour with four drop-offs.** At 450 orders per hour, eight robots with four drop-off stations must deliver at least 400 per hour, with 95% of orders picked up within 120 seconds. Across random rush hours of 380 to 500 orders per hour, at least 95% must end with the queue under control (95% confidence), and the same rush hour with only two stations must be shown to fail.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_rush_hour_four_drop_offs](../scenarios/fleet_rush_hour_four_drop_offs.yaml) | scenario | pass (expected PASS, got PASS) |
| [fleet_rush_hour](../campaigns/fleet_rush_hour.yaml) | campaign | pass (expected PASS, got PASS) |
| [fleet_rush_hour_two_drop_offs](../campaigns/fleet_rush_hour_two_drop_offs.yaml) | campaign | pass (expected FAIL, got FAIL) |
| [`test_more_drop_offs_deliver_more_when_stations_are_the_bottleneck`](../tests/test_fleet_sizing.py) | test | pass |

### FLT-PRF-03

**The fleet catches up after a demand surge.** After ten minutes at double the normal order rate, six robots must work through the queue by the end of the hour (at most 15 orders waiting), with no collisions.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_demand_surge](../scenarios/fleet_demand_surge.yaml) | scenario | pass (expected PASS, got PASS) |

### FLT-REL-01

**Reliable through a working day.** Over random hours with 150 to 300 orders per hour and random breakdowns, at least 90% of hours must have no more than 2 collisions, no robot running flat and fewer than 20 orders left waiting, shown with 95% confidence.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_working_day](../campaigns/fleet_working_day.yaml) | campaign | pass (expected PASS, got PASS) |

### FLT-ALC-01

**Orders go to the best robots.** Optimal allocation must find the lowest total travel cost and must never give an order to a robot whose battery cannot finish it.

| Evidence | Kind | Result |
|---|---|---|
| [`test_greedy_vs_optimal_on_a_classic_case`](../tests/test_jobs_allocation.py) | test | pass |
| [`test_allocators_respect_the_battery_check`](../tests/test_jobs_allocation.py) | test | pass |
| [`test_optimal_allocation_never_drives_further_than_greedy`](../tests/test_properties.py) | test | pass |

### FLT-REC-01

**The fleet recovers from robot breakdowns.** When robots break down (MTBF 30 min, 5 min repair), the watchdog must detect them and the manager must re-plan and re-queue their work, keeping collisions to at most 2 per hour and stranding none. Without recovery, verification must detect the extra collisions.

| Evidence | Kind | Result |
|---|---|---|
| [fleet_breakdowns_recovery](../scenarios/fleet_breakdowns_recovery.yaml) | scenario | pass (expected PASS, got PASS) |
| [fleet_breakdowns_no_recovery](../scenarios/fleet_breakdowns_no_recovery.yaml) | scenario | pass (expected FAIL, got FAIL) |
| [fleet_single_breakdown](../scenarios/fleet_single_breakdown.yaml) | scenario | pass (expected PASS, got PASS) |
| [`test_broken_robot_freezes_goes_silent_and_is_repaired`](../tests/test_faults.py) | test | pass |
| [`test_recovery_hands_an_unpicked_order_to_the_queue`](../tests/test_faults.py) | test | pass |
| [`test_recovery_replans_robots_that_would_drive_into_the_broken_one`](../tests/test_faults.py) | test | pass |

### FLT-CPP-01

**The C++ planner gives exactly the same answers as Python.** Routes and whole simulations must be identical with the C++ and the Python planner, so either can be used.

| Evidence | Kind | Result |
|---|---|---|
| [`test_grid_astar_matches_python`](../tests/test_cpp_core.py) | test | pass |
| [`test_space_time_astar_matches_python`](../tests/test_cpp_core.py) | test | pass |
| [`test_whole_simulation_is_identical_with_either_backend`](../tests/test_cpp_core.py) | test | pass |
| [`test_cpp_planner_matches_python_on_any_map`](../tests/test_properties.py) | test | pass |

### VER-INP-01

**Bad test files are rejected with a clear message.** A malformed scenario or requirements file must be rejected with a message that says what to fix, never a Python crash, whatever it contains.

| Evidence | Kind | Result |
|---|---|---|
| [`test_scenario_parser_rejects_bad_files_cleanly`](../tests/test_properties.py) | test | pass |
| [`test_requirements_parser_rejects_bad_files_cleanly`](../tests/test_properties.py) | test | pass |
| [`test_invalid_scenarios_explain_the_problem`](../tests/test_verify.py) | test | pass |
| [`test_bad_requirements_are_explained`](../tests/test_trace.py) | test | pass |

### VER-REG-01

**Performance never gets quietly worse.** Every push must be compared with the accepted baseline metrics. A change that makes any tracked metric worse beyond its tolerance must fail CI, even if all requirements still pass.

| Evidence | Kind | Result |
|---|---|---|
| [`test_degraded_controller_passes_its_requirements_but_fails_the_baseline`](../tests/test_baseline.py) | test | pass |
| [`test_compare_judges_each_direction`](../tests/test_baseline.py) | test | pass |
| [`test_shipped_policy_covers_every_tracked_metric`](../tests/test_baseline.py) | test | pass |
