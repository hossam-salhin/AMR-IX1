# AMR-IX1 Engineering Log

## 2026-09-23 — Session 1

### Goal
Reorganize the repository structure without affecting the working ROS 2 simulation and navigation system.

### What we changed
- Moved obsolete navigation and world files into `legacy/`.
- Renamed navigation map files to clearer project-specific names.
- Moved analysis scripts into `scripts/analysis/`.
- Updated Gazebo and Navigation launch files to use the current project world and map.
- Updated the global costmap inflation configuration used during navigation testing.
- Removed an inactive `use_astar` configuration entry from the active planner configuration.

### Validation
- ROS 2 workspace built successfully.
- Gazebo launched successfully.
- AMR spawned correctly.
- Navigation launched successfully.
- Main AMR-IX1 map loaded successfully.
- Repository working tree was clean after the changes.

### Git
Commit:
`18a80cc — chore(repo): reorganize project structure`

Pushed successfully to GitHub.

### Decision
The repository cleanup is complete. Future navigation experiments will be developed separately from this cleanup commit.

### Next Step
Continue navigation validation and investigate remaining navigation behavior, particularly goal orientation and performance on the main inspection map.


## 2026-09-25 — session 2 (Navigation Goal Orientation Validation)

### Goal
Validate the final navigation pose after investigating the incorrect final yaw behavior.

### Runtime Test Configuration
The following parameters were changed temporarily at runtime from the terminal and were NOT yet committed to the YAML configuration:

- `GridBased.use_final_approach_orientation = false`
- `general_goal_checker.xy_goal_tolerance = 0.10 m`
- `general_goal_checker.yaw_goal_tolerance = 0.10 rad`

### Test Map
The navigation test was performed using `testing_map.yaml` instead of the main inspection map.

This map was selected as a lighter validation environment to maintain more stable RTF while investigating and validating the final goal orientation behavior.

The main inspection map remains the primary project map and was not replaced by the testing map.

### Gazebo Test Environment
The navigation validation was run in the dedicated warehouse test environment.

The Gazebo launch configuration was updated to:
- Use the project `models` directory for Gazebo model resources.
- Launch `tugbot_warehouse.sdf`.
- Spawn the AMR at the corresponding warehouse test starting pose.

These launch changes are part of the validation environment used during the navigation orientation investigation.

### Test Goal
RViz `/goal_pose`:

- x = 21.884 m
- y = -28.465 m
- yaw = 0.89°

### Settling
A 1-second settling delay was added to the test script before reading the final `map -> base_link` transform.

### Final Result
- Nav2 status: `SUCCEEDED`
- Position error: **0.089 m (89 mm)**
- Yaw error: **5.39°**
- XY tolerance: 0.10 m (100 mm)
- Yaw tolerance: 0.10 rad (~5.73°)

Both final errors were within the temporary runtime tolerances.

### A/B Test Finding
With `GridBased.use_final_approach_orientation = true`, the final path orientation caused a large final yaw error of approximately **52.89°**.

With the parameter set to `false` at runtime, the same goal produced a final yaw error of **5.39°** after the 1-second settling period.

### Decision
The runtime test supports keeping `GridBased.use_final_approach_orientation = false` for the next navigation validation.

The YAML configuration has NOT been changed yet. The runtime parameter changes should be made persistent only after the navigation behavior is fully validated.

### Next Step
Before making persistent configuration changes, continue controlled navigation validation and then update the YAML and commit the validated configuration.

## 2026-09-26 — Session 3 (Navigation Goal Orientation & Tolerance Validation)

### Objective

Finalize the navigation goal orientation behavior and validate practical position/yaw goal tolerances.

### Goal Orientation Investigation

The previous configuration used:

```yaml
use_final_approach_orientation: true
```

A controlled A/B test was performed using the same navigation goal.

#### Result with `use_final_approach_orientation = true`

- Position error: approximately `0.128 m`
- Yaw error: approximately `53.35°`
- Nav2 result: `SUCCEEDED`

Inspection of the final planned path showed that the path orientation near the goal differed significantly from the requested goal orientation.

#### Result with `use_final_approach_orientation = false`

Using the same goal:

- Position error: approximately `0.128 m`
- Yaw error: approximately `8.42°`
- Nav2 result: `SUCCEEDED`

The large final yaw error observed with the previous configuration was strongly associated with `use_final_approach_orientation = true`.

### Second Goal Validation

A second goal with a different requested orientation was tested to verify that the behavior was not specific to the first goal.

Target:

- Position: approximately `(20.5, -28.0)`
- Yaw: `90°`

Final measured pose:

- Position: approximately `(20.534, -28.174)`
- Yaw: approximately `95.63°`

Results:

- Position error: approximately `0.177 m`
- Yaw error: approximately `5.63°`

The robot successfully reached the second goal with a final orientation close to the requested orientation.

### Persistent Configuration Changes

Based on the controlled tests, the planner configuration was changed from:

```yaml
use_final_approach_orientation: true
```

to:

```yaml
use_final_approach_orientation: false
```

The goal checker tolerances were then reduced.

Previous values:

```yaml
xy_goal_tolerance: 0.15
yaw_goal_tolerance: 0.15
```

Validated values:

```yaml
xy_goal_tolerance: 0.10
yaw_goal_tolerance: 0.10
```

### Final Tolerance Validation

The same navigation goal was tested after restarting the navigation stack with the new persistent configuration.

Final action result:

- Nav2 result: `SUCCEEDED`
- Position error: `0.104 m`
- Yaw error: `3.95°`

A subsequent stable TF measurement after the robot had completely stopped showed:

- Position: approximately `(21.768, -28.426)`
- Yaw: approximately `-2.76°`
- Position error: approximately `0.123 m`
- Yaw error: approximately `3.65°`

The difference between the action-result measurement and the later TF measurement is due to the measurements being taken at different times after the navigation action completed.

### Final Validated Configuration

```yaml
general_goal_checker:
  plugin: "nav2_controller::SimpleGoalChecker"
  xy_goal_tolerance: 0.10
  yaw_goal_tolerance: 0.10
  stateful: true
```

Planner:

```yaml
use_final_approach_orientation: false
```

### Decision

The validated configuration will be kept as the current navigation baseline.

Further reduction of goal tolerances is not justified at this stage because the observed positional error can still vary around the 10 cm target. Additional tuning can be considered later if improved localization or control accuracy is required.

### Engineering Conclusion

The final goal orientation issue was investigated using controlled navigation tests and an A/B comparison of the planner's final approach orientation behavior.

Disabling `use_final_approach_orientation` reduced the observed final yaw error from approximately `53°` to single-digit degrees across multiple goals while maintaining comparable positional accuracy.

The goal checker tolerances were subsequently reduced to:

- `0.10 m` XY tolerance
- `0.10 rad` yaw tolerance (~`5.7°`)

The navigation goal orientation and tolerance configuration is now considered validated for the current simulation baseline.


## 2026-09-28 — Session 4 (Dynamic Obstacle Replanning Investigation)

### Objective

Investigate Nav2 behavior when previously unknown obstacles block a corridor entrance and determine how dynamic LiDAR observations affect the global and local costmaps and path replanning.

### Test Setup

- Navigation stack: Nav2
- Global planner: SmacPlanner2D
- Local controller: Regulated Pure Pursuit
- LiDAR topic: `/lidar`
- Obstacle type: two simulated cubes placed near a corridor entrance
- A small gap was intentionally left between the two cubes
- Robot footprint:
  `[[0.42,0.51],[0.42,-0.51],[-0.42,-0.51],[-0.42,0.51]]`

### Relevant Costmap Configuration

Global costmap:
- `rolling_window: false`
- Plugins:
  - `static_layer`
  - `obstacle_layer`
  - `inflation_layer`
- Obstacle source: `/lidar`
- `clearing: true`

Local costmap:
- `rolling_window: true`
- Configured width/height: `5 m × 5 m`
- Obstacle source: `/lidar`
- `clearing: true`
- `inflation_radius: 0.45 m`

> Note: During the live investigation, the local costmap was temporarily expanded to `7 m × 7 m` using runtime parameters to test whether a larger observation window would eliminate the path switching. The larger window did not resolve the behavior. The persistent configuration was kept at `5 m × 5 m`.

### Observations

1. When the robot was far from the obstacle pair, the global costmap contained obstacle inflation and Nav2 was able to plan toward the corridor.

2. As the robot moved toward the obstacle pair, the observed obstacle/inflation representation in the global costmap changed depending on the robot pose and LiDAR visibility.

3. When the robot approached the obstacle pair from another direction, parts of the previously visible inflation disappeared from the global costmap.

4. The local costmap showed the obstacle currently visible within the LiDAR observation area, but the complete inflated representation was not always visible around the obstacle pair.

5. With the goal placed inside the blocked corridor, the global path repeatedly switched between the left and right sides of the obstacle pair.

6. In some runs, the robot remained almost stationary because the path changed repeatedly before meaningful movement could occur.

7. In another run, the robot eventually committed to one side, but continued replanning as it approached the obstacles.

8. The global planner publishes `/plan` at approximately `0.93 Hz` under normal conditions, corresponding to roughly one plan per `1.07 s`.

9. During the problematic run, large gaps appeared in `/plan` publication, with observed intervals reaching approximately `3.55 s`, `5.68 s`, and `7.70 s`.

10. Increasing the local costmap from `3 m × 3 m` to `7 m × 7 m` during runtime did not eliminate the path-switching behavior.

### Current Interpretation

The behavior is reproducible and is associated with dynamic obstacle observations from the LiDAR being incorporated into the global costmap while obstacle clearing/raytracing changes the observed obstacle representation as the robot moves.

The global planner subsequently replans using the changing costmap and may select different candidate paths around the obstacle pair.

However, the exact root cause of the repeated left/right path switching has **not yet been isolated**. In particular, it has not yet been conclusively determined whether the dominant factor is:

- LiDAR clearing/raytracing,
- obstacle persistence in the global costmap,
- planner replanning behavior,
- the narrow gap between the obstacles,
- or interaction between the planner, controller, and behavior tree.

The local costmap was persistently changed from 3 m × 3 m to 5 m × 5 m for the current navigation configuration. This change did not resolve the observed path-switching behavior.

### Result

**Status: Investigation ongoing / root cause not yet isolated.**

The dynamic obstacle test is considered a reproducible limitation/failure case and will be investigated separately from the previously validated navigation baseline.

## 2026-09-29 — session 5 (Dynamic Obstacle Replanning Investigation)

### Goal
Investigate the repeated left/right path oscillation observed when Nav2 encounters dynamic obstacles blocking a corridor entrance.

### What We Changed

- Tested dynamic obstacle avoidance using two simulated cubes placed near the corridor entrance.
- Increased local costmap `width` and `height` at runtime up to `8 × 8`.
- Increased `observation_persistence` for both local and global obstacle layers at runtime.
- Tested obstacle-layer `clearing` behavior.
- Increased SmacPlanner2D `cost_travel_multiplier` from `2.0` to `5.0`.
- Verified the global costmap using the full `/global_costmap/costmap_raw` data instead of the truncated default ROS 2 topic output.

### Validation

The global costmap was confirmed to contain actual lethal and inflated obstacle cells:

- Total cells: `937,791`
- Lethal cells (`254`): `20,491`
- Inscribed cells (`253`): `151,377`
- Free cells (`0`): `332,616`
- Costed cells (`1–252`): `433,307`

This confirms that LiDAR obstacle marking and costmap obstacle representation are working.

However, the dynamic navigation behavior remained unchanged.

Observed behavior:

1. The planner initially generates a path around one side of the obstacle.
2. As the robot approaches that route, the path becomes blocked.
3. Nav2 replans toward the opposite side.
4. The new path may pass through or very close to the inflated region on the opposite side.
5. As the robot approaches the new route, the planner changes the path again.
6. The robot repeatedly switches between the two sides, producing left/right path oscillation.
7. In some attempts, the robot nearly stopped or interacted physically with the simulated obstacle.
8. RPP also reported collision detection during some attempts.

Increasing local costmap size, obstacle persistence, and SmacPlanner2D cost weighting did not resolve the behavior.

### Problems / Findings

- The issue is not simply caused by missing obstacle marking.
- Lethal obstacle cells (`254`) are present in the global costmap.
- Increasing `observation_persistence` only made obstacle information remain visible for longer; it did not prevent the planner from selecting the opposite inflated region.
- Increasing the local costmap size did not change the oscillation.
- Increasing `cost_travel_multiplier` from `2.0` to `5.0` did not produce a meaningful improvement.
- The remaining problem appears to involve the interaction between dynamic costmap updates, global replanning, inflated costs, and controller/recovery behavior.

### Decision

Stop parameter tuning for this issue temporarily.

The current evidence is sufficient to investigate the underlying Nav2 planning/replanning behavior instead of continuing to modify costmap parameters blindly.

A deeper analysis will be performed before making further configuration changes.

### Next Step

Analyze the dynamic-obstacle behavior with an external ROS2/Nav2 review and identify the highest-probability root causes and the minimum number of targeted experiments required to resolve the issue.

## 2026-10-01 — session 6 (Dynamic Obstacle Replanning Stabilization)

### Goal

Continue the dynamic-obstacle navigation investigation from the previous sessions and identify a practical, stable configuration for global replanning around the simulated obstacle pair.

The objective was not to find mathematically optimal Nav2 parameters, but to obtain a sufficiently stable engineering configuration that can be validated further during the remaining simulation work and later adapted to the real robot.

### Previous Investigation Summary

The dynamic-obstacle scenario consists of two simulated cubes positioned near a corridor entrance.

The previously observed behavior was:

1. The global planner initially selected one side of the obstacle pair.
2. As the robot approached, LiDAR visibility and obstacle representation changed.
3. The inflated obstacle regions in the global costmap changed with the robot pose.
4. The planner could select the opposite side.
5. Repeated replanning sometimes caused left/right path switching.
6. In some runs the robot remained almost stationary while the planner/controller repeatedly reacted to the changing path.
7. Increasing the local costmap size, obstacle persistence, and `cost_travel_multiplier` did not resolve the behavior.
8. The exact problem was therefore considered to involve the interaction between obstacle observation, costmap updates, global replanning, and controller behavior.

### Experiment 6A — Raytrace Range

The effect of `raytrace_max_range` was investigated separately for the global and local costmaps.

The initial baseline was:

* Global costmap: `raytrace_max_range = 3.0 m`
* Local costmap: `raytrace_max_range = 3.0 m`

The value was then changed to:

* Global costmap: `raytrace_max_range = 2.7 m`
* Local costmap: `raytrace_max_range = 3.0 m`

`obstacle_max_range` was explicitly set to `2.5 m` for both costmaps. This matches the previously observed/default effective value and was not intended as an additional behavioral change.

### Experiment 6A Results

The global-only `2.7 m` configuration produced noticeably more stable behavior than the previous `3.0 m` configuration.

Two independent runs were performed.

Observed behavior:

1. The robot approached the obstacle pair.
2. Obstacle inflation appeared in the global costmap.
3. The planner changed to the alternative entrance.
4. The robot was able to continue toward the new route instead of repeatedly switching between both sides.
5. A second goal was sent farther away.
6. After reaching that goal, the original goal was sent again.
7. When the robot approached the obstacle pair again, the inflation representation was initially absent or had cleared.
8. The obstacles were then detected and represented again.
9. The planner selected the alternative route quickly.
10. The same general behavior was observed in both runs.

The global-only `2.7 m` configuration therefore appeared more stable than `3.0 m` in this scenario.

### Decision from Experiment 6A

Keep the following configuration as the current working navigation configuration:

```yaml
# local costmap
raytrace_max_range: 3.0

# global costmap
raytrace_max_range: 2.7
```

No further raytrace tuning was performed after this point.

The value `2.7 m` is considered a practical simulation configuration rather than a theoretically optimal or hardware-final value. Real LiDAR behavior, sensor noise, latency, obstacle geometry, and robot motion may require further adjustment during hardware integration.

---

### Experiment 6B — Distance-Based Global Replanning

The next suspected contributor was the frequency of global replanning.

The baseline behavior tree used:

```xml
<RateController hz="1.0">
```

which caused global planning to be triggered periodically.

A custom navigation behavior tree was introduced using:

```xml
<DistanceController distance="0.75">
```

The intention was to reduce excessive reactions to small costmap changes while still allowing the planner to reconsider the route after the robot had moved a meaningful distance.

### Custom Behavior Tree

The current custom BT contains the following navigation pipeline:

```text
DistanceController (0.75 m)
        ↓
ComputePathToPose
        ↓
SmoothPath (simple_smoother)
        ↓
FollowPath
```

The recovery section retains:

* Global/local costmap clearing
* Spin recovery
* Wait recovery
* BackUp recovery

The smoothed path is passed to `FollowPath` through:

```text
{smoothed_path}
```

rather than directly using the raw planner path.

### Experiment 6B Results

Two independent runs were performed using the combined working configuration.

Observed behavior:

1. The obstacle inflation became significantly more stable.
2. The global path no longer changed continuously in response to small changes in the costmap.
3. After selecting a route, the robot continued following that route for a meaningful distance.
4. Replanning occurred after the robot progressed along the current route rather than continuously.
5. When a genuinely better route became available, a new path was generated and the robot changed to it.
6. The previous left/right oscillation was substantially reduced.
7. The same general behavior was observed in two separate runs.

This represents a significant improvement over the previous repeated path-switching behavior.

### Current Working Configuration

The current navigation configuration for this dynamic-obstacle scenario is:

```text
Global costmap:
    obstacle_max_range: 2.5 m
    raytrace_max_range: 2.7 m
    inflation_radius: 2.5 m
    cost_scaling_factor: 1.5

Local costmap:
    obstacle_max_range: 2.5 m
    raytrace_max_range: 3.0 m
    inflation_radius: 0.45 m
    cost_scaling_factor: 2.0

Global replanning:
    DistanceController distance: 0.75 m

Path processing:
    SimpleSmoother

Planner:
    SmacPlanner2D
    cost_travel_multiplier: 2.0
```

The persistent local costmap configuration remains:

```text
5 m × 5 m
```

The previously tested `7 m × 7 m` and `8 m × 8 m` local costmap sizes were runtime experiments and did not resolve the path-switching behavior.

### Engineering Interpretation

The results support the following interpretation:

The original instability was not caused by a single missing obstacle or an inability of SmacPlanner2D to find an alternative route.

Instead, the behavior was strongly associated with the interaction between:

* LiDAR obstacle observation and clearing,
* changing obstacle/inflation representation,
* global costmap updates,
* frequent global replanning,
* and controller execution of continuously changing paths.

Reducing the global raytrace range from `3.0 m` to `2.7 m` produced a more stable global obstacle representation in the tested scenario.

Replacing periodic replanning with distance-based replanning then reduced the sensitivity of the navigation behavior to small intermediate costmap changes.

The addition of path smoothing is part of the current custom BT configuration and was tested together with the distance-based replanning configuration. Therefore, the current results do not isolate the individual contribution of `DistanceController` and `SmoothPath`.

### Decision

The current configuration is accepted as the **working simulation configuration** for the dynamic-obstacle scenario.

No further parameter optimization will be performed for this issue unless a new reproducible navigation problem appears.

The goal is not to exhaustively optimize every Nav2 parameter in simulation. Future problems will be treated as separate engineering issues and investigated only when they produce an observable failure or regression.

### Important Limitation

This configuration is not considered final hardware tuning.

The real AMR may exhibit different behavior due to:

* LiDAR measurement noise,
* sensor update rate,
* processing latency,
* wheel slip,
* odometry drift,
* real obstacle geometry,
* motor/controller response,
* floor friction,
* and differences between simulated and physical dynamics.

The current values should therefore be treated as the **validated simulation baseline**, to be revalidated and adjusted during hardware integration if required.

### Status

**Dynamic obstacle replanning investigation: Working simulation configuration established.**

The previous repeated left/right path oscillation has been substantially reduced in two independent runs using the current configuration.

Further investigation is deferred unless the behavior regresses or a new related failure is observed.

# Session 7 — Final Goal Orientation, Navigation Tuning, and Simulation Baseline
Date: 2026-10-05

## 1. Session Objective

The objective of Session 7 was to investigate the remaining navigation issue where the robot could reach the goal position but sometimes struggled to complete the final goal orientation, especially when a large heading rotation was required.

The investigation followed the established engineering workflow:

Observation → Measurement → Hypothesis → One Experiment → Result → Decision

The goal was not to blindly tune Nav2 parameters, but to determine whether the behavior was caused by navigation configuration, controller behavior, replanning, or simulation physics.

---

## 2. Starting Point

Session 7 started from the clean repository baseline:

e1e84cd — fix(navigation): stabilize dynamic obstacle replanning

The robot was already able to:

- Navigate to predefined goals.
- Use AMCL localization.
- Generate and follow global paths.
- Replan around dynamic obstacles.
- Complete the previously validated 3-waypoint inspection mission.
- Capture RGB/thermal inspection data.
- Generate inspection logs.
- Use the custom navigation behavior tree.
- React to dynamic obstacles using the previously validated DistanceController configuration.

The remaining issue was primarily related to final goal orientation.

---

## 3. Initial Final-Rotation Problem

Observed behavior:

- The robot generally reached the correct goal position.
- Final orientation was sometimes completed successfully.
- In open areas, final orientation was generally achievable.
- In constrained/corridor situations, final rotation could become unstable.
- Large required heading changes were more problematic than smaller rotations.
- The robot could sometimes rotate correctly and sometimes oscillate.
- During problematic runs, the robot could move slightly while attempting to rotate.
- Continuous replanning could then produce a new path and interfere with the final rotation.

The issue was therefore investigated as a navigation/controller/replanning problem rather than immediately assuming a single parameter was responsible.

---

## 4. Progress Checker Experiment

Original configuration:

movement_time_allowance: 5.0

This could cause the controller to declare insufficient progress while the robot was still performing a legitimate final heading adjustment.

Experiment:

movement_time_allowance:
5.0 → 15.0 seconds

Result:

- The robot was given enough time to complete heading adjustment.
- Premature progress failure during final heading adjustment was reduced.
- Open-space goals could complete more reliably.

Decision:

KEEP

Current value:

movement_time_allowance: 15.0

---

## 5. XY Goal Tolerance Investigation

Original value:

xy_goal_tolerance: 0.10 m

The tight XY tolerance increased sensitivity to small physical/simulation movements during final rotation.

Experiments included increasing the tolerance through multiple values.

Observed trend:

- 0.10 m → noticeable oscillation.
- 0.15 m → limited improvement.
- 0.20 m → noticeable improvement.
- 0.25–0.40 m → substantially reduced final-position oscillation.

The current selected value is:

xy_goal_tolerance: 0.25 m

Decision:

KEEP 0.25 m as the current simulation baseline.

This is an engineering trade-off for the current simulation and is not being treated as a universal final hardware value.

---

## 6. RPP Final Approach / Rotation Parameters

The following RPP-related parameters were tested as part of the final-approach investigation:

max_linear_decel:
1.0 → 1.5

approach_velocity_scaling_dist:
0.6 m

min_approach_linear_velocity:
0.05 m/s

rotate_to_heading_min_angle:
0.78 rad ≈ 45 degrees

The changes were tested rather than being added blindly.

Observed result:

- The parameters affected the final approach and final-heading behavior.
- Their effect was visible not only for very large rotations but also for smaller final-angle cases.
- The resulting behavior became more controllable in a number of goal orientations.
- However, the changes did not completely eliminate the large-angle behavior.

Decision:

KEEP the tested configuration as the current simulation baseline.

Current relevant configuration:

max_linear_decel: 1.5
approach_velocity_scaling_dist: 0.6
min_approach_linear_velocity: 0.05
rotate_to_heading_min_angle: 0.78

---

## 7. Final Rotation Evidence

During problematic rotations, /cmd_vel showed that the robot did not always perform a perfectly stationary pure rotation.

Observed command behavior included:

- angular velocity in the positive direction,
- small forward linear velocity,
- angular velocity reduction,
- angular velocity reversal,
- negative rotation,
- later correction back toward the target heading.

This demonstrated that the controller was capable of producing translational motion while the robot was attempting to achieve final orientation.

The goal pose itself remained stable while the path/controller behavior could change during continuous replanning.

---

## 8. Continuous Replanning Observation

During problematic final rotations, the controller repeatedly received new paths.

Typical observation:

Passing new path to controller.

This occurred approximately every 1–1.4 seconds in the continuous-replanning configuration.

This supported the hypothesis that final rotation, small translational drift, and replanning could interact with each other.

However, the evidence was not sufficient to claim that replanning alone was the root cause.

---

## 9. Behavior Tree Experiments

### 9.1 SmoothPath Experiment

A SmoothPath stage was temporarily introduced between path planning and path following.

Conceptually:

ComputePathToPose
→ SmoothPath
→ FollowPath

The smoothed path was stored in a separate blackboard variable and then passed to FollowPath.

Observed problems included:

- repeated SmoothPath processing,
- very high BT activity,
- messages such as:
  "Received a path to smooth.",
- Behavior Tree tick-rate warnings,
- controller loop timing problems,
- Failed to make progress,
- instability during navigation.

The experiment was therefore abandoned.

The current BT does NOT use SmoothPath.

Current structure:

DistanceController
→ ComputePathToPose
→ FollowPath

with the existing recovery structure.

Decision:

REMOVE SmoothPath.

---

## 10. DistanceController Investigation

The DistanceController value used in the custom BT was previously:

distance = 0.75 m

During dynamic-obstacle investigation, this was experimentally reduced.

Tested value:

distance = 0.35 m

Result:

Two independent successful runs showed:

- faster route reaction,
- less time spent approaching the obstacle before replanning,
- safer distance from the simulated obstacle,
- no collision in the tested scenario.

Decision:

KEEP

Current BT value:

DistanceController distance="0.35"

This is considered the practical dynamic-obstacle baseline.

---

## 11. Alternative Behavior Tree Experiment

An installed Nav2 behavior tree was tested that replans only when the goal is updated.

Conceptually:

GoalUpdatedController
→ ComputePathToPose
→ FollowPath

Result:

The alternative BT did not provide a meaningful improvement for the observed final-rotation problem.

The previous custom BT was therefore restored.

Decision:

KEEP the custom BT.

---

## 12. Current Custom Behavior Tree

Current structure:

NavigateRecovery
└── NavigateWithReplanning
    ├── DistanceController distance="0.35"
    │   └── ComputePathToPose
    └── FollowPath
        └── recovery / local costmap clearing

Recovery actions remain available through the existing RecoveryFallback structure.

SmoothPath is NOT part of the current BT.

---

## 13. Large-Angle Rotation Result

After the above experiments:

- Goal position is reached reliably.
- Final rotation works well for many smaller and medium heading changes.
- Rotations up to approximately 110 degrees were observed to behave acceptably.
- Larger final rotations can still produce oscillation/drift in Gazebo.

The remaining behavior appears strongly related to the simulated skid-steer robot's physical response during rotation.

Possible contributing factors include:

- wheel-ground friction,
- skid-steer lateral slip,
- Gazebo contact dynamics,
- wheel inertia,
- collision/contact behavior,
- small translational drift during rotation.

This has NOT been proven to be exclusively a Gazebo physics issue.

It is therefore documented as the current engineering hypothesis rather than a confirmed root cause.

---

## 14. Engineering Decision

The team decided to STOP further parameter tuning of the large-angle final-rotation behavior in simulation at this stage.

Reason:

The robot already demonstrates the required navigation functionality, while the remaining issue is strongly coupled to simulated skid-steer dynamics.

The real robot will use different:

- wheel-ground contact,
- friction,
- wheel inertia,
- motor/controller dynamics,
- mechanical compliance,
- drivetrain behavior.

Therefore, continuing to optimize Gazebo-specific behavior without hardware validation has diminishing engineering value.

The issue will be revisited during physical robot integration if it appears on the real platform.

---

## 15. Current Navigation Baseline

Important current values:

Progress checker:

required_movement_radius: 0.3
movement_time_allowance: 15.0

Goal checker:

xy_goal_tolerance: 0.25
yaw_goal_tolerance: 0.10
stateful: true

RPP:

desired_linear_vel: 0.3
max_linear_accel: 1.0
max_linear_decel: 1.5
approach_velocity_scaling_dist: 0.6
min_approach_linear_velocity: 0.05
lookahead_dist: 0.5
min_lookahead_dist: 0.3
max_lookahead_dist: 0.8
use_velocity_scaled_lookahead_dist: false
use_rotate_to_heading: true
rotate_to_heading_angular_vel: 1.0
max_angular_accel: 2.0
rotate_to_heading_min_angle: 0.78

SmacPlanner2D:

tolerance: 0.25
downsample_costmap: false
use_astar: false
allow_unknown: true
max_iterations: 1000000
max_on_approach_iterations: 1000
use_final_approach_orientation: false
minimum_turning_radius: 0.01
cost_travel_multiplier: 2.0

Custom BT:

DistanceController distance: 0.35 m

---

## 16. Session 7 Conclusion

Session 7 successfully narrowed the final-orientation problem and produced a stable practical navigation baseline.

The main conclusions are:

1. Increasing movement_time_allowance from 5 s to 15 s improved final-heading completion.
2. Increasing XY goal tolerance reduced sensitivity to small translational drift.
3. RPP final-approach parameters affected both small and large final-angle behavior.
4. SmoothPath was not beneficial and was removed.
5. DistanceController = 0.35 m remains the preferred dynamic-obstacle value.
6. The alternative goal-update-only BT did not solve the problem.
7. The custom BT remains the project baseline.
8. Large-angle rotation instability remains in some Gazebo scenarios.
9. The issue is now considered a hardware-validation item rather than a blocker for continuing the software project.
10. Further blind Nav2 tuning is intentionally stopped.

NEXT STEP:
Continue with the next AMR-IX1 project phase rather than spending more time on Gazebo final-rotation tuning.

## Session 8 — Camera Stand Joint Limit / Trajectory Control Investigation

**Date:** 2026-10-05
**Component:** `cam_stand_joint` / camera stand
**Status:** Investigation closed for now — not a project blocker

### Objective

Investigate why `cam_stand_joint` could move normally inside its allowed range but, when commanded through the CLI `JointTrajectoryController` to exactly its upper joint limit, it could become unresponsive to subsequent commands until the Gazebo simulation was restarted.

### Configuration

* Joint type: `revolute`
* Axis: `Y`
* Lower limit: `-0.7854 rad` (~`-45°`)
* Upper limit tested:

  * `0.0 rad`
  * `0.01 rad`
  * `0.2 rad`
* Controller:

  * `joint_trajectory_controller/JointTrajectoryController`
* Command interface:

  * `cam_stand_joint/position`
* Hardware interface:

  * available and claimed
* ROS 2: Humble
* Gazebo: Fortress

### Verified Controller Path

`ros2 control list_controllers` confirmed:

```text
cam_stand_controller    joint_trajectory_controller/JointTrajectoryController    active
```

Hardware interface:

```text
cam_stand_joint/position [available] [claimed]
```

A failed reverse command after reaching the upper limit showed:

```text
reference = -0.4
desired  = -0.4
output   = -0.4
actual   = +upper_limit
```

Therefore, the `JointTrajectoryController` was receiving and generating the requested command correctly. The failure was not caused by the trajectory command itself or by a lost/claimed command interface.

### Controlled Experiments

With `upper = 0.01 rad`:

```text
0       → -0.4       PASS
-0.4    → 0          PASS
0       → +0.005     PASS
+0.005  → -0.4       PASS
0       → +0.01      PASS
+0.01   → -0.4       FAIL
```

After reaching the exact upper limit, the joint remained at the upper boundary and did not respond to a reverse CLI trajectory until Gazebo was restarted.

The upper limit was then increased to `+0.2 rad`:

```text
0       → +0.2       PASS
+0.2    → -0.4       FAIL
```

This showed that simply increasing the positive margin did not eliminate the CLI trajectory behavior when the exact upper boundary was reached.

### Important Additional Test — `rqt_joint_trajectory`

The same joint was then controlled using the slider in `rqt_joint_trajectory`.

Result:

* Smooth movement in both directions.
* Movement to the positive upper limit (`+0.2 rad`) worked.
* Movement back from the upper limit worked normally.
* Movement to the negative lower limit (`-0.7854 rad`) also worked.
* Returning from the negative limit worked normally.
* No permanent lock was observed.

### Conclusion

The camera stand joint itself is functioning correctly in simulation:

* Joint definition is valid.
* Y-axis orientation is valid.
* Full intended negative range is reachable.
* Positive movement is possible.
* Both physical joint limits can be reached.
* The joint can recover from both limits when controlled through `rqt_joint_trajectory`.

The previously observed lock appears to be specific to the current CLI/JTC + Gazebo interaction when the joint reaches the exact upper limit. It has **not** been proven to be a Gazebo bug and is **not considered a project blocker at this stage**.

No further controller changes will be made based on this behavior during Session 8.

### Decision

Keep the current `JointTrajectoryController` configuration unchanged for now.

Treat the observed CLI/limit behavior as:

> **Known simulation behavior / open investigation — non-blocking**

The issue can be revisited later if it appears during:

1. integration with the actual robot,
2. higher-level camera inspection behavior,
3. automated camera positioning,
4. or final simulation validation.

Since `rqt_joint_trajectory` demonstrates correct bidirectional behavior at both limits, further debugging of this issue is deferred.

### Session 8 Result

**Camera stand joint control: FUNCTIONALLY VERIFIED in simulation.**

The joint can:

* move through the intended range,
* reach the upper limit,
* return from the upper limit,
* reach the lower limit,
* and return from the lower limit.

**Session 8 closed.**


## Session 9 — Thermal Camera Simulation & Visualization

### Objective

Develop and verify a usable thermal-camera simulation pipeline for AMR-IX1, including:

* Gazebo Fortress thermal sensor configuration.
* Raw thermal image inspection and temperature conversion.
* Thermal properties for simulated inspection objects.
* Local copies of modified Gazebo models.
* ROS 2 thermal visualization.
* Fixed absolute temperature display range.
* Integration with the main Gazebo launch workflow.

### Initial Thermal Camera Behavior

The thermal camera was already publishing a ROS 2 image on:

`/thermal/image`

The initial raw image was:

* `sensor_msgs/msg/Image`
* `mono8`
* `160 × 120`
* approximately `5 Hz`

The first raw image contained a uniform pixel value of `96`.

This initially raised the possibility that the thermal sensor was not responding to the simulated environment.

Direct Gazebo inspection confirmed that the topic was being published correctly.

### Thermal Sensor Configuration

The thermal camera was configured using the Gazebo Fortress thermal sensor with:

* Horizontal FOV: `0.9599 rad`
* Resolution: `160 × 120`
* Image format: `L8`
* Near clip: `0.1 m`
* Far clip: `30 m`
* Update rate: `5 Hz`
* Minimum temperature: `223.15 K` (`-50°C`)
* Maximum temperature: `673.15 K` (`400°C`)
* Thermal resolution: `3.0 K/pixel`

The raw Gazebo topic was verified using the Fortress `ign` CLI.

### Raw Temperature Conversion

The raw pixel values were investigated numerically instead of treating the image as a normal grayscale image.

The verified conversion for the current configuration is:

`T_C = pixel × 3.0 - 273.15`

For example:

* Pixel `96` → `14.85°C`
* Pixel `100` → `26.85°C`
* Pixel `110` → `56.85°C`

This confirmed that the initial uniform value of `96` represented valid thermal data rather than a failed sensor.

### Thermal Properties for Simulated Objects

To create meaningful temperature variation in the thermal image, thermal properties were added to simulated objects.

The Gazebo Fortress thermal system plugin was used:

```xml
<plugin filename="ignition-gazebo-thermal-system" name="gz::sim::systems::Thermal">
  <temperature>330.0</temperature>
</plugin>
```

The configured temperature was:

`330.0 K ≈ 56.85°C`

The thermal property was placed inside the relevant model `<visual>` element.

The following objects were configured:

* `pallet_box_mobile`
* `shelf`

After this modification, the raw thermal image contained multiple temperature values.

A verified diagnostic result was:

* Minimum: `14.85°C`
* Maximum: `56.85°C`
* Mean: `23.25°C`
* Pixels below `10°C`: `0`
* Pixels at or above `10°C`: `19,200`

Since `160 × 120 = 19,200`, this also confirmed that the complete thermal frame was being received.

### Local Gazebo Models

Because the shelf and pallet models were modified, local copies were created inside the project repository instead of modifying the downloaded Fuel cache.

The local models are stored under:

`src/amr_ix1_gazebo/models/`

The modified world references use local model URIs such as:

`model://shelf`

and:

`model://pallet_box_mobile`

The Gazebo launch file was configured to include the project models directory in `IGN_GAZEBO_RESOURCE_PATH`.

### Model Directory Issue

The downloaded Fuel shelf model originally had the following structure:

```text
shelf/
└── 1/
    ├── model.sdf
    ├── model.config
    ├── meshes/
    └── thumbnails/
```

For the current `model://shelf` configuration, this structure did not resolve as required.

The contents of the version directory were moved one level upward so that the working structure became:

```text
shelf/
├── model.sdf
├── model.config
├── meshes/
└── thumbnails/
```

The local `model://shelf` reference then worked correctly.

This behavior was documented as an important local-model pitfall.

### Thermal Visualization Package

A new ROS 2 Python package was created:

`amr_ix1_thermal`

The package contains the `thermal_visualizer` node.

Its responsibilities are intentionally separated from the thermal sensor itself.

Input:

`/thermal/image`

Outputs:

* `/thermal/image_color`
* `/thermal/legend`

The visualizer converts the raw pixel values into Celsius using the verified thermal resolution and then maps the resulting temperature to a custom dense Ironbow-like color palette.

### Display Range Decision

The thermal sensor range and visualization range were intentionally kept independent.

Sensor range:

`-50°C → 400°C`

Current display range:

`10°C → 70°C`

The visualization uses a fixed absolute range rather than normalizing every frame independently.

This preserves consistent color meaning between different frames.

For example, approximately `50°C` is always mapped to the same part of the palette while the display range remains unchanged.

A horizontal temperature legend was added with labels every `5°C` from `10°C` to `70°C`.

### Launch Integration

The thermal visualization package was integrated into the main Gazebo launch workflow.

The main launch now starts:

* Gazebo Fortress.
* Thermal camera simulation.
* ROS 2 thermal image bridge.
* Local modified Gazebo models.
* `thermal_visualizer`.
* Colorized thermal output.
* Thermal temperature legend.

The thermal image bridge uses:

`/thermal/image@sensor_msgs/msg/Image[ignition.msgs.Image`

The integrated launch was verified successfully.

`ros2 node list | grep thermal` returned:

`/thermal_visualizer`

The thermal visualizer was also verified independently using its own launch file.

### Verification

The following parts of the thermal pipeline were functionally verified:

1. Gazebo thermal sensor publication.
2. Raw `/thermal/image` data.
3. Raw pixel-to-temperature conversion.
4. Thermal properties on simulated models.
5. Local `model://` references.
6. ROS 2 thermal image bridge.
7. `amr_ix1_thermal` visualizer.
8. `/thermal/image_color` publication.
9. `/thermal/legend` publication.
10. Integrated Gazebo launch.

The thermal camera produced visible temperature differences after thermal properties were added to the simulated objects.

### Important Design Decisions

The following decisions were made during this session:

* Keep raw thermal data available independently from visualization.
* Keep sensor temperature range independent from display range.
* Use fixed absolute display limits instead of per-frame normalization.
* Keep modified Gazebo models inside the repository.
* Keep thermal visualization in a dedicated ROS 2 package.
* Use the raw thermal image as the reference for numerical temperature analysis.

### Known Limitations

The current thermal system is intended for simulation and development.

Current limitations include:

* Thermal model temperatures are currently embedded in model SDF files.
* Multiple instances of the same modified model therefore share the same configured temperature.
* The visualization range is currently defined in the Python implementation rather than exposed as ROS 2 parameters.
* The thermal palette is a custom Ironbow-like palette rather than a calibrated representation of a specific physical camera.
* Physical thermal-camera integration and calibration remain future work.

### Session 9 Result

**Thermal camera simulation and visualization: FUNCTIONALLY VERIFIED in simulation.**

The AMR-IX1 thermal pipeline can now:

* publish raw thermal data from Gazebo Fortress,
* convert raw thermal pixels into temperature values,
* represent different temperatures on simulated objects,
* use repository-local modified Gazebo models,
* generate a fixed-range colorized thermal image,
* publish a temperature legend,
* and start as part of the normal Gazebo simulation workflow.

**Session 9 closed.**

# Session 10 — Mission-Level Inspection Pipeline

**Date:** 2026-10-06
**Project:** AMR-IX1
**Focus:** Mission-level waypoint navigation, inspection capture, and data logging

---

## Objective

The objective of this session was to move from individual Nav2 waypoint testing toward a complete mission-level inspection workflow.

The intended workflow is:

```text
Nav2 Navigation
      ↓
Reach Inspection Station
      ↓
Verify Robot Pose / Stability
      ↓
Capture RGB + Thermal
      ↓
Log Inspection Data
      ↓
Move to Next Station
```

The main goal was to create the software structure required for autonomous inspection missions while preserving the existing Nav2 navigation stack.

---

## 1. Mission Package Architecture

A new ROS 2 Python package was created:

```text
amr_ix1_mission
```

The package is responsible for mission-level logic rather than low-level navigation.

Current structure:

```text
src/amr_ix1_mission/
├── amr_ix1_mission/
│   ├── __init__.py
│   ├── waypoint_recorder.py
│   └── inspection_mission.py
├── config/
│   └── inspection_waypoints.yaml
├── package.xml
├── setup.py
├── setup.cfg
└── resource/
    └── amr_ix1_mission
```

The design intentionally keeps responsibilities separated:

- `amr_ix1_navigation` → Nav2 configuration, maps, behavior trees, navigation launch.
- `amr_ix1_mission` → inspection stations, mission sequencing, image capture, CSV logging, and future inspection logic.

This avoids duplicating or replacing Nav2's planner/controller functionality.

---

## 2. Waypoint Recorder

A reusable waypoint recorder was implemented using TF.

The recorder obtains the robot pose from:

```text
map → base_footprint
```

and converts the robot orientation quaternion into yaw.

A background ROS 2 spinning thread was required so that TF callbacks continue to be processed while the recorder waits for user input.

The recorder successfully produced five inspection stations.

---

## 3. Inspection Waypoints

The current inspection route contains five stations:

```yaml
station_1:
  x: 7.560826
  y: -24.631884
  yaw: -3.095337
  camera_pitch: 0.0

station_2:
  x: 9.218530
  y: -26.900869
  yaw: -0.101776
  camera_pitch: 0.0

station_3:
  x: 16.751226
  y: -18.635774
  yaw: 3.082719
  camera_pitch: 0.0

station_4:
  x: 21.358959
  y: -7.663277
  yaw: 3.043311
  camera_pitch: 0.0

station_5:
  x: 14.199006
  y: 5.960183
  yaw: 3.104432
  camera_pitch: 0.0
```

The `camera_pitch` field was introduced for future integration with the camera stand trajectory controller.

The camera stand itself has already been verified independently.

---

## 4. Individual Waypoint Validation

Before integrating the mission script, all five stations were tested individually using Nav2's `/navigate_to_pose` action.

Results:

```text
Station 1 → SUCCEEDED
Station 2 → SUCCEEDED
Station 3 → SUCCEEDED
Station 4 → SUCCEEDED
Station 5 → SUCCEEDED
```

This confirmed that the recorded poses are reachable using the current navigation configuration.

The tests also confirmed that the current Nav2 frame configuration is consistent:

```text
global_frame: map
robot_base_frame: base_footprint

AMCL:
global_frame_id: map
base_frame_id: base_footprint

Local costmap:
global_frame: odom
robot_base_frame: base_footprint
```

---

## 5. Inspection Mission Node

The first complete mission-level node was implemented:

```text
inspection_mission.py
```

The node uses:

```python
BasicNavigator
TaskResult
CvBridge
OpenCV
TF2
YAML
CSV
```

The navigation interface is based on Nav2 Simple Commander.

`goToPose()` is used for each inspection station, and the mission checks the resulting `TaskResult`.

Nav2's Simple Commander API is designed specifically for using Nav2 as a Python library and provides `goToPose()`, `isTaskComplete()`, `getFeedback()`, and `getResult()` for this type of application.

---

## 6. RGB + Thermal Capture

The mission subscribes to:

```text
/camera/image
/thermal/image
```

After navigation, the current implementation saves:

```text
station_N_rgb.png
station_N_thermal.png
```

The thermal visualization topic remains separate:

```text
/thermal/image_color
```

so the mission can preserve the raw thermal image while visualization is handled independently.

---

## 7. Inspection Run Organization

Each mission execution creates a unique result directory:

```text
inspection_runs/YYYYMMDD_HHMMSS/
```

Example:

```text
inspection_runs/20261006_163232/
```

The directory contains:

```text
inspection_log.csv

station_1_rgb.png
station_1_thermal.png

station_2_rgb.png
station_2_thermal.png

station_3_rgb.png
station_3_thermal.png

station_4_rgb.png
station_4_thermal.png

station_5_rgb.png
station_5_thermal.png
```

This provides a clean separation between different inspection runs and creates the basis for later inspection-data analysis.

---

## 8. First Full Mission Execution

The complete five-station mission was executed successfully.

Command:

```bash
cd ~/ROS2_Master_Journey/AMR_inspection
source install/setup.bash
ros2 run amr_ix1_mission inspection_mission
```

Mission result:

```text
station_1 → navigation SUCCEEDED → RGB + thermal saved
station_2 → navigation SUCCEEDED → RGB + thermal saved
station_3 → navigation SUCCEEDED → RGB + thermal saved
station_4 → navigation SUCCEEDED → RGB + thermal saved
station_5 → navigation SUCCEEDED → RGB + thermal saved
```

Therefore, the complete high-level pipeline has been demonstrated:

```text
Waypoint configuration
        ↓
Nav2 goal
        ↓
Navigation result
        ↓
Image acquisition
        ↓
CSV logging
        ↓
Next station
```

---

## 9. CSV Logging

The mission generates:

```text
inspection_log.csv
```

with the following fields:

```text
station
target_x
target_y
target_yaw
camera_pitch
actual_x
actual_y
actual_yaw
navigation_result
capture_result
timestamp
```

The first complete mission successfully recorded:

```text
navigation_result = SUCCEEDED
capture_result = saved
```

for all five stations.

---

## 10. Identified Issue — Pose Verification and Capture Timing

The first full mission exposed an important integration issue.

The current sequence is effectively:

```text
Nav2 → SUCCEEDED
       ↓
Immediate capture
       ↓
Next station
```

This is not yet sufficient for a reliable inspection system.

During the first mission, the robot sometimes appeared to continue settling/rotating immediately after Nav2 reported success. This was especially noticeable during final orientation changes.

The mission also failed to retrieve the actual robot pose through TF during capture:

```text
Could not read actual pose:
"map" passed to lookupTransform argument target_frame does not exist.
```

As a result, the following CSV fields were empty during this run:

```text
actual_x
actual_y
actual_yaw
```

This is considered an integration issue rather than a navigation failure.

The underlying Nav2 navigation action itself returned:

```text
SUCCEEDED
```

for all five stations.

---

## 11. Required Mission-Level Stabilization

The next implementation step is to change the mission logic from:

```text
Nav2 SUCCEEDED
      ↓
Capture
```

to:

```text
Nav2 SUCCEEDED
      ↓
Wait for valid TF
      ↓
Read actual robot pose
      ↓
Check distance from target
      ↓
Check orientation error
      ↓
Check pose stability over consecutive samples
      ↓
Capture RGB + thermal
      ↓
Next station
```

The stabilization condition should be based on actual robot state rather than an arbitrary fixed delay.

This is important because the purpose of the mission is inspection, so the robot must be sufficiently settled before the image and thermal data are associated with a station.

---

## 12. Nav2 Lifecycle Observation

The mission currently calls:

```python
navigator.lifecycleShutdown()
```

at the end of execution.

This explains why Nav2 and localization nodes shut down after the mission finishes.

`lifecycleShutdown()` explicitly sends a shutdown request to the Nav2 lifecycle-managed nodes; therefore this behavior is expected rather than a mission crash.

For the final architecture, lifecycle ownership should be reviewed so that the mission node does not unnecessarily shut down the navigation stack when the mission completes.

---

## 13. Current Status

### Completed

- [x] Created `amr_ix1_mission` package.
- [x] Implemented waypoint recorder.
- [x] Recorded five inspection stations.
- [x] Added YAML-based station configuration.
- [x] Verified all five waypoints individually with Nav2.
- [x] Implemented mission-level navigation.
- [x] Integrated RGB image capture.
- [x] Integrated thermal image capture.
- [x] Added per-run result directories.
- [x] Added CSV inspection logging.
- [x] Executed a complete five-station mission.
- [x] Confirmed navigation succeeded at all five stations.
- [x] Confirmed RGB + thermal data were saved at all five stations.

### Remaining

- [ ] Investigate why Nav2 reports `SUCCEEDED` while the final measured yaw can exceed the configured yaw tolerance.
- [ ] Verify which Nav2 Goal Checker/controller state is used to determine `SUCCEEDED`.
- [ ] Decide whether a mission-level stabilization wait is still required before inspection capture.
- [ ] Re-run the complete five-station mission after the final navigation/pose behavior is understood.
- [ ] Verify resulting images against the manually tested station captures.
- [ ] Review and finalize CSV data.
- [ ] Final documentation and Git cleanup.

---

## Session 10 Conclusion

Session 10 successfully moved AMR-IX1 from individual navigation tests toward a complete mission-level autonomous inspection architecture.

The first end-to-end mission demonstrated that the robot can:

```text
Load inspection stations
        ↓
Navigate to each station
        ↓
Receive successful Nav2 results
        ↓
Capture RGB data
        ↓
Capture thermal data
        ↓
Save inspection results
        ↓
Continue to the next station
```

The main remaining issue is **not waypoint navigation itself**, but the mission-level requirement to verify the robot's final pose and stability before associating sensor data with an inspection station.

Therefore, the next session will focus on **pose verification + stabilization + final validated inspection capture**, followed by final documentation and repository cleanup.

# Session 11 — Post-SUCCEEDED TF Stability and Final Yaw Verification

### Objective

Determine whether the mission Python node reads the robot pose too early after Nav2 reports `SUCCEEDED`, and verify whether the robot continues moving significantly after the goal is reported successful.

A controlled experiment was added to the local mission script for **Station 1 and Station 5 only**:

```text
Nav2 Goal SUCCEEDED
        ↓
TF sample 0
        ↓ 1 second
TF sample 1
        ↓ 1 second
TF sample 2
        ↓ 1 second
TF sample 3
        ↓
Calculate total position/yaw change
```

`navigator.lifecycleShutdown()` was removed from the end of the mission because shutting down Nav2/AMCL would remove the `map → odom` portion of the TF chain and prevent a valid post-shutdown `map → base_footprint` measurement.

### Full Mission Result

The five-station mission completed successfully.

All five stations reported:

```text
navigation succeeded
RGB + thermal saved
```

### Station 1 — Post-SUCCEEDED Stability

Samples:

```text
TF sample 0: (7.348, -24.693, -172.70 deg)
TF sample 1: (7.351, -24.713, -173.33 deg)
TF sample 2: (7.351, -24.713, -173.33 deg)
TF sample 3: (7.351, -24.713, -173.33 deg)
```

Total change over the four samples:

```text
delta_position = 0.0198 m
delta_yaw      = -0.623 deg
```

The robot therefore settled almost immediately after `SUCCEEDED`, with only about 2 cm and 0.6 degrees of change over the three-second observation period.

Final measured pose used by the mission:

```text
actual = (7.351, -24.713, -173.33 deg)
target = (7.561, -24.632, -177.35 deg)
position_error = 0.225 m
yaw_error = 4.02 deg
```

### Station 5 — Post-SUCCEEDED Stability

Samples:

```text
TF sample 0: (14.189, 6.138, -173.24 deg)
TF sample 1: (14.213, 6.209, -172.32 deg)
TF sample 2: (14.213, 6.209, -172.32 deg)
TF sample 3: (14.213, 6.209, -172.32 deg)
```

Total change:

```text
delta_position = 0.0750 m
delta_yaw      = 0.920 deg
```

Most of the settling occurred within the first second; the pose remained unchanged for the following two samples.

Final measured pose:

```text
actual = (14.213, 6.209, -172.32 deg)
target = (14.199, 5.960, 177.87 deg)
position_error = 0.250 m
yaw_error = 9.81 deg
```

### Independent TF Verification

After the mission, Station 5 was independently checked using:

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

The reported pose matched the mission measurement:

```text
Translation: [14.213, 6.209, 0.000]
RPY: [-172.318 deg]
```

This independently confirms that the mission's TF reading was not caused by an incorrect or stale pose calculation.

### Important Angle Convention

The Station 5 actual yaw is reported as:

```text
-172.32 deg
```

while the target is:

```text
177.87 deg
```

These are angles on a circular domain. `-172.32 deg` is equivalent to `187.68 deg` as an orientation representation.

Therefore the shortest angular difference is:

```text
187.68 - 177.87 = 9.81 deg
```

The `5.55 deg` value would only result from incorrectly treating the actual yaw as `+172.32 deg`.

### Session 11 Conclusion

The experiment strongly indicates that the main yaw-error issue is **not caused by the Python mission reading the pose too early after `SUCCEEDED`**.

Evidence:

1. Station 1 became stable after approximately one second.
2. Station 5 became stable after approximately one second.
3. Python and `tf2_echo` reported the same Station 5 pose.
4. The remaining Station 5 yaw error was approximately `9.81 deg`, despite the robot already being stable.

Therefore, the next investigation should focus on **why Nav2 reports `SUCCEEDED` at a pose whose measured final yaw can exceed the configured `yaw_goal_tolerance`**, rather than immediately modifying navigation parameters.

No Nav2 parameters were changed during this experiment.

The experimental post-`SUCCEEDED` TF measurement code was retained for reproducibility and is included in this session commit.

## Session 12 — Inspection Camera Lifecycle and Waypoint Recording
**Date:** 2026-10-12

### Objective
Complete the camera stand workflow for the autonomous inspection mission and
support recording station-specific camera pitch alongside robot waypoints.

### Changes
- `inspection_mission.py`: initialize the camera stand to neutral (`0.0 rad`)
  after Nav2 becomes active; set the configured camera pitch at each station;
  verify pitch using `/joint_states`; include actual pitch and pitch error in
  the inspection CSV; return the camera stand to neutral after the station loop.
- `waypoint_recorder.py`: read camera stand joint feedback and allow the user
  to enter a camera pitch in degrees when recording a waypoint; save the
  measured pitch in radians in the waypoint output.
- `inspection_waypoints.yaml`: retain camera pitch values for all six stations.
  Stations 1–5 use `0.0 rad`; station 6 uses `-0.555723 rad`.

### Verification
- Python syntax checks passed for both modified Python files.
- YAML parsing passed and confirmed six stations.
- `git diff --check` passed.
- Runtime mission `20261012_020829` completed all six stations successfully.
- RGB and thermal images were saved at all six stations.
- Station 6 requested pitch: `-0.555723 rad` (`-31.84 deg`).
- Station 6 measured pitch: `-0.548216 rad` (`-31.41 deg`), approximately
  `0.43 deg` error.
- Runtime logs confirmed the neutral command at mission start and the return
  to neutral at mission end.

### Decision
Accept the camera lifecycle and waypoint camera-pitch changes as the Session 12
simulation baseline. This run verifies the normal mission-completion path;
neutralization after an unexpected exception has not been verified.

## Session 13 — Factory SDF Optimization, Physics Timestep & SLAM Validation

**Date:** 2026-10-14

### Objective
Improve Gazebo Fortress simulation performance while preserving factory geometry relevant to AMR navigation, then validate the updated environment through SLAM and navigation testing.

### Engineering Problem
The factory simulation was running below the desired real-time performance. Initial simplification of the factory SDF produced some improvement, but investigation of the physics configuration revealed a substantially larger performance effect from the physics maximum step size.

### Changes
- Simplified the factory SDF from approximately 4,000 lines to approximately 1,500 lines.
- Removed collision geometry for selected elevated pipes considered irrelevant to the robot's collision envelope.
- Reduced wall collision height from 6 m to 3 m while retaining the original visual geometry.
- Consolidated adjacent wall collision geometry into larger collision blocks.
- Removed selected columns from the collision environment while retaining important columns inside rooms.
- Tested physics `max_step_size` values of `0.001`, `0.002`, and `0.01` seconds.
- Selected `max_step_size = 0.002` seconds as the current configuration.

### Evidence and Validation
- The simplified factory map remained visually consistent with the original factory layout.
- The resulting SLAM map represented the main walls, corridors, rooms, columns, and internal machinery.
- Small machinery features appeared small because of the overall map scale; they corresponded to objects in the factory.
- Observed RTF was approximately 97–100% with `max_step_size = 0.002` seconds.
- Increasing `max_step_size` to `0.01` seconds also produced near-real-time performance.
- Reverting to `0.001` seconds reproduced the earlier performance problem, supporting the conclusion that physics timestep size is a major performance factor.
- A `NavigateToPose` goal was tested against the updated map, and the user reported that the map was working very well.

### Engineering Interpretation
The physics timestep size had a substantial observed effect on simulation performance. Increasing the step size reduces the number of physics updates required per simulated second, lowering computational load but potentially affecting simulation fidelity.

The value `0.002` seconds is retained as the current engineering choice because it provided near-real-time performance without adopting the larger `0.01`-second step.

SDF simplification also reduces model complexity, but the observed performance results do not establish that it was the primary source of improvement.

### Decision
- Keep the simplified factory SDF.
- Keep `max_step_size = 0.002` seconds as the current configuration.
- Retain the newly generated SLAM map for subsequent navigation validation.
- Avoid further performance tuning unless new evidence identifies a specific problem.

### Remaining Verification
- Confirm that the final collision geometry prevents passage through all relevant walls and columns.
- Continue validating navigation across representative corridors and rooms.
- Confirm the ROS 2 Bag recording is complete and usable if it is to be included in the session deliverables.

### Session Outcome
The factory environment was simplified, simulation performance improved substantially after adjusting the physics timestep, and a new SLAM map consistent with the factory layout was generated. The updated environment is ready for continued navigation validation.

### Next Step
Review the changed SDF, physics configuration, map artifacts, ROS 2 Bag artifacts, and engineering log before committing Session 13.

## Session 14 — SLAM Video & Project Showcase
**Date:** 2026-10-14

### Objective
Prepare and publish a technical progress update demonstrating AMR-IX1 SLAM mapping in the simulated factory environment.

### Work Completed
- Replayed the recorded ROS 2 Bag from Session 13.
- Opened RViz and displayed the recorded map and robot model using the existing robot description launch file.
- Confirmed that the recorded `/joint_states` topic was publishing at approximately 46 Hz during playback.
- Reviewed the recorded data and confirmed that the Bag contains `/lidar`, `/tf`, `/clock`, `/joint_states`, and `/map` topics.
- Edited the screen recording to include:
  - A factory environment overview with the robot moving through the simulation.
  - Selected SLAM mapping footage, with the mapping segment sped up.
  - A final view of the generated map in RViz.
- Removed unnecessary footage and audio.
- Exported the final video as `AMR_SLAM_v2.mp4`.

### Video Export
- Resolution: 1280 × 720 (720p).
- Frame rate: 30 FPS.
- Video codec: H.264.
- Pixel format: YUV420p.
- Reported video bitrate: approximately 682 kbps.
- Duration of the original edited export (`AMR_SLAM.mp4`): 169.667 seconds. The final version's duration was not separately verified in this session.

### LinkedIn Publication
- Published a project progress update introducing the SLAM mapping process in AMR-IX1.
- Included a short project overview and a link to the GitHub repository.
- Kept the video silent, without background music.
- Positioned the publication as a follow-up to the initial AMR-IX1 introduction post.

### Results
- The SLAM video was exported and published on LinkedIn.
- The publication focuses on the simulated factory, the mapping process, and the resulting map in RViz.
- No new navigation performance tests or physical robot tests were conducted during this session.

### Next Steps
- Prepare a separate video demonstrating Nav2 autonomous navigation and waypoint-based inspection missions.
- Publish the navigation update in approximately 3–5 days.
- Continue documenting the transition from simulation to the physical AMR-IX1 platform.

## Session 15 — Mission Diagnostics & Final Goal Orientation Investigation

**Date:** 2026-10-18

### Objective
Improve inspection mission diagnostics, separate waypoint configurations for the main and testing maps, and investigate inconsistent final robot orientation after Nav2 reports goal completion.

### Engineering Problem
Mission-level logs showed discrepancies between Nav2 goal completion and the robot's measured final pose, particularly in yaw. The investigation required recording TF data around goal completion and evaluating a modified goal-checking implementation.

### Changes
- Added the `amr_ix1_diagnostics` ROS 2 Python package.
- Implemented `tf_logger.py` to record timestamped transforms from `map` to `base_footprint`.
- Separated waypoint configurations into:
  - `inspection_waypoints_main_map.yaml`
  - `inspection_waypoints_testing_map.yaml`
- Updated `inspection_mission.py` to load the main-map waypoint configuration.
- Updated `setup.py` to install both waypoint configuration files.
- Updated the Nav2 goal checker configuration:
  - Plugin: `nav2_controller::StoppedGoalChecker`
  - `xy_goal_tolerance`: `0.25`
  - `yaw_goal_tolerance`: `0.10`
  - `stateful`: `false`
  - `trans_stopped_velocity`: `0.25`
  - `rot_stopped_velocity`: `0.25`
- Added `tf_logs/` and the local backup of `nav2_params.yaml` to `.gitignore`.

### Evidence and Validation
- The diagnostic package was discovered successfully by `colcon list`.
- The `amr_ix1_diagnostics` and `amr_ix1_mission` packages built successfully.
- The complete workspace build finished successfully with all seven packages.
- Two post-change mission runs were reviewed:
  - Mission `20261018_160715`: reported post-success yaw errors ranged from approximately 1.13° to 5.31°.
  - Mission `20261018_162430`: reported post-success yaw errors ranged from approximately 1.42° to 5.01°.
- All reported post-success yaw errors in these two runs were below the configured `yaw_goal_tolerance` equivalent of approximately 5.73°.
- TF traces were recorded to support further investigation of the robot pose around goal completion.

### Engineering Interpretation
The two reviewed mission runs showed improved agreement between the reported final yaw and the configured yaw tolerance. However, post-success pose measurements do not necessarily represent the exact pose evaluated internally by the goal checker at the instant of completion.

A modified `nav2_controller` implementation was tested separately in an external workspace. The modification sets the stored goal pose timestamp to zero before transforming it, so the transform uses the latest available TF data. The observed mission results were encouraging, but the underlying cause has not been conclusively established.

The modified controller source has not yet been integrated into the AMR-IX1 repository as part of this session.

### Decision
- Keep the separate main-map and testing-map waypoint configurations.
- Keep the new mission diagnostic package.
- Retain the current `StoppedGoalChecker` configuration for further validation.
- Preserve TF diagnostic traces locally while excluding them from normal Git tracking.
- Keep the modified `nav2_controller` integration as a separate task until the source, patch, and reproducible build procedure are reviewed.

### Remaining Verification
- Integrate the modified `nav2_controller` into the project in a reproducible way.
- Build and test the workspace using the project-local controller source.
- Re-run the inspection mission and compare goal-checker results with TF-based pose measurements.
- Investigate the remaining XY discrepancies observed in some post-success mission measurements.
- Confirm the intended use and launch procedure for both waypoint configurations.

### Session Outcome
The mission diagnostics package and separate waypoint configurations were added, the Nav2 goal checker configuration was updated, and the complete seven-package workspace build succeeded. Two post-change mission runs showed final yaw errors within the configured tolerance, while further controller-level validation remains necessary.

### Next Step
Review and integrate the modified `nav2_controller` source, establish a reproducible project build, and repeat the inspection mission before treating the final-orientation issue as resolved.

## Session 16 — Controller Timestamp Integration and XY Investigation
**Date:** 2026-10-18

### Objective
Integrate the modified Nav2 controller into the AMR-IX1 workspace, validate the timestamp change through repeated inspection missions, and identify the next investigation target.

### Controller Change
- Integrated the modified `nav2_controller` source into `src/nav2_controller/`.
- Updated `ControllerServer::isGoalReached()` to set a copy of the stored goal pose timestamp to zero before transforming it, requesting the latest available TF.
- Built `nav2_controller` successfully using the project workspace.
- Verified that `ros2 pkg prefix nav2_controller` resolves to the project-local installation.
- Verified that the running Nav2 component container loaded `libcontroller_server_core.so` and the goal-checker libraries from `AMR_inspection/install/nav2_controller/`.

### Evidence and Validation
Four inspection mission runs were reviewed: two using the modified controller in the external workspace before integration, followed by two using the project-local controller after integration.

- External-workspace runs:
  - Mission `20261018_160715`: reported yaw errors ranged from approximately 1.13° to 5.31°.
  - Mission `20261018_162430`: reported yaw errors ranged from approximately 1.42° to 5.01°.
- Project-workspace runs:
  - Mission `20261018_180428`: reported yaw errors ranged from approximately 1.81° to 5.30°.
  - Mission `20261018_181748`: reported yaw errors ranged from approximately 3.03° to 4.85°.
- All eight waypoints in all four runs had reported post-success yaw errors below 5.73°, equivalent to `yaw_goal_tolerance: 0.10` rad.
- All four inspection missions completed successfully.

### Engineering Interpretation
Repeated results support the effectiveness of the timestamp modification in the tested simulation scenarios. The exact root cause has not been conclusively isolated, and post-success mission pose measurements may not exactly match the pose evaluated internally by the goal checker at the instant of completion.

### Decision
- Retain the project-local modified `nav2_controller`.
- Stop further yaw-parameter tuning for now.
- Treat the yaw improvement as experimentally validated in the tested simulation scenarios, without claiming that the root cause is conclusively proven.
- Investigate the remaining XY discrepancy as a separate task.

### Next Investigation — XY Goal Completion
- Determine the exact goal-checker implementation and parameters loaded at runtime.
- Verify how XY tolerance is evaluated and whether success is expected immediately once the robot enters the configured tolerance region.
- Compare the robot pose used by the goal checker at completion with the mission's post-success TF measurement.
- Investigate why some post-success position errors slightly exceed the configured `xy_goal_tolerance: 0.25` m.
- Do not change controller or goal-checker parameters until evidence identifies the source of the discrepancy.

## Session 17 — Goal-Checker Frame Consistency and Cell-Centered Waypoints
**Date:** 2026-10-19

### Objective
Investigate differences between Nav2 goal-checker XY distance and mission-level position error, align inspection waypoints with map-cell centers, and validate the project-local controller changes.

### Problem
The mission reports position error relative to its configured waypoint, while the controller's goal checker evaluates the endpoint of the planned path. The path endpoint can correspond to a map-cell center rather than the original waypoint coordinates. Comparing distances to different reference coordinates can therefore produce discrepancies.

### Changes
- Added `inspection_waypoints_cell_centers.yaml` with the eight main-map station positions aligned to map-cell centers.
- Updated `inspection_mission.py` to load the cell-centered waypoint configuration.
- Updated `setup.py` to install the new YAML file.
- Configured `controller_server.odom_topic` as `/diff_drive_controller/odom`.
- Changed the stopped-velocity thresholds to `0.05` and `rotate_to_heading_angular_vel` to `0.3` in `nav2_params.yaml`.
- Modified `ControllerServer::isGoalReached()` to compare the robot pose and path endpoint in the path frame, return false if the required TF lookup fails, and emit diagnostic `GC` logs.

### Build and Runtime Verification
- `colcon build --packages-select nav2_controller --symlink-install` completed successfully.
- `ros2 pkg prefix nav2_controller` resolved to the project-local installation:
  `/home/hossam/ROS2_Master_Journey/AMR_inspection/install/nav2_controller`.
- Inspection mission `20261019_025057` completed all eight stations successfully.
- All eight controller diagnostic records reported `reached=1`.
- Controller `dxy` values ranged from `0.1616 m` to `0.2353 m`.
- Mission-level position errors ranged from `0.160 m` to `0.235 m`.
- Mission-level yaw errors ranged from `0.53°` to `1.97°`.
- The displayed controller and mission position-error values differed by at most approximately `0.002 m`.
- A search of `nav_gc11.log` found no matches for the selected TF failure patterns. This is not a deliberate test of TF failure handling.

### Engineering Interpretation
The successful build and eight-station mission demonstrate that the current controller and cell-centered waypoint configuration worked in the tested simulation run. The close agreement between controller and mission position-error values is consistent with both using the same target coordinates in this run.

This experiment does not independently prove that the controller modification caused improved accuracy, nor does it establish behavior under deliberate TF lookup failure.

### Decision
- Retain the cell-centered waypoint configuration for the current simulation workflow.
- Preserve `inspection_waypoints_main_map.yaml` as the original reference configuration.
- Retain the controller modification for further validation, with `GC` diagnostics enabled during the investigation.
- Keep XY accuracy tuning separate; do not change the goal tolerance based solely on this experiment.
- Prefer implementing automatic snapping to the nearest valid map-cell center in the waypoint-generation workflow as a future improvement.

### Remaining Verification
- Test TF lookup failure handling deliberately and verify that the controller does not report goal completion when the required transform is unavailable.
- Validate the odometry topic and each changed controller parameter independently.
- Compare the original and cell-centered waypoint configurations under controlled, repeatable conditions.
- Build and test the complete workspace after the remaining changes are reviewed.
- Reduce or disable the per-check `INFO` diagnostic log after the investigation is complete.

### Session Outcome
The project-local controller built successfully and the cell-centered inspection mission completed all eight stations in simulation. The results support using consistent map-cell-center target coordinates for the current workflow. TF failure handling and isolated parameter validation remain outstanding.

## RPP Source Diff Reference
- **Reference:** `docs/rpp_changes.diff`
- **Purpose:** Records the differences between the project-local `nav2_regulated_pure_pursuit_controller` package and the upstream Navigation2 Humble branch used for comparison.
- **Version check:** Both local and upstream `package.xml` report version `1.1.20`. The installed Debian package reports `1.1.20-1jammy.20260908.005527`.
- **Scope:** The diff contains changes in the RPP controller header and implementation source. Review this file alongside the source before attributing behavior to a specific modification.
- **Caution:** The diff is a comparison against the checked-out upstream Humble branch, not a complete record of the package's original provenance or a substitute for reviewing the full source history.

## Session 18 — RPP Final-Heading Validation and Portable BT Configuration

### RPP implementation
- Added `goal_heading_dist_tol: 0.10` to the project-local Regulated Pure Pursuit controller.
- Added a hysteresis latch for final-heading rotation: rotation begins inside the configured heading-distance threshold and exits when the robot moves beyond `goal_dist_tol_`.
- Final-goal heading is calculated from the transformed final goal pose rather than the local lookahead carrot.
- The final-goal transform uses the latest available TF by setting the transform input timestamp to zero.
- The local controller package and its source comparison are retained in `src/nav2_regulated_pure_pursuit_controller/` and `docs/rpp_changes.diff`.

### Simulation results
- Three reported mission runs completed all eight inspection stations.
- Maximum reported position error: 0.234 m.
- Maximum reported absolute heading error: 0.0708 rad.
- Maximum reported absolute linear velocity at completion: 0.041 m/s.
- Maximum reported absolute angular velocity at completion: 0.048 rad/s.
- These results were within the configured goal tolerances and stopped-velocity thresholds in the reported runs.
- A roughly 0.20 m slip during rotation was observed at valve stations in an earlier run. This remains a known behavior to monitor; successful completion does not establish that the slip has been eliminated.

### Behavior Tree path
- Replaced the machine-specific source-tree path with a package-share path constructed using `get_package_share_directory('amr_ix1_navigation')`.
- Runtime verification:
  `ros2 param get /bt_navigator default_nav_to_pose_bt_xml`
  returned the installed package path ending in `share/amr_ix1_navigation/behavior_trees/my_custom_bt.xml`.
- This confirms the configured runtime parameter points to the installed BT file. It does not independently verify operation on a different machine.

### Configuration cleanup and checks
- Removed the duplicate `min_approach_linear_velocity` entry from `FollowPath`.
- Added `goal_heading_dist_tol: 0.10` to the RPP configuration.
- YAML parsing completed successfully (`YAML OK`).
- Python syntax compilation of `navigation.launch.py` completed without errors.
- Git confirmed that `build/`, `install/`, and `log/` are ignored.

### Scope and limitations
- The reported mission results are simulation results, not physical-robot validation.
- Progress-checker and planner-tolerance values remain unchanged; no failure was observed in the reported runs that justified changing them.
- `docs/rpp_changes.diff` compares the local RPP package with the checked-out Navigation2 Humble upstream source. It is a source comparison, not a complete provenance record.

## Session 19 — Modular Robot Description and Hardware-Variant Switch

### Objective
Prepare the robot description for the physical-robot path without changing simulation behavior. The mechanical design is still being revised, so the replaceable body description is separated from the ros2_control, simulation and sensor parts.

### Decisions recorded
- Physical drive: 8-inch hoverboard hub motors. The mechanical design is being revised; the URDF body will be replaced after the design is complete.
- The thermal camera is not available for the physical robot. It stays in simulation only and will be made optional in the mission.
- The motor boards (2 boards for 4 motors) are being tested by the team with an ESP32 WROOM as separate experiments. The ESP32–ROS protocol and the ros2_control hardware plugin are deferred until the team report is delivered.

### Changes
- `amr_ix1.urdf.xacro` split into:
  - `amr_ix1.urdf.xacro` (arguments and includes),
  - `amr_ix1_base.xacro` (materials, links, joints; the only file to replace with the new design),
  - `amr_ix1_ros2_control.xacro` (macro; `hardware` = `sim` | `mock` | `real`),
  - `amr_ix1_gazebo.xacro` (simulation-only tags; `use_thermal`).
- New arguments: `hardware` (default `sim`) and `use_thermal` (default `true`). The defaults keep the previous simulation behavior.
- `urdf/README.md` documents the switch, the xacro syntax used, and the names other packages depend on.

### Build and Runtime Verification
- Offline comparison (PyPI `xacro`, `$(find …)` replaced by fixed paths): the expansion of the new files with `hardware:=sim` matches the original file in structure, order and text. The `mock`, `real` and `use_thermal:=false` variants were only checked for the expected plugin/sensor selection.
- files copied into the workspace, package built, simulation behaves as before.
- `check_urdf` parsed the `mock` and `real` variants successfully with the same link tree (base_footprint → base_link → four wheel links). `check_urdf` does not inspect the ros2_control block.

### Remaining Verification
- Not run: `mock_components/GenericSystem` with `diff_drive_controller` (odometry behavior unknown).
- `hardware:=real` references `amr_ix1_hardware/AmrIx1Hardware`, which does not exist yet; its parameters are placeholders.
- `wheel_radius`, `wheel_separation` (`controllers.yaml`) and the Nav2 footprint still hold the previous design values and must be revisited when the new design is complete.

### Next Step
Real-robot bringup launch and a real controllers file, tested with `hardware:=mock`.

## Session 20 — Real-Robot Bringup Package and Mock-Hardware Validation

### Objective
Allow the robot stack to start outside Gazebo so that the ros2_control chain can be exercised before the physical hardware is available.

### Changes
- New package `src/amr_ix1_bringup/`:
  - `launch/real_bringup.launch.py` starts `robot_state_publisher`, the ros2_control controller manager (`ros2_control_node`), the `joint_state_broadcaster`, `diff_drive_controller` and `cam_stand_controller` spawners, and `twist_stamper`. The `hardware` launch argument (`mock` by default, or `real`) is passed to the URDF xacro.
  - `config/controllers_real.yaml` has the same controller definitions and values as `amr_ix1_gazebo/config/controllers.yaml`, except `use_sim_time: false`.
  - `package.xml`, `CMakeLists.txt` and a `README.md` with the run and check commands.
- `wheel_radius`, `wheel_separation` and the velocity/acceleration limits in `controllers_real.yaml` still hold the previous design values (marked TODO in the file).

### Build and Runtime Verification
- Offline checks: the launch file compiles; `controllers_real.yaml` is equal to the simulation controllers file apart from `use_sim_time`; `package.xml` is well-formed. These checks do not run ROS.
- With `hardware:=mock` the launch started and the checks in the package README (hardware component, controllers, `/cmd_vel` to `/diff_drive_controller/odom`) worked as expected.

### Observations and Limitations
- With the mock hardware, RViz with `odom` as fixed frame showed the robot and it moved with the commanded velocity.
- Starting the navigation stack together with the mock hardware showed a problem with the map and no data on the LiDAR topic. The mock hardware has no sensors, so the parts of Nav2 that need `/lidar` (localization and the costmap obstacle layers) cannot be exercised in this setup.
- RViz printed an OpenGL error from the Map display shader (`active samplers with a different type refer to the same texture image unit`). This was not investigated further and is not related to the robot configuration.
- The mock hardware is a loop-back: it validates the software chain only. Nothing about the physical motors, the ESP32 link, wheel calibration or ground odometry is established.

### Remaining Verification
- The ros2_control hardware plugin for the real robot (`amr_ix1_hardware`) does not exist yet. `hardware:=real` references a placeholder plugin name.
- The ESP32–ROS protocol depends on the motor-board report from the team (requested, not yet received).

### Next Step
1. Mission hardening: optional thermal camera, output directory and waypoint file as parameters, navigation timeout, post-arrival pose check.
2. Missing package dependencies in the `package.xml` files.
3. Skeleton of the `amr_ix1_hardware` package.

## Session 21 — Mission Parameters, Initial-Pose Guard and Snapped Waypoint Recording

### Objective
Make the inspection mission safer to run (no silent localization reset), independent of the simulated thermal camera, and portable (no hard-coded paths), and make recorded waypoints consistent with the cell centers that Nav2 plans to.

### Observed Problem
- Nav2 was restarted while the robot stood away from the map origin. RViz then showed the robot at the start pose, while Gazebo showed it in place. The robot drove along a path planned from the wrong estimate and got stuck.
- Mission output of that run: `amcl/get_state service not available, waiting...`, followed by three repetitions of `Setting initial pose` / `Publishing Initial Pose` / `Waiting for amcl_pose to be received`. These lines were absent in the next run after a full restart.
- The installed `BasicNavigator` (`nav2_simple_commander`) calls `_waitForInitialPose()` from `waitUntilNav2Active()`. While `initial_pose_received` is False it publishes `self.initial_pose`, which defaults to an empty pose (map origin), on the `initialpose` topic.
- AMCL is also configured with `set_initial_pose: true` and `initial_pose` (0, 0, 0). Both sources give the map origin, so the logs do not show which one set the estimate. The behavior is consistent with a wrong pose estimate; it was not measured.

### Changes (`src/amr_ix1_mission`)
- `inspection_mission.py`:
  - By default the mission publishes no initial pose (`BasicNavigator.initial_pose_received` is set before `waitUntilNav2Active()`). After Nav2 is active it requires `map -> base_footprint` (15 s) and logs `Start pose in map`; otherwise it stops with an explanation.
  - Parameters: `set_initial_pose`, `initial_pose_x`, `initial_pose_y`, `initial_pose_yaw` (explicit pose, published with a zero stamp), `confirm_start` (waits for ENTER after showing the start pose), `use_thermal` (default true), `waypoints_file`, `output_root`.
  - `use_thermal:=false` removes the thermal subscription, the wait for a thermal frame and the thermal image saving.
  - Default `output_root` changed from `~/ROS2_Master_Journey/AMR_inspection/inspection_runs` to `~/inspection_runs`.
  - The shebang is now the first line of the file.
- `waypoint_recorder.py`: subscribes to `/map` (transient local) and snaps the recorded x/y to the center of the containing map cell. It prints raw and snapped values and writes the snapped values to the YAML block with the raw values as comments. If `/map` is missing or the map origin is rotated it prints a warning and does not snap.

### Build and Runtime Verification
- Offline: both files compile; the snapping function reproduces the eight snapped waypoints in `inspection_waypoints_cell_centers.yaml` from their raw values (map resolution 0.05, origin (-2.57, -27.9)); the waypoint file path resolution was checked for a bare name, an absolute path and `~`.

- `waypoint_recorder` ran, a recorded point was snapped, placed in the config, and the mission used it.
- After a full restart, `ros2 run amr_ix1_mission inspection_mission --ros-args -p use_thermal:=false` printed no `Setting initial pose` lines, logged `Start pose in map: x=0.000, y=0.000, yaw=0.00 deg`, completed navigation to the first station and saved the RGB image under `~/inspection_runs`.
- A second run after the robot was moved to another place also navigated.
- A default run (thermal enabled) saved `*_rgb.png`, `*_thermal.png` and `inspection_log.csv` in the run folder.

### Limitations
- The mission cannot detect a wrong but confident pose estimate. If AMCL starts from its configured pose (0, 0, 0) while the robot is elsewhere, the estimate is wrong. After restarting Nav2 away from the origin, the pose must be set (2D Pose Estimate in RViz, or `set_initial_pose`) and checked against the scan; `confirm_start:=true` is available for that.
- Not run: `set_initial_pose:=true`, `confirm_start:=true`, and a custom `waypoints_file`.
- Snapping assumes the costmap grid equals the map grid (same resolution and origin).

### Remaining Work (mission hardening)
Navigation timeout with goal cancellation, handling of Ctrl+C, a failure policy (retry or skip), a pose check after the robot has settled, and a check that the waypoint file is aligned with the loaded `/map`.

---

## Session 22 — Remote Monitoring, Telemetry Bridge & Digital Twin Foundation (Dashboard Phase 1)
**Context & Continuity:**  
Building on the autonomous inspection mission and rosbag recording (`mission_bag_0`) completed in Session 21, this session initiates the remote monitoring and Digital Twin track (Dashboard Phase 1). All existing navigation, localization, and mission execution workflows (`inspection_mission.py`, `waypoint_recorder.py`, Gazebo, and Nav2) remain fully intact and unaffected—allowing seamless fallback to standalone mission testing or future mission hardening (e.g., navigation timeouts and Ctrl+C handling noted in Session 21) at any time. The dashboard bridge is strictly decoupled via standard ROS 2 topics so the upcoming physical robot (Raspberry Pi 5 + ESP32 + RPLIDAR C1) can replace simulation nodes without bridge modifications.

### Changes
- **`src/amr_dashboard_bridge`:**
  - `telemetry_node.py`: Rewritten to comply with MQTT Contract v1 (`amr_ix1/<robot_id>/...`). Uses TF `map -> base_footprint` (`"source": "tf"`) as primary pose with automatic fallback to `/diff_drive_controller/odom` (`"source": "odom"`), supports `paho-mqtt` 1.x/2.x, survives broker downtime at startup via `connect_async`, and publishes Last Will & Testament (`status` online/offline, QoS 1 retained), `telemetry/pose` (10 Hz), `telemetry/joints` (10 Hz), `telemetry/sensors` (2 Hz), `mission/status` (QoS 1 retained), `mission/waypoints` (QoS 1 retained), and downsampled `mission/path` (on change).
  - `gas_sim_node.py` & `battery_sim_node.py`: Added modular sensor simulators publishing `/gas/ch4` (`std_msgs/Float32`, 2D Gaussian plumes near `valve_1` and `pump_2`) and `/battery_state` (`sensor_msgs/BatteryState`, speed- and idle-current discharge).
  - `config/bridge_params.yaml` & `config/sim_sensors.yaml`: Externalized MQTT credentials, topic names, TF frames, rates, and leak/battery parameters.
  - `launch/bridge.launch.py`, `package.xml`, `setup.py`: Added unified launch file with `use_sim_sensors:=true|false` toggle (to switch off simulated sensors on real hardware) and updated package dependencies/install rules.
- **`src/amr_ix1_mission`:**
  - `inspection_mission.py`: Added publishers for `/mission/waypoints` and `/mission/status` (`std_msgs/String` JSON) across mission lifecycle states (`idle`, `navigating`, `inspecting`, `completed`), keeping all existing navigation and capture behavior unchanged.
- **`dashboard/` & `docs/`:**
  - `dashboard/mosquitto/amr_ix1.conf` & `dashboard/mosquitto/acl`: Configured Mosquitto (`allow_anonymous false`, password file, role-based ACLs for `bridge_user` and `dashboard_user`, and WebSockets listener on port `9001`).
  - `dashboard/node-red/flows.json`: Updated FlowFuse Dashboard 2.0 to subscribe to MQTT Contract v1, display live gauges/status/mission progress, render the interactive Three.js 3D digital twin (pose, wheel rotation, camera pitch, station beacons, Nav2 path), and stream `/camera/image` via `web_video_server` (`:8080`) using dynamic LAN hostname resolution.
  - `docs/mqtt_contract.md`: Documented MQTT Contract v1 topics, QoS/retention rules, ACLs, and JSON payload schemas.

### Build and Runtime Verification
- Built `amr_dashboard_bridge` and `amr_ix1_mission` cleanly with `colcon build --symlink-install`.
- Verified offline playback against Phase 0 rosbag (`ros2 bag play ... --clock` + `ros2 launch amr_dashboard_bridge bridge.launch.py use_sim_time:=true use_sim_sensors:=true`): confirmed authenticated `mosquitto_sub` reception, anonymous connection rejection, ACL write isolation, live Three.js twin motion, and MJPEG camera streaming on `:8080`.

### Limitations
- The Three.js digital twin currently uses procedural primitive geometry and a grid floor rather than the `/map` `OccupancyGrid` texture or `.STL` meshes from `amr_ix1_description`.
- Dashboard alert events (`events/alerts`) and bidirectional command topics (`cmd/#`) are reserved in the contract/ACL for Phase 3.

### Remaining Work (Dashboard Phase 2 / 3 & Hardware Bringup)
- Render the `/map` `OccupancyGrid` (or `Main_AMR_IX1_map.pgm`) and `.STL` robot meshes inside the Three.js digital twin (Phase 2).
- Implement threshold alert publishing (`events/alerts`) and dashboard-to-robot control commands (`cmd/#`) (Phase 3).
- When bringing up real hardware (Raspberry Pi 5 + ESP32), launch with `use_sim_time:=false use_sim_sensors:=false` and publish real MQ-4 and battery readings to `/gas/ch4` and `/battery_state`.

---

## Session 23 — Dashboard UI Pages, Stale-Data Watchdog, Stream Optimization & Docker Stack (Dashboard Phase 2)
**Context & Continuity:**  
Building on the MQTT Contract v1 bridge, sensor simulators, and authenticated Mosquitto setup completed in Session 22, this session completes Phase 2 of the AMR-IX1 remote monitoring dashboard. All core ROS 2 navigation, mission execution, and hardware-agnostic interfaces remain backward-compatible while adding full offline bag replay stability, multi-page visualization, stream bandwidth optimization, and containerized deployment.

### Changes
- **`src/amr_dashboard_bridge` & `src/amr_ix1_mission`:**
  - `launch/replay.launch.py`: Added single-command replay launch file orchestrating `amr_telemetry_bridge`, `gas_sim_node`, `battery_sim_node`, `web_video_server` (`640x480`, MJPEG, configurable quality), and `ros2 bag play --clock` with `loop:=true|false`.
  - `telemetry_node.py` & `gas_sim_node.py`: Added TF settling guard (`1.5s`) to prevent transient `odom` jumps at startup, implemented automatic TF2 buffer reset and `/tf_static` restoration upon `ros2 bag play --loop` clock rollbacks (eliminating `TF_OLD_DATA` stalls), refined inferred mission progress settling (`0.25s` stop dwell before marking `inspecting`), and increased sensor publish rate to `5.0 Hz`.
  - `inspection_mission.py`: Updated progress calculation to advance only upon confirmed station arrival/completion and emit `failed` state on navigation failure.
- **`dashboard/node-red/flows.json`:**
  - Configured three-page FlowFuse Dashboard 2.0 layout: **Overview** (`ONLINE`/`OFFLINE` badge, CH4 and battery gauges with thresholds, mission progress panel, interactive Three.js 3D digital twin with factory map texture, and RGB/Thermal camera feed toggle), **Map** (2D `Main_AMR_IX1_map` floorplan scaled via `resolution`/`origin` with live pose, waypoints, and trajectory trail), and an **Alerts** placeholder view for Phase 3.
  - Added a 2.0-second stale-data watchdog (`Stale Watchdog (2s)` + Vue 3 `ui-template` handler) that greys out dashboard cards whenever telemetry stops arriving.
- **`dashboard/` & `docs/`:**
  - `dashboard/docker-compose.yml` & `dashboard/node-red/settings.js`: Containerized Mosquitto and Node-RED with mounted configs/flows and environment-driven `adminAuth` credentials kept out of git via `.env` and `.gitignore`.
  - `dashboard/README.md`: Documented one-command startup instructions and MJPEG vs. raw `rgb8` video bandwidth analysis (>98% reduction).

### Build and Runtime Verification
- Rebuilt `amr_dashboard_bridge` and `amr_ix1_mission` with `colcon build --symlink-install`.
- Verified looped bag playback (`replay.launch.py loop:=true`) across multiple cycles without `TF_OLD_DATA` freeze, confirmed 2-second stale grey-out on stream interruption, verified `adminAuth` login protection on `:1880`, and validated LAN multi-client streaming.

### Limitations
- The Three.js digital twin still uses procedural primitive robot geometry rather than `.STL` meshes from `amr_ix1_description` (deferred until final mechanical CAD updates and Phase 4 twin upgrade).
- Alert event publishing (`events/alerts`) and bidirectional robot control commands (`cmd/#`) remain reserved for Phase 3.

### Remaining Work (Dashboard Phase 3 & Hardware Bringup)
- Implement threshold alert generation (`events/alerts`) and populate the **Alerts** dashboard page (Phase 3).
- Implement dashboard-to-robot control commands (`cmd/#`) for mission start/pause/abort and emergency stop (Phase 3).
- Transition to physical hardware (Raspberry Pi 5 + ESP32 + RPLIDAR C1) using `use_sim_time:=false use_sim_sensors:=false`.

---

## Session 24 — Alert Engine, Command Channel, Mission Daemon, Two-Stage Reverse Dock & Latching E-Stop (Dashboard Phase 3)
**Context & Continuity:**  
Building on the Phase 2 telemetry bridge, replay pipeline, and containerized FlowFuse Dashboard 2.0 stack completed in Session 23, this session completes Phase 3 of the AMR-IX1 remote supervisory control system. The system transitions from passive monitoring to closed-loop command execution, multi-rule anomaly alerting, continuous autonomous patrol lifecycle management, and deterministic safety gating.

### Changes
- **`src/amr_dashboard_bridge`:**
  - `alert_node.py`: Implemented multi-rule alert engine monitoring $\text{CH}_4$ concentration (tiered `warning`/`critical` with hysteresis and debounce), battery level (`<=25%` warning, `<=15%` critical), per-station thermal hotspots from `/thermal/image` with timestamped evidence image capture, AMCL covariance degradation (`localization_lost`), and bridge connectivity loss. Publishes QoS 1 alert events to `/events/alerts` and processes operator acknowledgments from `/alerts/ack`.
  - `command_node.py`: Added command validation and routing node translating MQTT `cmd/mission` directives (`start`, `pause`, `resume`, `cancel`, `goto:<station>`, `dock`) to `/mission/cmd` and dispatching interactive map `Click-to-Goal` poses with heading (`yaw`) to Nav2 `/navigate_to_pose` under busy-state interlocks.
  - `estop_gate_node.py`: Implemented latching velocity safety gate (`/cmd_vel` $\rightarrow$ `/cmd_vel_safe`) locking immediately on `cmd/estop` `trigger`, publishing zero `Twist` at `20 Hz` until explicit `reset`, and ensuring clean `rclpy` shutdown handling.
  - `telemetry_node.py`, `battery_sim_node.py`, `gas_sim_node.py`, `launch/bridge.launch.py`, `launch/replay.launch.py`, `setup.py`: Integrated command/alert/estop topic relays, QoS 1 command forwarding, and unified node launch orchestration.
- **`src/amr_ix1_mission`:**
  - `inspection_mission.py`: Refactored mission runner into an always-on state machine daemon (`daemon_mode`, `auto_start`, `patrol_interval_sec`, `auto_dock_on_complete`) supporting `idle`, `navigating`, `inspecting`, `paused`, `docking`, and `docked` states without terminating between patrols. Added **Two-Stage Reverse Docking** (open-space pre-dock alignment at `dock_approach_dist` followed by straight linear reverse entry via `/cmd_vel`).
- **`dashboard/` & `docs/`:**
  - `dashboard/node-red/flows.json` & `dashboard/docker-compose.yml`: Added Alert Center view with severity color coding, warning banner, audio alert, `sessionStorage` state persistence, QoS 1 `Acknowledge` button, Mission Control buttons, latching `E-STOP`/`Reset` controls, and single-dispatch Map `Click-to-Goal` with heading drag. Stabilized Docker networking (`dashboard_default` network alias).
  - `docs/safety_estop.md` & `docs/phase3_handoff.md`: Documented simulation latching gate behavior, mandatory physical hardware E-stop requirements (NC mushroom cutoff + ESP32 hardware watchdog timer independent of WiFi/MQTT), and Phase 3 verification handoff report.


## Session 25 — Robot Revision: 4-DOF Articulated Camera Arm, LiDAR Masking, Schema v2 Waypoints, Patrol/Stow State Machine & 3D STL Digital Twin (Phase R)
**Context & Continuity:**  
Following the completion of the Phase 3 dashboard supervisory control and alert pipeline in Session 24, this session executes **Phase R (Robot Revision)** on branch `robot-rev` (with safety tag `pre-robot-rev`). The robot CAD revision replaces the legacy single-axis camera stand with an updated chassis, 4 new skid-steer wheels, and a 4-DOF articulated inspection arm (`shoulder_joint`, `elbow_joint`, `cam_stand_joint`, `cam_box_joint`) whose `0.0 rad` home configuration folds completely beneath the LiDAR scan plane.

### Changes
- **`src/amr_ix1_description`:**
  - `urdf/amr_ix1_dimensions.xacro`: Centralized all chassis, wheel (`wheel_radius`, `wheel_separation`), LiDAR, IMU, and arm mounting dimensions into a single parametric source of truth.
  - `urdf/amr_ix1_base.xacro`, `urdf/amr_ix1_gazebo.xacro`, `urdf/amr_ix1_ros2_control.xacro`: Replaced legacy meshes and links with `FLW_Link`, `FRW_Link`, `RLW_Link`, `RRW_Link`, updated `base_link.STL` and `imu_Link.STL`, added `lidar_Link.STL`, and built the 4-DOF kinematic arm chain (`arm_base_Link` $\rightarrow$ `shoulder_Link` $\rightarrow$ `elbow_Link` $\rightarrow$ `wrist_Link` $\rightarrow$ `cam_box_Link` $\rightarrow$ `cam_Link`). Configured `ros2_control` initial positions to `0.0 rad` (stowed below LiDAR scan plane) and gated the Gazebo thermal sensor under `use_thermal`.
- **`src/amr_ix1_gazebo` & `src/amr_ix1_bringup`:**
  - `config/controllers.yaml`, `launch/gazebo.launch.py`, `src/amr_ix1_bringup/config/controllers_real.yaml`, `launch/real_bringup.launch.py`: Configured `arm_controller` (`joint_trajectory_controller`) over all 4 arm joints and enforced deterministic spawner ordering (`OnProcessExit`) to eliminate controller startup race conditions.
- **`src/amr_ix1_navigation`:**
  - `config/laser_filter.yaml`, `config/nav2_params.yaml`, `CMakeLists.txt`: Added `LaserScanBoxFilter` publishing `/lidar_filtered` so the deployed/patrolling arm never injects phantom obstacles into the Nav2 local costmap, SLAM, or AMCL.
- **`src/amr_ix1_mission`:**
  - `config/inspection_waypoints_cell_centers.yaml` & `waypoint_recorder.py`: Upgraded waypoint storage to **Schema v2** (`x`, `y`, `yaw`, `arm: {shoulder_joint, elbow_joint, cam_stand_joint}`, `cam_box_angle`, `dwell`).
  - `inspection_mission.py`: Implemented the full 4-DOF mission lifecycle (`IDLE` $\rightarrow$ `NAVIGATE` in `PATROL_ARM_POSE` $\rightarrow$ `ARRIVED` $\rightarrow$ `DEPLOY` $\rightarrow$ `AIM` $\rightarrow$ `CAPTURE` with AI server handshake $\rightarrow$ `PATROL`/`STOW` $\rightarrow$ `NEXT`), enforced hard `0.0 rad` stow interlock (`DEFAULT_ARM_TIMEOUT_SEC = 15.0`) before docking/pause/cancel, and published `arm_state` in `/mission/status`.
- **`src/amr_dashboard_bridge`, `dashboard/`, & `docs/`:**
  - `telemetry_node.py`, `estop_gate_node.py`, `docs/mqtt_contract.md`: Published live 4-DOF joint angles (`shoulder`, `elbow`, `wrist`, `cam_box_angle`) on `telemetry/joints`, added `arm_state` to `mission/status`, and froze arm trajectories upon E-STOP latching.
  - `dashboard/node-red/flows.json`, `settings.js`, `docker-compose.yml`, `public/`: Mounted `.STL` visual meshes and `Main_AMR_IX1_map.png` into the FlowFuse 3D Digital Twin with real-time 4-DOF joint articulation.
  - `docs/Phase-R-Handoff-Report.md`: Authored the Phase R handoff specification including final URDF joint limits and `.STL` mesh inventory.

### Build and Runtime Verification
- Built the full ROS 2 workspace (`colcon build --symlink-install`) and verified clean Xacro expansion.
- Verified end-to-end simulation execution in Ignition Gazebo Fortress + Nav2 + `amr_dashboard_bridge` + Node-RED: confirmed stowed `0.0 rad` startup across Gazebo/RViz/3D Twin, clean `PATROL_ARM_POSE` transit without costmap self-detection, live 4-DOF arm articulation in the 3D Digital Twin, E-STOP trajectory freeze/unlatch, and two-stage reverse docking with stow interlock.


## Session 26 — Phase 0 Close-Out: Verification, Docking Timeout Fix, Interface Freeze & Hardware Sizing
**Date:** 2026-12-17  
**Context & Continuity:**  
Following the completion of Phase R (4-DOF arm URDF revision, LiDAR box filtering, Schema v2 waypoints, and 3D STL Digital Twin) in Session 25, this session executes **Phase 0 Close-Out** on branch `phase-0-closeout` (merged into `main` with tag `phase-0-done`). The goal is to freeze interfaces, verify the complete simulation stack end-to-end before physical hardware bringup (24 Jan 2027 deadline), remove duplicate MQTT schema fields, and measure compute load for target Raspberry Pi sizing.

### Changes
- **`src/amr_ix1_gazebo`:**
  - `config/controllers.yaml` (`2080acf`): Tuned `wheel_separation_multiplier` to `1.2372`.
- **`src/amr_ix1_mission`:**
  - `amr_ix1_mission/inspection_mission.py` (`66a50ce`): Added explicit `dock_nav_timed_out` guard so a Stage 1 pre-dock navigation timeout aborts cleanly to `idle` instead of falling through to Stage 2 reverse docking with an unaligned heading.
- **`src/amr_dashboard_bridge` & `docs/`:**
  - `amr_dashboard_bridge/telemetry_node.py`: Removed redundant top-level arm fields (`shoulder`, `elbow`, `wrist`, `cam_box_angle`) and legacy `cam_stand.pitch` from `telemetry/joints`, retaining only `v`, `ts`, `arm`, and `wheels`.
  - `docs/mqtt_contract.md`: Synced section `4.3 amr_ix1/ix1/telemetry/joints` with the cleaned JSON schema.
  - `docs/reports/phase-0.md`: Added the formal Phase 0 close-out handoff report containing all test outputs, measurements, and known follow-up items.

### Build and Runtime Verification
- **Full Hands-Off Simulated Mission (10/10 Stations — PASS):** Executed end-to-end patrol (`PATROL` -> `ARRIVED` -> `AIM` with `2.00 s` dwell -> `CAPTURE` RGB+thermal -> `PATROL`) across all 10 stations via `cmd/mission` (`{"v": 1, "ts": ..., "command": "start"}`), with position errors between `0.017 m` (`store_1`) and `0.190 m` (`pump_1`), yaw errors between `0.06 deg` (`pump_2`) and `2.68 deg` (`work_station_point`), and max arm errors between `1.00–1.14 deg`. Hard `0.0 rad` stow interlock verified before docking.
- **LiDAR Filter & Local Costmap:** Verified `/lidar_filtered` publishing at **~3.8–4.2 Hz** and confirmed `local_costmap` (`line 121`), `global_costmap` (`line 152`), and `amcl` (`line 239`) in `nav2_params.yaml` all subscribe to `/lidar_filtered`. Measured `lethal_cells_within_0.65m=66` (`100x100`, `0.050 m/cell`), visually confirmed in Gazebo as a physical pillar directly beside the robot.
- **MQTT Telemetry & Cleaned Schema:** Verified live arm angle transitions on `amr_ix1/ix1/telemetry/joints` and `arm_state: "stowed"` on `amr_ix1/ix1/mission/status`. Confirmed cleaned JSON payload after Step 5a: `{"v": 1, "ts": ..., "arm": {...}, "wheels": {...}}`.
- **3D Digital Twin & E-Stop/Dock:** Confirmed `3D Twin (13/13 STL) | S:-0.25 E:0.65 W:1.05 C:-0.08 | rx:47 st:10 pts:2` with `ONLINE` link and reload recovery. Verified `/estop/state` (`false` -> `true` -> `false`), arm trajectory freeze/unlatch, hard stow interlock on `dock`, and successful Stage 1 -> Stage 2 reverse docking (`Reverse dock completed (timeout/settled).`).
- **Pi-Bound Compute Sizing (Gazebo/RViz/Docker excluded):** Total measured on x86_64 laptop = **324.4% CPU**, **971.9 MB RAM** (top consumers: `nav2_container` 92.1% / 234.4 MB, `inspection_mission` 72.3% / 176.0 MB, `telemetry_node` 61.9% / 75.5 MB, `alert_node` 55.7% / 129.5 MB). Selected **Raspberry Pi 5 (8 GB + Active Cooler)** running **Ubuntu Server 24.04 LTS (headless)** with **ROS 2 Humble in Docker (`ubuntu:22.04`)**, noting that Ubuntu 22.04 LTS is not officially supported bare-metal on Pi 5. (Alternative: Pi 4 4/8 GB on bare-metal Ubuntu 22.04.5 LTS with reduced Python timer rates.)

### Limitations & Remaining Work (Next Phase: Hardware Bringup)
- Dynamic LiDAR filtering toggle: keep `/lidar_filtered` active only when the arm is raised, and use full 360-degree `/scan` when `stowed (0.0 rad)` to improve reverse docking accuracy.
- Profile and reduce timer/loop CPU usage in `inspection_mission`, `telemetry_node`, and `alert_node` prior to on-robot deployment.
- Physical hardware E-stop must use a hardwired NC latching mushroom switch and ESP32 watchdog timer (software/MQTT E-stop is simulation-only).
- `inspection_mission.py` uses wall-clock `time.monotonic()` for `nav_timeout_sec`; consider ROS clock or headless Gazebo for automated sim runs.
