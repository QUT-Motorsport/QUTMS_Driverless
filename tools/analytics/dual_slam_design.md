# Dual SLAM proposal

Status: design for an experiment. It is not implemented or validated on the car.

Use landmark tracking for local cone geometry and a global pose graph for revisits and loop closure. Publish one coherent map and car pose to navigation. Running the existing two estimators side by side is the first implementation step; combining their maps requires more than a pose filter.

## Why try it

The corrected comparisons show smaller landmark correction steps. On the January same-odometry test, landmark local cone spread improves from 7.1 to 5.4 cm, but whole-bag spread worsens from 52 to 156 cm without the heading prior. April improves on both measures. This supports testing complementary roles, not assigning unconditional authority to either estimator.

The current toolbox scan comes from `/lidar/cone_points`. Landmark SLAM uses `/lidar/cone_detection`. They share the perception pipeline and odometry information. Agreement is not an independent vote, and feeding their poses into a conventional EKF as independent measurements would count information twice.

## Proposed roles

| Component | Responsibility |
|---|---|
| Local EKF | Predict motion between detections and own `odom -> base_footprint` |
| Landmark tracker | Associate nearby cones, estimate local motion and refine the active cone map |
| Toolbox graph | Propose global keyframe poses and corrections after revisits |
| Map coordinator | Validate graph revisions, maintain cone observations and publish the accepted map and `track -> odom` |
| Planner adapter | Plan against a matching map/pose revision and provide a path in the local control frame |

Both SLAM components initially receive the same local EKF prediction. The EKF receives no fused SLAM output. The installed landmark node currently uses raw INS odometry; changing that input is an explicit experiment, not assumed equivalent.

The EKF must first be checked for continuity. Its current INS position updates can disturb local odometry. The position-weighting experiment remains separate so its effects can be measured.

## State and map representation

Retain cone observations with acquisition timestamps, source identifiers, local keyframe identifiers, associations and uncertainty. Retain rejected observations for diagnosis. Split the local map into overlapping regions anchored to keyframes rather than keeping one permanently rigid global EKF map.

For an active keyframe K, the candidate current car pose is:

`T_track_base(t) = T_track_K(accepted graph revision) * T_K_base(local tracker, t)`

The coordinator derives:

`T_track_odom(t) = T_track_base(t) * inverse(T_odom_base(t))`

This is a proposed geometric composition, not a claim of independent probabilistic fusion. Report uncertainty conservatively and preserve shared-data provenance. Do not reuse the composed pose as another input to the same local tracker.

When a loop closes, update the affected keyframe poses, reproject their original cone observations and refine/merge their associations. Update covariance consistently with the state representation. The active local map also continues receiving new observations. A single rigid transform applied to the entire map cannot repair nonuniform accumulated drift.

The current landmark EKF is not organised this way. It needs observation history and keyframe anchoring, or replacement of its global state update with a suitable graph-based cone map. Toolbox does not automatically optimise our cone variables.

## Accepting global corrections

Keep the last accepted graph/map revision while evaluating a candidate. Check observation age, matched cone count, geometric coverage, residuals, association ambiguity and consistency over several frames. Check revisits against retained observations, including scans withheld from estimation in the experiment. Determine thresholds using multiple bags; do not invent a fixed metre limit from one bag.

A large correction can be a valid loop closure. Small size alone does not make a correction trustworthy. If a revision fails checks, preserve the accepted map and expose the rejection reason. Toolbox's internal graph may already have changed, so recovery needs an accepted graph checkpoint or deliberate reinitialisation; dropping one pose message is insufficient.

When landmarks become sparse, continue odometry prediction for a bounded interval, grow uncertainty and report degraded tracking. Any switch to toolbox must transfer a coherent pose and map, with hysteresis. If both estimates are untrustworthy, request the vehicle's existing degraded/stop behaviour instead of silently selecting one. Steering and speed handling must respect that the current cart is human propelled.

## Navigation and frames

The EKF is the only public publisher of `odom -> base_footprint`; the coordinator is the only public publisher of `track -> odom`. Disable toolbox's public transform output in dual mode and consume its stamped candidate pose/graph outputs. Put candidate diagnostics on `/dual/toolbox/*`, `/dual/landmark/*` and `/dual/status`.

Publish the accepted cone map through `/slam/cone_detection` so downstream interfaces can stay familiar. Retain full precision cone observations rather than requiring the accepted map to pass through an occupancy grid and back into cone centroids.

Internally, publish map, car pose and revision as one snapshot. ROS TF and separate topic messages are not an atomic transaction: the planner needs an adapter that consumes a matching snapshot and invalidates paths from superseded revisions. A path produced from one map must not be transformed with another revision's correction.

Use continuous local odometry for motion control. Global loop closure can legitimately change the desired local path, so this frame separation alone does not guarantee smooth steering. Replan from the new snapshot and assess the resulting path and steering changes using the existing controller. Smoothing only the car pose would misalign it with the map.

Nav2 currently selects `imu/odometry` while TF comes from the local EKF. Test a consistent odometry source for velocity and pose as part of integration; the January EKF replay output rate was below its configured rate.

## Implementation order

1. Add a dual launch with identical odometry inputs, timestamped candidate poses, local tracking diagnostics and one TF authority. Run in shadow alongside the current navigation output. This establishes interfaces and failure behaviour before combined mapping.
2. Expose toolbox keyframe IDs, corrected poses and graph revisions. The installed version is 2.8.5 and has no installed custom message directory. Newer upstream graph-event APIs must not be assumed available; verify an upgrade or add a small adapter to the installed version.
3. Retain cone observations, anchor local maps to graph keyframes and rebuild affected regions after accepted loop closures. Implement checkpoint/recovery and revision-aware planning.
4. Compare toolbox-only, landmark-only and dual modes on the same inputs. Run the existing planner/controller against each accepted snapshot. Keep replay and car launches on the same implementation; only input source and clock differ.

## Acceptance evidence

- Repeat each bag to expose scheduling variation and report observation coverage.
- Use the same cone observations and intervals for comparisons, with withheld observations for additional validation.
- Measure local spread, revisit consistency, duplicate/missing cones, correction tails including the maximum, and rejection/recovery behaviour.
- Measure changes to the path near the car and the existing controller's steering commands around loop closures.
- Inject missing cones, stale timestamps, invalid heading and an incorrect loop proposal.
- Check processor load and estimator/planner deadlines on the intended compute hardware.
- Require that January's whole-bag regression is addressed while preserving April's gains. Bag replay cannot establish the physical closed-loop response; use the existing steering simulation and then measured cart tests for that.

## References

- [ROS frame conventions and authority](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
- [SLAM Toolbox 2.8.5](https://github.com/SteveMacenski/slam_toolbox/tree/2.8.5)
- [Corrected experiment results](../../bags/reports/corrected_review/comparison.md)
