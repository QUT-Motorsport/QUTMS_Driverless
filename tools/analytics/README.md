# Analytics

Offline analysis of recorded bags. Currently: positioning health (INS/GNSS, EKF, SLAM, lidar).

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 tools/analytics/positioning_report.py bags/trackdrive-*.mcap
```

Per bag this writes `<bag dir>/reports/<bag name>/` containing `report.md` (findings, tables, figures),
`metrics.json` and the figures, and prints the findings. Given several bags, it also prints a
side-by-side summary and checks whether the lidar model fit agrees between bags.

Options: `--no-fit` skips the lidar fit (the slowest step, a few seconds per bag), `--no-plots`,
`--out <dir>`, `--config-dir` (use a supplied config folder). Otherwise configs are inferred from
`--config-ref origin/dev/nav-review` around the bag date; this does not prove the deployed config.

To test a tuning change: edit the config, run the stack on a bag with
`ros2 launch vehicle_bringup replay.launch.py bag:=<bag>` while recording (`ros2 bag record -a`),
then run the report on the new recording and compare `metrics.json`.

## Landmark SLAM

A cone landmark EKF or GTSAM graph to compare against slam_toolbox. It uses the INS heading while the INS
reports it is using dual antenna heading.

```bash
# offline A/B on bags, writes bags/reports/<bag>/slam_ab.json and figures
python3 tools/analytics/slam_ab.py bags/trackdrive-*.mcap
python3 tools/analytics/slam_ab.py <bag> --set meas_sigma=0.1

# live next to a bag or replay.launch.py, view in foxglove
python3 tools/analytics/landmark_slam_node.py --ros-args -p use_sim_time:=true
```

The node publishes `/landmark_slam/{pose,path,cones,cone_detection,correction,toolbox_correction}`
and a `landmark_map` frame lined up with `track`.

### GTSAM

Install the optional backend in an isolated environment from the repository root:

```bash
python3 -m venv --system-site-packages tools/analytics/.venv
tools/analytics/.venv/bin/python -m pip install -r tools/analytics/requirements-gtsam.txt
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Compare both landmark estimators and recorded Toolbox on the same recorded EKF odometry:

```bash
tools/analytics/.venv/bin/python tools/analytics/slam_ab.py \
  'bags/trackdrive-2026-01-16-03-54-33_0(1).mcap' \
  'bags/trackdrive-2026-04-23-05-57-47_0(1).mcap' \
  --backend both --odom ekf_tf --set heading_sigma=0 \
  --out bags/reports/gtsam_comparison
```

Use `--backend gtsam` for just the new estimator. Heading is disabled above to avoid giving the
landmark estimators an additional INS constraint. The usual `--set` settings apply to both backends.
`--huber-k` enables an optional robust loss on GTSAM cone factors; it defaults to zero.

Each result includes mean, p99 and maximum estimator update time, association counts and map size.
The NPZ files contain timestamps, online poses, corrections, final cones and their uncertainty.
GTSAM also saves `optimised_pose`: the historical trajectory refined using later observations.
The comparison metrics use the online poses. They do not score the final trajectory as if it had
been available while driving. Update timings include prediction and estimation, but exclude ROS
transport, map publication and report generation.

For Foxglove alongside an existing replay, run one landmark node:

```bash
tools/analytics/.venv/bin/python tools/analytics/landmark_slam_node.py \
  --ros-args -p backend:=gtsam -p use_sim_time:=true -p heading_sigma:=0.0
```

The existing `foxglove/path_compare.json` layout uses the same output topics with either backend.
`/landmark_slam/path` shows the online trace; `/landmark_slam/optimised_path` shows the revised
history. The node defaults to raw `/imu/odometry`; set `odom_topic` to the intended live odometry
topic for a different experiment. On the car use `use_sim_time:=false` with the same implementation.
This node publishes a comparison map, not the canonical navigation transform.

The replay orchestrator can start it directly (after rebuilding or using a symlink install):

```bash
ros2 launch vehicle_bringup replay.launch.py bag:=/absolute/path/to/bag.mcap \
  analytics:=true landmark_backend:=gtsam \
  analytics_python:="$PWD/tools/analytics/.venv/bin/python"
```

This launch keeps the existing default heading prior and raw INS input. To run two landmark nodes
side by side, give the second node a different ROS name, `output_prefix`, `map_frame` and
`child_frame`; namespaces alone do not separate TF frame names.

The graph retains one pose per processed cone frame, odometry constraints and confirmed cone
observations. iSAM2 refines the poses and landmarks incrementally. Cone observations use bearing
and range factors with noise converted from the existing Cartesian noise model. Candidate cones
need distinct frames for confirmation, and their confirming observations are retained. Matching
uses a greedy uncertainty gate with a conservative bound from pose and landmark marginals; the
EKF uses their joint covariance. This is a backend comparison with those documented association
differences, not an identical-association solver benchmark.

Revisits refine existing landmarks when association succeeds. There is no separate global place
recognition or recovery from a bad loop association yet. Graph history grows throughout the run;
runtime and memory must be checked on the target hardware before deployment. Centroid correction,
raw IMU preintegration and Toolbox-output fusion are separate experiments.

### Parallel bag comparisons

Run every original MCAP in the bag folder with four workers:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools/analytics/.venv/bin/python tools/analytics/slam_batch.py bags/*.mcap \
  --workers 4 --cleanup-intermediates
```

Each bag runs both landmark backends with the usual INS/valid-heading inputs, then with recorded
EKF odometry and the extra heading prior disabled. A third experiment tests map refinement.
Worker count is bounded, and numerical libraries use one thread per worker. Timings under parallel
load are useful for spotting stalls, but are not a target-hardware runtime benchmark.

The batch writes a new timestamped directory under `bags/reports/gtsam_batch`, with combined
Markdown/JSON summaries and a manifest, commands and logs for each bag. Missing required topics
are reported as skipped; processing errors remain failed and retain their intermediate data.
`--timeout` limits each experiment in seconds. `--out` must name a new directory.

`--cleanup-intermediates` removes only successful runs' dense `landmark_estimates.npz` and
`gtsam_estimates.npz` exports after the summaries have been written. It keeps the reports, logs,
pair-level errors and sparse map snapshots. A cleanup manifest lists deleted paths and byte counts.
Original MCAPs, existing reports and failed-run exports are preserved.

### Map refinement

```bash
tools/analytics/.venv/bin/python tools/analytics/map_refinement.py <bag.mcap> \
  --out bags/reports/refinement_example
```

This compares an early map with the same persistent cones after more observations. The early
checkpoint uses the first suitable recorded lap completion, or 50% of covered time if none exists.
Both estimators stop receiving cone observations at 80%; the last 20% is held out for evaluation.
Temporal checkpoints are not reported as completed laps.

Scoring compares map cone-to-cone distances with simultaneous detections in the withheld segment.
Those distances do not depend on the car pose. Reference cone identities come from compact groups
in early INS projections and accepted early training associations; these correspondences stay
fixed for both maps and both checkpoints. Ambiguous or unknown cones reduce reported coverage.
All spacing errors for the selected pairs are retained, including large errors. Per-pair results
show whether both cones were observed again during refinement.

This tests local map geometry without feeding the test observations into either estimator.
It does not provide surveyed positioning truth or validate global track topology. Pair samples
are correlated, and imperfect INS-based identities remain a limitation. Reports include the
number of old cones reacquired after a gap, the amount of historical pose revision, and whether
there are enough shared cone pairs to interpret the comparison. Historical revision is a change
magnitude, not an accuracy score.

## What it checks

| Area | Check | How |
|---|---|---|
| Timing | Rates, gaps, header→receive latency per stream; overlapping stream gaps | Several streams have overlapping gaps; a shared driver can explain them |
| SBG | Solution mode, aiding in use (GNSS pos/vel/heading, magnetometer), accuracies | `/sbg/ekf_nav` status |
| SBG | Serial link load | Observed log rates × frame sizes vs the configured baud |
| Heading | INS heading vs dual-antenna GNSS heading | Only valid HDT samples; frame convention detected from the data |
| Heading | Direction of travel vs heading on straights | Persistent disagreement can indicate alignment, sideslip or timing |
| Velocity | EKF speed vs INS speed, GNSS speed vs INS speed | Flags EKF speed dropouts |
| SLAM | Correction movement at the car position | Apply each old and new correction to the same odometry pose; include large corrections |
| Cone map | How tightly repeated sightings of each cone agree, per pose source | Within one pass and across the whole bag (consistency) |
| Lidar | Detector repeatability | Cones seen while stationary, so pose can't contribute |
| Lidar | Timing offset, per-azimuth sweep timing, near-face bias, mount yaw | Fitted with the INS pose; only meaningful if consistent across bags |

There's no ground truth, so cone-map spread is consistency, not accuracy. SLAM scan-matches the
same cone points, so its cone map is tight partly by construction.

## Layout

The code is split so it can later back a live `/analytics` node without changes to the analysis:

- `analytics/msgs.py`: ROS message → flat row converters (the only code that touches message types).
  A node would call these from subscription callbacks.
- `analytics/bag.py`: feeds the converters from an mcap into numpy arrays per stream.
- `analytics/geometry.py`, `streams.py`, `sbg.py`, `slam.py`, `cone_map.py`: analyses on plain numpy
  arrays, with no ROS dependencies.
- `analytics/checks.py`: turns metrics into findings with error/warn/info/ok levels, which map
  onto `diagnostic_msgs/DiagnosticStatus`.
- `analytics/report.py`, `plots.py`: markdown/json/figure output.
- `positioning_report.py`: CLI.

## Repeatable comparisons

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 -m unittest discover -s tools/analytics/tests -v
python3 tools/analytics/ekf_eval.py <bag> --variants car relay relay_vx_vy relay_yaw_velocity --jobs 2
python3 tools/analytics/slam_ab.py <bag> --out bags/reports/slam_heading
python3 tools/analytics/slam_ab.py <bag> --set heading_sigma=0 --out bags/reports/slam_no_heading
python3 tools/analytics/slam_ab.py <bag> --odom ekf_tf --set heading_sigma=0 --out bags/reports/slam_same_odom
python3 tools/analytics/consistency_eval.py <bag> <replay> --out bags/reports/consistency_eval_v2.json
```

EKF playback defaults to real time. Each variant saves its config and logs in a new experiment
folder, waits for subscriptions, and stops on playback errors. `car` explicitly selects the old
`imu/velocity` input; it does not inherit the current relay input. `relay_vx_vy` disables the
zero-variance odometry yaw rate. `relay_yaw_velocity` also removes INS position updates, leaving
INS yaw and body velocity. These are experiments, not changes to the car defaults. Use
`--repeats 3` to measure replay variation; concurrent runs use separate ROS domains starting at
`--domain` and add CPU load.

Version 2 metrics supersede earlier reports. SLAM step percentiles include every changed
correction covered by odometry, including large updates. Transform translation change is
reported separately; it is not car movement or absolute drift. Correction history is held until
the next update arrives, rather than interpolated using future corrections.

SLAM comparisons use the same INS cone associations and common detection coverage. INS drift
can still split or merge associations, and the detector feeds SLAM, so cone spread measures
consistency. The heading prior uses INS heading gated by fresh valid dual-antenna aiding status;
it reuses the INS already used for odometry and is not independent GNSS fusion. Missing, false,
future or stale status disables the prior both live and offline.

Track consistency reports require ordered `/planning/{blue,yellow}_bounds` for an outside
classification. Boundaries are the planner's estimate and may contain virtual cones. Ambiguous,
missing or stale boundaries remain unknown, with coverage and lower/upper outside-fraction
bounds. Unlabelled landmark maps only support nearby-cone diagnostics. Clearance uses a 0.7 m
lateral half-width; it does not account for the full tyre or body footprint.

Speed differences against INS or GNSS are input agreement; the INS already uses GNSS.
Position second differences are smoothness at a 20 ms sample interval. Neither establishes
absolute accuracy or identifies a steering hardware fault. Compare coverage and output gaps
alongside those numbers, and use repeated runs or independent measurements before choosing
weights or deploying a different estimator.

`slam_ab.py --odom ekf_tf` gives landmark SLAM the same recorded odometry used by slam_toolbox.
The default INS input compares two pipelines with different odometry, not just two algorithms.

Collect and rescore saved EKF experiments with the same time interval and cone detections:

```bash
python3 tools/analytics/comparison_report.py bags/reports/my_comparison \
  --ekf <bag> <experiment-folder> --ekf <bag> <another-experiment-folder>
```

Put positioning reports, SLAM comparisons and `consistency_eval.json` under that root to include
them. The SLAM folders are `slam_heading`, `slam_no_heading` and `slam_same_odom`. The report
writes `comparison.md` and `comparison.json`. Running it again without `--ekf` refreshes the
other reports while keeping the previous EKF scores.
