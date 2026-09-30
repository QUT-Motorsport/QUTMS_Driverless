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

A cone landmark EKF-SLAM to compare against slam_toolbox. It uses the INS heading while the INS
reports it is using dual antenna heading.

```bash
# offline A/B on bags, writes bags/reports/<bag>/slam_ab.json and figures
python3 tools/analytics/slam_ab.py bags/trackdrive-*.mcap
python3 tools/analytics/slam_ab.py <bag> --set meas_sigma=0.1
# dual is landmark slam anchored to the recorded slam_toolbox pose, --no-dual to skip
python3 tools/analytics/slam_ab.py <bag> --dual-set anchor_sigma_xy=1.0 --dual-set anchor_period=5

# live next to a bag or replay.launch.py, view in foxglove
python3 tools/analytics/landmark_slam_node.py --ros-args -p use_sim_time:=true
```

The node publishes `/landmark_slam/{pose,path,cones,cone_detection,correction,toolbox_correction}`
and a `landmark_map` frame lined up with `track`.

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
