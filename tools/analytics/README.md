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
`--out <dir>`, `--config-dir` (defaults to `src/navigation/nav_bringup/config`, used to compare
configured vs observed behaviour).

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

# live next to a bag or replay.launch.py, view in foxglove
python3 tools/analytics/landmark_slam_node.py --ros-args -p use_sim_time:=true
```

The node publishes `/landmark_slam/{pose,path,cones,cone_detection,correction,toolbox_correction}`
and a `landmark_map` frame lined up with `track`.

## What it checks

| Area | Check | How |
|---|---|---|
| Timing | Rates, gaps, header→receive latency per stream; system-wide stalls | Stalls = several unrelated high-rate streams going silent together |
| SBG | Solution mode, aiding in use (GNSS pos/vel/heading, magnetometer), accuracies | `/sbg/ekf_nav` status |
| SBG | Serial link load | Observed log rates × frame sizes vs the configured baud |
| Heading | INS heading vs dual-antenna GNSS heading | Only valid HDT samples; frame convention detected from the data |
| Heading | Direction of travel vs heading on straights | Consistent offset = IMU yaw misalignment (misYaw) |
| Velocity | EKF speed vs INS speed, GNSS speed vs INS speed | Flags EKF speed dropouts |
| SLAM | track→odom corrections: jumps, resets, drift per 100 m | Resets (>5 m / 20°) counted separately from scan-matching jumps |
| Cone map | How tightly repeated sightings of each cone agree, per pose source | Within one pass (short-term pose quality) and across the whole bag (drift) |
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
