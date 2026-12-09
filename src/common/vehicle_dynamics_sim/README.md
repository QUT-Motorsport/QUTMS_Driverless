# vehicle_dynamics_sim

Runs the `vehicle_dynamics` 15 DOF model in real time, to watch in Foxglove or to drive from the stack.

```bash
export QUTMS_VEHICLE=qev6 QUTMS_TYRE_DIR=~/tyres
ros2 launch vehicle_dynamics_sim sim.launch.py                 # small_track
ros2 launch vehicle_dynamics_sim sim.launch.py track:=FSDS_Training target_speed:=15
ros2 launch vehicle_dynamics_sim sim.launch.py track:=none     # empty plane, drive it yourself
```

Then in Foxglove: open a connection to `ws://localhost:8765` and import `tools/telemetry_dashboards/vehicle_dynamics_sim.json` from the repo root (Layouts, Import from file). It has the 3D view following the car, plots of speed, lateral response, tyre loads, slip angles and steering forces, and a teleop pad.

`track` is a csv path, the name of a track in `tracks/`, or a world in `qutms_sim/worlds` (found installed or in `src/QUTMS_AV_Sim`).

`tracks/` holds layouts we have driven, taken from the SLAM maps of trackdrive bags with a full closed lap, one per test day (`trackdrive_<date>_a`). The bags have no cone colours (the car is lidar only), so cones left of the driven line are blue and right of it yellow; there are no orange start cones. The start is the car's first pose, at the origin facing +x.

## Driving

The car drives itself round the track's centreline (pure pursuit, slowing for the corners ahead). A command takes over for as long as it keeps arriving (0.5 s timeout), then the built-in driver carries on:

| Topic | Type | Meaning |
|---|---|---|
| `control/driving_command` | `ackermann_msgs/AckermannDriveStamped` | `speed` m/s, `steering_angle` steering wheel degrees, negative turns left (as the stack sends it, `invert_driving_command_steering` flips it) |
| `control/twist_cmd` | `geometry_msgs/Twist` | `linear.x` speed, `angular.z` yaw rate; turning with no speed keeps the current speed (Foxglove teleop) |

With no track and no commands it brakes to a stop. Call `vehicle_dynamics/reset` (`std_srvs/Trigger`) to go back to the start; it also resets after leaving the track or spinning.

## Published

| Topic | |
|---|---|
| `/tf` | `track` → `base_footprint` (planar) → `body` (heave, roll, pitch). The URDF hangs off `body` |
| `vehicle_dynamics/state` | `VehicleState`: speed, accelerations, yaw rate, sideslip, roll, pitch, rack force, steering torque, and per wheel loads, forces, slips, camber, travel |
| `vehicle_dynamics/odometry` | `nav_msgs/Odometry`, ground truth of `base_footprint` |
| `vehicle_dynamics/markers` | wheels with their steer, camber and travel (redder under more load), tyre force arrows, trail |
| `vehicle_dynamics/track` | cones and centreline |
| `vehicle_dynamics/centreline` | `nav_msgs/Path` of the centreline, as the planner would send it (closed loops end on their first point) |
