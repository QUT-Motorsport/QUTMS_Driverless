# vehicle_config

Parameters that belong to one car: geometry, masses, tyres, steering hardware, sensor mounts. Each car has a folder in `vehicles/`, and the software loads the one named by `QUTMS_VEHICLE`.

```bash
export QUTMS_VEHICLE=qev6          # on each car, e.g. in ~/.bashrc (passed into docker)
ros2 launch vehicle_bringup system.launch.py vehicle:=qev6   # override for one launch
ros2 run vehicle_config show          # every value and the file it came from
ros2 run vehicle_config show steering
ros2 run vehicle_config show --overrides   # where setup or calibration replaced a model value
ros2 run vehicle_config show --nodes       # parameters each node gets
```

With no car picked, launches stop with an error rather than guessing.

## Layers

Each car folder holds up to three kinds of file. Later layers win:

| File | What goes in it | Who writes it |
|---|---|---|
| `model.yaml` | design data: hardpoints, masses, springs, tyres, aero, powertrain | tools only, regenerated when the design changes |
| `setup.yaml` | values set or measured on this car: actuator constants, limits, sensor mounts, anything measured that differs from the design | people only, tools refuse to write it |
| `calibration/*.yaml` | results of calibration missions | calibration tools |

So regenerating `model.yaml` never undoes what was set up on the car. If a new model value disagrees with something in `setup.yaml`, the setup value still wins, and `show --overrides` lists it so a stale override can be spotted.

`geometry.wheelbase`, `geometry.track_front` and `geometry.track_rear` are worked out from the contact patch hardpoints unless a layer sets them.

## Another car

A test car or an old car with changes can build on another car's folder:

```yaml
# vehicles/test_car/setup.yaml
inherits: qev6
steering:
  actuator:
    max_position: 8000
```

It gets all of `qev6`'s layers, then its own `model.yaml` (if any), `setup.yaml` and `calibration/`. A new year's car gets a new folder with its own `model.yaml` and `setup.yaml`.

Rebuild `vehicle_config` after adding a file (with `--symlink-install`, edits to existing files apply straight away).

## Using it from a launch file

```python
from vehicle_config.launch_utils import VehicleParams, vehicle_arg

Node(..., parameters=[package_yaml, VehicleParams("steering_actuator_node")])
# and add vehicle_arg() to the LaunchDescription
```

`node_params.yaml` maps each node's parameters to vehicle keys. The `urdf` entry gives the xacro arguments for `vehicle_urdf`.

From a tool or node:

```python
import vehicle_config
car = vehicle_config.load()          # QUTMS_VEHICLE, or load("qev6")
car["geometry.wheelbase"], car.source("geometry.wheelbase")
vehicle_config.write_layer("qev6", "calibration/steering", data)   # model or calibration only
```

## Hardpoints

`hardpoints.<corner>` holds each corner's points in metres, corners `front_left`, `front_right`, `rear_left`, `rear_right`:

| Key | Point |
|---|---|
| `contact_patch`, `wheel_centre` | tyre on the ground, wheel centre (its height is the loaded radius) |
| `bearing_outer`, `bearing_inner` | hub bearings, the line between them is the spin axis |
| `lower_front`, `lower_rear`, `lower_outer` | lower wishbone chassis pickups and ball joint |
| `upper_front`, `upper_rear`, `upper_outer` | upper wishbone chassis pickups and ball joint |
| `toe_inner`, `toe_outer` | tie rod on the rack (steered) or toe link on the chassis, and on the upright |
| `rod_wheel`, `rod_rocker` | push or pull rod ends |
| `rocker_front`, `rocker_rear` | rocker pivot bearings |
| `heave_mount`, `roll_mount` | heave and roll element eyes on the rocker (`springs: heave_roll`) |
| `spring_rocker`, `spring_chassis` | coil-over eyes (`springs: corner`) |

`suspension.<axle>` says how they connect (`steered`, `rod`, `rod_mount`, `springs`) and holds the springs, dampers and stops. `parts.<corner>` lists the masses with the share of each that moves with the wheel.

## Tyres

`model.yaml` names the tyre fit files but they are not in the repo: the TTC data they come from can't be published. Keep them locally and point `QUTMS_TYRE_DIR` at the folder.
