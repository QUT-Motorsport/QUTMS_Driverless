# vehicle_dynamics

15 DOF model of the car picked with `QUTMS_VEHICLE`, built from its `vehicle_config` values. C++ library (`vehicle_dynamics::vehicle_dynamics`) plus a `check` tool.

Body x, y, yaw, heave, roll and pitch, four wheel heights, four wheel spins and the steering rack, plus a lag on each tyre's slip angle.

- **Suspension.** Double wishbone corners are solved once into tables of spindle direction, contact patch and wheel centre against wheel travel and rack travel. The push/pull rod rockers drive the heave and roll elements, or corner coil-overs. Springs are preloaded so the design pose is the static pose. Jacking comes from the contact patch path.
- **Tyres.** PAC2002 from `.tir` files, lateral and longitudinal from separate fits if needed. Combined slip uses the file's own terms, or a friction ellipse when the fit has none. `grip_scale` scales Fx, Fy and the aligning moment together, so the pneumatic trail stays the fitted one.
- **Steering.** The rack is driven through the column stiffness, and the tyre forces push back on it, so the model gives rack force and steering wheel torque.
- **Drive.** Motor torque curve, power limit, motor/inverter/pack limits, motor drag, brakes with bias, traction control and ABS.

```bash
export QUTMS_TYRE_DIR=~/tyres        # .tir files, not in the repo
ros2 run vehicle_dynamics check --step-steer
```

```cpp
#include "vehicle_dynamics/simulator.hpp"
using namespace vehicle_dynamics;

Model m = load();                     // QUTMS_VEHICLE, or load("qev6")
Simulator sim(m, 0.001);
State x = m.initial_state(10.0);
Controls c{m.rack_for_steer(0.1), 0.0, 0.3, 0.0};   // rack (m), rack rate, throttle, brake
sim.step(x, c);
Outputs o = sim.outputs(x, c);        // tyre forces, loads, slips, travels, rack force, ...
```

```cmake
find_package(vehicle_dynamics REQUIRED)
target_link_libraries(my_node vehicle_dynamics::vehicle_dynamics)
```

States are indexed by the constants in `model.hpp` (`U`, `R`, `PHI`, `ZW + i`, ...), with wheels in FL, FR, RL, RR order. A 1 kHz RK4 step runs at about 150x real time.

`load_car()` reads the car's layers the same way as the Python `vehicle_config` loader: `model.yaml`, `setup.yaml` (with `inherits`), then `calibration/*.yaml`.

## Checked against

The QEV6's numbers when this was built (`test/test_vehicle_dynamics.cpp`, the model tests skip unless `QUTMS_TYRE_DIR` is set):

| | |
|---|---|
| mass | 313.296 kg |
| static camber / toe | front -2.391 / -0.658 deg, rear -0.634 / 0 deg |
| front wheel rate | 70.5 N/mm |
| roll stiffness, with tyres | 557.9 N m/deg |
| step steer, 50 km/h, 6 mm rack | yaw rate -28.47 deg/s, ay -0.703 g, roll -0.595 deg, rack force -696 N, steering torque 9.73 N m, front LLTD 0.389 |

The dampers and the body inertias are estimates, not measurements. Put measured values in the car's `setup.yaml`.
