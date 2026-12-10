# sim_orchestrator

A page in the browser to start, restart and disturb runs of the vehicle dynamics sim, with or without MPPI.

```bash
export QUTMS_TYRE_DIR=<folder with the .tir files>
ros2 run sim_orchestrator orchestrator      # then open http://localhost:8090
ros2 run sim_orchestrator orchestrator --start --port 8090   # start a run with the saved settings straight away
```

- **Run** (on restart): track (the bag tracks in vehicle_dynamics_sim/tracks and the qutms_sim worlds), vehicle,
  MPPI or the sim's own pure pursuit on the centreline, the corridor from cones and its centre, the
  LattePanda Sigma compute cap for the controller (tools/compute_profiles/lattepanda_sigma.sh), Foxglove bridge.
- **Fake cones** (on restart): inside the track, swapped colours, clusters, lone cones and shapes outside, and the
  seed that places them.
- **Disturb the car** (now): shoves, yaw, spin and slide kicks, speed changes, scaled by the strength slider.
  Sent on `vehicle_dynamics/perturb`.
- **Live settings** (now): MPPI max speed, edge margin, assumed latency, recovery braking, emergency stop; the
  sim's actuator delay, real time factor, pure pursuit speed and the return to the start when off the track.

Settings are kept in `~/.ros/sim_orchestrator.json`, the run's output in `~/.ros/sim_orchestrator.log`.
The Sigma cap limits only the controller; the sim and Foxglove bridge still share the same cores.
