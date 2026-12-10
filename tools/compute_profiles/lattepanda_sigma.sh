#!/usr/bin/env bash
# limit a command to about a LattePanda Sigma's compute
# lattepanda_sigma.sh ros2 launch mppi_controller mppi_sim.launch.py
set -euo pipefail
P_CPUS=${P_CPUS:-0-7}
E_CPUS=${E_CPUS:-12-19}
QUOTA=${QUOTA:-1490%}
exec systemd-run --user --scope --quiet -p CPUQuota="$QUOTA" -p MemoryMax=16G -- taskset -c "$P_CPUS,$E_CPUS" "$@"
