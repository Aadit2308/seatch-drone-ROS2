#!/bin/bash
# Starts the simulation and opens the dashboard.
#   bash scripts/3_run.sh                                  12 drones, lightweight (no Gazebo window)
#   bash scripts/3_run.sh drones:=6 profile:=balanced      any launch option can be added
cd "$(dirname "$0")/.."
[ -f install/setup.bash ] || { echo "Not built yet. Run scripts/2_build.sh first."; exit 1; }
source scripts/env.sh || exit 1
if pgrep -f "sar_world_" >/dev/null; then echo "A simulation is already running. Close it first (Ctrl+C in its window)."; exit 1; fi
port=8080; for a in "$@"; do case "$a" in port:=*) port="${a#port:=}";; esac; done
( for _ in $(seq 60); do sleep 1; curl -fs -o /dev/null "http://localhost:$port/" && { xdg-open "http://localhost:$port" >/dev/null 2>&1; exit; }; done ) &
ros2 launch simulation_world sim.launch.py "$@"
