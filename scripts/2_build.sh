#!/bin/bash
# Builds the workspace. Uses one compiler job when there is little free memory.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh || exit 1
avail=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
jobs=2; [ "$avail" -lt 4000 ] && jobs=1
echo "Free memory: ${avail} MB, compiling with $jobs job(s)"
MAKEFLAGS="-j$jobs" CMAKE_BUILD_PARALLEL_LEVEL=$jobs colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
echo -e "\nBuilt. Next: bash scripts/3_run.sh"
