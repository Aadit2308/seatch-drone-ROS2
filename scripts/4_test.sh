#!/bin/bash
# Runs the unit tests, then the flight scenarios in real Gazebo. Results: sar_test_report.json
#   bash scripts/4_test.sh                 everything short (about 15 minutes)
#   bash scripts/4_test.sh single group    chosen scenarios
cd "$(dirname "$0")/.."
source scripts/env.sh || exit 1
colcon test --parallel-workers 1 --return-code-on-test-failure --packages-select drone_simulation safe_navigation simulation_world fleet_manager mission_manager simulation_tests; unit=$?
colcon test-result
ros2 run simulation_tests run_scenarios "$@"; flight=$?
[ $unit -eq 0 ] && [ $flight -eq 0 ] && echo "ALL PASSED" || { echo "SOMETHING FAILED, see above"; exit 1; }
