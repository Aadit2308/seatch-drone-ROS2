# Test results from development

Run on 23 December 2026 with ROS 2 Jazzy (RoboStack packages) and Gazebo Sim 8.10 (Harmonic), Ubuntu 24.04,
2 CPU cores, no GPU, `lightweight` profile, dashboard server running. Distances are measured by a separate checker
from `/tf` and the exact obstacle list, not by the navigation code. Drones are 1 m wide.

| Scenario | Drones | Result | Closest drones | Closest obstacle | Speed | Memory |
|---|---|---|---|---|---|---|
| single: cross the mountains and land | 1 | passed | n/a | 3.5 m | 0.99x | 675 MB |
| group: one shared destination | 10 | 10 of 10 arrived | 4.5 m | 3.2 m | 0.94x | 737 MB |
| different: crossing routes, bad targets refused | 6 | passed | 4.0 m | 2.8 m | 0.97x | 710 MB |
| pause_reset: pause, resume, reset, add, remove | 4-5 | passed | 4.5 m | 2.9 m | 0.90x | 705 MB |
| rescue: search with a forced motor fault | 12 | 6 of 6 people found | 4.4 m | 2.7 m | 0.94x | 752 MB |
| full_fleet: hard, storm, moving no-fly zones | 15 | 8 of 8 found, 3 drones lost to simulated faults | 4.1 m | 2.7 m | 0.93x | 770 MB |
| endurance: 16 missions, 30 simulated minutes | 12 | 16 of 16 succeeded, memory 752 MB at start and end | 3.7 m | 1.7 m | 0.94x | 752 MB |

Unit tests: 31 of 31 passed. 24 resets in a row left every drone home with a full battery.
The navigation code was also compiled and tested with OMPL 1.7.

The endurance, single, group, different and full_fleet runs were made before the last fix, which only changed how
the battery is handled during a reset. pause_reset and rescue were repeated after it.

Memory is all simulation processes together. The Gazebo window adds about 880 MB (measured with software rendering).
The web browser is not included.

Not measured or tested here:
- FPS and GPU load on real graphics hardware (the test machine has no GPU). The dashboard shows FPS live, and GPU load for NVIDIA cards.
- Ubuntu 26.04 itself. The install script was run on the test machine described above.
- The `high` profile, RViz2 and rosbag2 recording.
