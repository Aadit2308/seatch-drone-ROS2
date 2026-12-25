# Mountain rescue: a ROS 2 drone fleet simulation

1 to 15 simulated drones search the mountain map for missing people, or fly to destinations you click on.
Everything together used less than 1 GB of RAM in testing, not counting the browser.
It runs on ROS 2 Jazzy and Gazebo Harmonic. You control it from a 3D page in your web browser.

This is a simulation only. It has no MAVLink, no flight-controller link and no hardware interface, and it contains
no opposing drones, pursuit or evasion.

## Set it up (Ubuntu 24.04 or 26.04)

You need at least 15 GB of free disk space and an internet connection.

1. Put `sar_ws.zip` in your Downloads folder, open a terminal (Ctrl+Alt+T) and unpack it:

       cd ~ && unzip ~/Downloads/sar_ws.zip && cd ~/sar_ws

2. Install ROS 2 Jazzy, Gazebo Harmonic and the build tools. They go into `~/.sar_ros`, separate from any other ROS:

       bash scripts/1_install.sh

3. Build:

       bash scripts/2_build.sh

4. Start. Your browser opens at http://localhost:8080

       bash scripts/3_run.sh

Stop it with Ctrl+C in the terminal. Your older `~/swarm_ws` and `~/PX4-Autopilot` folders are not touched.

## Use the dashboard

- **Search mission:** press Start. The drones share out the area and return when everyone is found.
- **Your own destinations:** pick a drone in the list (Shift-click for more, or Select all), then right-click the map.
  Press Start. While it is running, new destinations take effect at once. "Land there" makes them land.
- **Camera:** drag to turn, right-drag to move, wheel to zoom, W A S D Q E to fly. Top and Follow are on the right.
- **Weather** can change at any time. **Difficulty** and **Scenario number** can change before Start.
  The same scenario number always gives the same people, weather and no-fly zones.
- **Break down** on a selected drone simulates a motor fault.

If a destination is on a building, tree or steep slope, the drone uses the nearest safe spot. Points inside a
no-fly zone or outside the map are refused.

## In a virtual machine with 5 GB of RAM

Use the default `lightweight` profile. Gazebo then runs without its own window and the browser shows the 3D view.
Virtual machines draw 3D slowly, so it is much better to open the page in the browser of the **host** computer:

1. In VirtualBox: Settings > Network > Adapter 1 > Port Forwarding. Add a rule: host port 8080, guest port 8080.
2. In the VM: `bash scripts/3_run.sh host:=0.0.0.0`
3. On Windows, open http://localhost:8080

`host:=0.0.0.0` lets anyone on the VM's network open the dashboard, so only use it on a network you trust.

## Launch options

    bash scripts/3_run.sh drones:=6 difficulty:=hard weather:=storm

| Option | Default | Values |
|---|---|---|
| `profile` | lightweight | `lightweight`, `balanced` (Gazebo window, shadows), `high` (finer physics and textures) |
| `drones` | 12 | 1 to 15 |
| `difficulty` | normal | `easy`, `normal`, `hard` |
| `weather` | auto | `clear`, `windy`, `rain`, `fog`, `storm`, `auto` |
| `seed` | 1 | scenario number |
| `gui` | auto | `true` or `false` forces the Gazebo window on or off |
| `rviz` | false | `true` opens RViz2 |
| `record` | false | `true` saves a rosbag2 recording in `sar_bag` |
| `host`, `port` | 127.0.0.1, 8080 | address of the dashboard |

## Packages

| Package | Job |
|---|---|
| `swarm_interfaces` | Messages, services and the FlyTo action |
| `drone_description` | SDF and Xacro drone models |
| `simulation_world` | Your map, generated roads/buildings/trees, weather, no-fly zones, launch file |
| `drone_simulation` | C++ Gazebo plugin: 6-degree-of-freedom motion, inertia, drag, wind |
| `safe_navigation` | C++: 3D occupancy grid, OMPL routes, obstacle avoidance, separation, landing |
| `fleet_manager` | Spawning, battery, radio delay and loss, faults |
| `mission_manager` | Destinations, search sharing, mission result |
| `dashboard` | Web page and its server |
| `simulation_tests` | Flight scenarios and measurements |

Each drone has its own namespace:

    /friendly/drone_01/odom  cmd_vel  motors  plan  altitude  battery  nav_command  nav_status  uplink

Shared: `/fleet/status`, `/mission/status`, `/mission/events`, `/environment`, `/tf`, `/clock`.
Services: `/mission/assign`, `/mission/control`, `/fleet/configure`, `/environment/set`. Action: `/mission/fly_to`.
Map, Gazebo and ROS all use one frame, `world`: metres, x east, y north, z up, origin at the centre of the map.

Example from a terminal (first `source ~/sar_ws/scripts/env.sh`):

    ros2 service call /mission/assign swarm_interfaces/srv/AssignDestination "{drones: [drone_01], target: {x: 110.0, y: 0.0}}"
    ros2 service call /mission/control swarm_interfaces/srv/MissionControl "{command: start, mode: manual}"

## Test

    bash scripts/4_test.sh                  # unit tests and all short flights
    bash scripts/4_test.sh rescue           # one flight scenario
    source scripts/env.sh
    ros2 run simulation_tests run_scenarios --list
    ros2 run simulation_tests run_scenarios endurance      # 30 simulated minutes

Results are saved in `sar_test_report.json`, with a log per scenario. See `TEST_RESULTS.md` for the results from development.

## Problems

| What you see | What to do |
|---|---|
| Build stops with "Killed" | Not enough memory. Close other programs, add swap, run `2_build.sh` again. It continues where it stopped. |
| "cannot open port 8080" | Something else uses it. Add `port:=8090` and open http://localhost:8090 |
| Page says "No connection" | The simulation stopped. Look in the terminal for the first red line. |
| 3D view is slow | Set Quality to Low, or use the host browser as described above. |
| Simulation speed is well below 1.00× | Use fewer drones, or the lightweight profile. |
| Drones never appear | Close old simulations: `pkill -f sar_world_`, then start again. |
| Gazebo window is black in a VM | Add `gui:=false`. The dashboard does not need that window. |

## Change the world

Edit `src/simulation_world/simulation_world/generate_world.py`, then:

    source scripts/env.sh && cd src/simulation_world && python3 -m simulation_world.generate_world && cd ../.. && bash scripts/2_build.sh

The heightmap itself is only read, never changed.
"# seatch-drone-ROS2" 
