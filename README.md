# Makespan-Optimal MAPF for Mobile Robots

This multi-agent pathfinding (MAPF) planner selects routes and schedules robot movements to minimize the **makespan**, the time at which the last robot reaches its goal. It accounts for turning, acceleration, and braking when computing travel times. A completed search guarantees the minimum makespan over the generated candidate routes under the planner’s reservation rules. The included warehouse simulation demonstrates the planner with three Clearpath Husky A300 robots using ROS 2 Jazzy and Gazebo Harmonic.

## Quick Start

Offline planning, validation, and simulation require Python 3.10 or later, without ROS 2 or Gazebo.

Run the following commands from the repository root to generate, validate, and simulate a schedule.

```bash
python3 mapf.py
python3 validate_paths.py
python3 simulate.py
```

By default, `mapf.py` uses the following parameters.

| Parameter | Default | Description |
|---|---|---|
| `--routing` | `time` | Rank routes by estimated travel time. |
| `--candidates` | `8` | Retain up to eight seed routes per robot. |
| `--shortcut` | `greedy` | Generate additional shortcut routes. |
| `--solver` | `conflict` | Minimize makespan, then total arrival time, then total distance. |

To visualize the computed routes and execution timeline, install Matplotlib and run

```bash
python3 visualizer.py --save plan.png
```

For a complete list of available planner options, run

```bash
python3 mapf.py --help
```

You can also use `--help` on any other command-line script to see its options.

## Project Layout

### Planning and Configuration

| Path | Purpose |
|---|---|
| [`config/map_config.json`](config/map_config.json) | Defines the warehouse geometry, start poses, and goals. |
| [`mapf.py`](mapf.py) | Generates candidate routes, schedules the fleet, and saves the validated plan. |
| [`planner/`](planner/) | Implements routing, motion profiles, conflict resolution, waypoint refinement, and validation. |
| [`plans/mapf_paths.json`](plans/mapf_paths.json) | Stores waypoints, drive times, and release conditions for each robot. |

### Validation and Visualization

| Path | Purpose |
|---|---|
| [`validate_paths.py`](validate_paths.py) | Checks route geometry, motion timing, and release conditions. |
| [`simulate.py`](simulate.py) | Runs the controller offline and reports arrival times and minimum sampled separation. |
| [`visualizer.py`](visualizer.py) | Exports the route map and timeline or displays live robot poses. |

### ROS 2 and Gazebo

| Path | Purpose |
|---|---|
| [`generate_warehouse.py`](generate_warehouse.py) | Generates the Gazebo world from the map configuration. |
| [`worlds/`](worlds/) | Contains the warehouse model in Simulation Description Format (SDF). |
| [`launch/`](launch/) | Starts Gazebo and spawns the robots. |
| [`gazebo.py`](gazebo.py) | Reads robot poses from Gazebo. |
| [`controller.py`](controller.py) | Executes the schedule using pose feedback and release conditions. |

## Planning Algorithm

1. **Route generation.** Heading-aware Dijkstra search ranks routes on a visibility graph by estimated travel time, including turns, acceleration, and braking.
2. **Conflict resolution.** The scheduler compares alternative routes and crossing orders. Pairwise makespan bounds help prune branches that cannot improve the current schedule.
3. **Waypoint refinement.** The planner adjusts intermediate waypoints that affect the last arrival, then reschedules the fleet using both original and refined routes.

### Solver Selection

All three solvers minimize predicted makespan over the same candidate routes and reservation rules.

| Solver | When to use it |
|---|---|
| `conflict` (default) | Break makespan ties by total arrival time, then total distance. |
| `makespan` | Skip tie-breaking to reduce planning time when only the last arrival matters. |
| `exhaustive` | Verify the default solver on small instances by enumerating route combinations. |

## Reservations and Release Conditions

A stationary robot reserves its centre point. A moving robot reserves the remaining segment of its drive. The planner requires **1.70 m** of separation between reservations to maintain **1.50 m** of centre separation with up to **0.10 m** of tracking error per robot.

A robot can enter a shared aisle once the other robot’s remaining segment clears its entire next drive. From rest, the controller checks alignment, scheduled departure time and measured releases.

At eligible corners with no planned wait, the controller can turn while moving once every required release is observed. These turns can begin before the nominal departure time. If clearance is still missing within 0.40 m of the waypoint, the robot stops and pivots. The planner retains its stop-and-pivot timing model, so simulated and predicted makespans can differ.

| `requires` entry in [`plans/mapf_paths.json`](plans/mapf_paths.json) | Release condition |
|---|---|
| `[robot, drive]` | The specified robot has completed the drive. |
| `[robot, drive, fraction]` | The robot has reached the specified fraction of the drive. |

Robot indices start at zero and drive numbers start at one.

## ROS 2 and Gazebo

### Prerequisites

Use **Ubuntu 24.04**, **ROS 2 Jazzy**, and **Gazebo Harmonic**. 

With the ROS 2 package repository configured, install the [Clearpath simulator](https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/install/) and Python dependencies.

```bash
sudo apt install ros-jazzy-clearpath-simulator python3-numpy python3-matplotlib python3-protobuf
```

Run commands from the repository root and source ROS 2 in each terminal.

```bash
source /opt/ros/jazzy/setup.bash
```

### First Launch

Copy the three robot configurations to the Clearpath setup directory. This preserves existing `robot.yaml` files.

```bash
for id in 1 2 3; do
  setup="$HOME/clearpath_sim/robot$id"
  mkdir -p "$setup"
  if [ ! -e "$setup/robot.yaml" ]; then
    cp "config/robot$id/robot.yaml" "$setup/robot.yaml"
  fi
done

ros2 launch launch/three_robots.launch.py generate:=true
```

### Subsequent Launches

```bash
ros2 launch launch/three_robots.launch.py
```

| Launch argument | Purpose |
|---|---|
| `generate:=true` | Regenerate Clearpath launch files and parameters after editing local robot configurations. |
| `headless:=true` | Run Gazebo without the graphical interface. |
| `setup_root:=/path/to/clearpath_sim` | Override the default `~/clearpath_sim` directory. |

### Plan Execution

In a second terminal, start the live visualizer and verify that all robots appear at their starting positions.

```bash
/usr/bin/python3 visualizer.py
```

In a third terminal, enable motion and execute the saved plan.

```bash
/usr/bin/python3 controller.py --arm
```

Omit `--arm` to monitor readiness without moving the robots. Press **Ctrl+C** in the controller terminal to send zero velocity commands. 

Restart Gazebo before replaying a plan.

## Warehouse Configuration

Edit [`config/map_config.json`](config/map_config.json) to change the warehouse or fleet.

| Setting | Convention |
|---|---|
| Grid | Cell `(1, 1)` is centred at the origin. Columns increase along +x and rows along −y. |
| Robot pose | `start` and `goal` use `[row, column]`. The initial heading `spawn_yaw` is in radians. |
| Robot order | Each `robotN/robot.yaml` must match the namespace of the corresponding robot in the map. |

After changing the floor or shelves, regenerate the Gazebo world.

```bash
/usr/bin/python3 generate_warehouse.py
```

After any map, robot, or motion limit change, [regenerate and validate the plan](#quick-start) before restarting Gazebo.
