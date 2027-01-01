<h1 align="center">Makespan-Optimal MAPF for Mobile Robots</h1>

<p align="center">
  Multi-agent pathfinding and motion scheduling for mobile robot fleets.
</p>

<p align="center">
  <a href="https://docs.python.org/3.10/"><img alt="Python 3.10+" src="https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&amp;logoColor=white"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-6554C0?logo=ros&amp;logoColor=white"></a>
  <a href="https://releases.ubuntu.com/24.04/"><img alt="Ubuntu 24.04" src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&amp;logoColor=white"></a>
  <a href="https://gazebosim.org/docs/harmonic/"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-E59400"></a>
  <a href="LICENSE"><img alt="MIT License" src="https://img.shields.io/badge/License-MIT-238636"></a>
</p>

<p align="center">
  <a href="#quick-start">Quick Start</a> ·
  <a href="#planning-algorithm">Planning Algorithm</a> ·
  <a href="#gazebo-demo">Gazebo Demo</a> ·
  <a href="#warehouse-configuration">Warehouse Configuration</a> ·
  <a href="#project-layout">Project Layout</a>
</p>

<p align="justify">
  <strong>Makespan-Optimal MAPF</strong> plans routes and decides when each robot can enter a shared aisle. It accounts for turning, acceleration and braking to minimize the <strong>makespan</strong>, the time until the last robot reaches its goal. A completed search finds the shortest predicted makespan among the generated routes under the planner’s reservation rules.
</p>

<p align="center">
  <img src="assets/warehouse.gif" width="90%" alt="Three Husky robots follow colour-coded routes through warehouse aisles to matching flags.">
</p>

<p align="center">
  <em>Three Clearpath Husky A300 robots following the saved warehouse plan. Offline controller simulation replayed at 4× speed.</em>
</p>

## Quick Start

Planning, validation and offline simulation require **Python 3.10 or later**. Only the [Gazebo Demo](#gazebo-demo) requires ROS 2 and Gazebo.

**1. Clone the repository**

```bash
git clone https://github.com/imarfat/mapf.git
cd mapf
```

**2. Generate and validate the plan**

```bash
python3 mapf.py
python3 validate_paths.py
```

The planner writes each robot’s waypoints, drive times and release conditions to [`plans/mapf_paths.json`](plans/mapf_paths.json).

**3. Run the offline simulation**

```bash
python3 simulate.py
```

The simulator reports each robot’s arrival time, the fleet makespan and the minimum sampled distance between robot centres.

**4. Visualize the plan (optional)**

With Matplotlib installed, export the routes and execution timeline to `plan.png`.

```bash
python3 visualizer.py --save plan.png
```

<details>
<summary>Planner defaults and command-line options</summary>

| Parameter | Default | Description |
|---|---|---|
| `--routing` | `time` | Rank routes by estimated travel time. |
| `--candidates` | `8` | Retain up to eight seed routes per robot. |
| `--shortcut` | `greedy` | Generate additional shortcut routes. |
| `--solver` | `conflict` | Minimize makespan, then total arrival time, then total distance. |

Run `python3 mapf.py --help` for the full list of planner options. The other scripts also accept `--help`.

</details>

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

### Reservations and Release Conditions

A stationary robot reserves its centre point. A moving robot reserves the remaining segment of its drive. The planner requires **1.70 m** of separation between reservations to maintain **1.50 m** of centre separation with up to **0.10 m** of tracking error per robot.

A robot can enter a shared aisle once the other robot’s remaining segment clears its entire next drive. From rest, the controller checks alignment, scheduled departure time and measured releases.

At eligible corners with no planned wait, the controller can turn while moving once every required release is observed. These turns can begin before the nominal departure time. If clearance is still missing within 0.40 m of the waypoint, the robot stops and pivots. The planner retains its stop-and-pivot timing model, so simulated and predicted makespans can differ.

| `requires` entry in [`plans/mapf_paths.json`](plans/mapf_paths.json) | Release condition |
|---|---|
| `[robot, drive]` | The specified robot has completed the drive. |
| `[robot, drive, fraction]` | The robot has reached the specified fraction of the drive. |

Robot indices start at zero and drive numbers start at one.

## Gazebo Demo

Watch three Clearpath Husky A300 robots execute the [validated plan](#quick-start) in a simulated warehouse.

### Requirements

Use **Ubuntu 24.04**, **ROS 2 Jazzy**, and **Gazebo Harmonic**. 

With the ROS 2 package repository configured, install the [Clearpath simulator](https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/install/) and Python dependencies.

```bash
sudo apt install ros-jazzy-clearpath-simulator python3-numpy python3-matplotlib python3-protobuf
```

Run commands from the repository root and source ROS 2 in each terminal.

```bash
source /opt/ros/jazzy/setup.bash
```

### Run the demo

**1. Start Gazebo in the first terminal**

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

For subsequent launches, run

```bash
ros2 launch launch/three_robots.launch.py
```

| Launch argument | Purpose |
|---|---|
| `generate:=true` | Regenerate Clearpath launch files and parameters after editing local robot configurations. |
| `headless:=true` | Run Gazebo without the graphical interface. |
| `setup_root:=/path/to/clearpath_sim` | Override the default `~/clearpath_sim` directory. |

**2. Open the live visualizer**

In a second terminal, start the live visualizer and verify that all robots appear at their starting positions.

```bash
/usr/bin/python3 visualizer.py
```

**3. Execute the plan in a third terminal**

Omit `--arm` to check readiness before enabling motion.

```bash
/usr/bin/python3 controller.py --arm
```

> [!IMPORTANT]
> Press **Ctrl+C** in the controller terminal to send zero velocity commands. Restart Gazebo before replaying a plan.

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
