# Husky MAPF · Makespan

This standalone three-Husky A300 Gazebo project optimizes predicted time to the last arrival. Each robot pivots, accelerates, drives and brakes to rest at selected waypoints. The planner uses straight lines at any heading, with explicit release conditions when robots share space.

## Try the included map offline

From this directory, run the following with Python 3.10 or later. Only the plot needs Matplotlib.

```bash
python3 mapf_demo.py
python3 validate_paths.py
python3 simulate.py
python3 mapf_visualizer.py --save plan.png
```

The planner saves a timed plan in `mapf_paths.json`. The visualizer plots the selected routes and their predicted timeline. The offline run feeds the same controller synthetic poses every 50 ms with 120 ms first-order drive lag. Gazebo has its own physics and measured timing.

## How it chooses a plan

The default command is equivalent to the first example below. Each planning command replaces `mapf_paths.json` after validation.

```bash
python3 mapf_demo.py --routing distance --shortcut greedy --candidates 8
python3 mapf_demo.py --routing time --shortcut none
python3 mapf_demo.py --routing hybrid --shortcut greedy --candidates 12
```

| Option | Effect |
|---|---|
| `--routing distance` | Dijkstra minimizes Euclidean path length, breaking ties by drive count. |
| `--routing time` | Dijkstra minimizes solo execution time using the spawn yaw, pivots and rest-to-rest drives from `timing.py`. |
| `--routing hybrid` | Combine the two seed sets and remove duplicates. |
| `--candidates N` | Keep up to N diverse seeds per robot per strategy before adding bend variants. Hybrid can therefore start with up to 2N seeds per robot. |
| `--shortcut none` | Keep the seeds and alternate right-angle bends without simplifying them. |
| `--shortcut greedy` | Also try one simplification per route by repeatedly driving to the last visible waypoint in route order. Keep the originals for waiting and remove duplicates. |

Time routing stores the incoming directed edge at each vertex. A drive costs the time to pivot from the previous heading plus the time to accelerate, travel and brake. The reverse search starts at zero on all edges entering the goal, with no final orientation required. It traverses transitions backwards using their forward costs. Matching the two searches on the same incoming edge charges the turn at an intermediate vertex exactly once. The seed ranking uses solo time, so it cannot anticipate waits imposed by other robots.

The planner minimizes the latest arrival, then total arrival time, then distance. It searches the generated routes and precedence orders with lower-bound pruning. The result is optimal within this finite set and its conservative reservations. A route may be excluded by the candidate limit or the requirement to reserve whole segments. A failed search does not establish physical infeasibility.

## Warehouse comparison

Run `python3 benchmark.py --runs 5 --candidates 8` to reproduce the experiment without changing the saved plan. The table shows five runs per configuration on Python 3.12.3, with the same map, motion limits, reservations and controller. The starting configuration rotates between rounds. Median wall time includes graph construction, routing, scheduling and validation, excluding file I/O and simulation. All 30 plans passed validation. Each mode produced the same plan across its five runs, so the benchmark simulates it once with the standard 50 ms period and 120 ms lag.

| Routing | Shortcut | Predicted s | Offline s | Median plan s | Distance m | Wait s | Stops | Routes | Combinations | Min sep m |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| distance | none | 43.048 | 43.60 | 2.708 | 69.754 | 3.447 | 8 | 22/27/22 | 13,068 | 2.447 |
| distance | greedy | 43.048 | 43.60 | 3.411 | 69.735 | 5.602 | 7 | 24/32/24 | 18,432 | 2.446 |
| time | none | 42.548 | 43.10 | 2.127 | 69.271 | 5.661 | 7 | 22/26/19 | 10,868 | 1.955 |
| time | greedy | 42.548 | 43.10 | 2.580 | 69.271 | 5.661 | 7 | 23/30/22 | 15,180 | 1.955 |
| hybrid | none | 42.548 | 43.10 | 4.738 | 69.271 | 5.661 | 7 | 28/37/28 | 29,008 | 1.955 |
| hybrid | greedy | 42.548 | 43.10 | 5.855 | 69.271 | 5.661 | 7 | 30/44/31 | 40,920 | 1.955 |

Distance, waiting and intermediate stops are fleet totals from the plan. Waiting excludes pivot and drive time. Stops count interior waypoints, including those without a scheduled wait. Routes are unique counts for Huskies 1/2/3. Combinations are their product before pruning. Minimum separation is the smallest sampled centre distance in the offline simulation.

For this map, `--routing time --shortcut none` gave the lowest median planning time and tied for the best makespan. Husky 1 waits at (4.5, −1.5) and leaves at the same 21.83 s release as the default. Its eastbound drive is 0.5 m shorter, saving 0.50 s. Minimum sampled separation decreased from 2.446 m to 1.955 m, above the 1.50 m controller limit. Greedy shortcutting removes one stop in distance mode but leaves the release time unchanged. Hybrid adds combinations without further improvement. Timing depends on hardware and the route sets depend on the map. The CLI default remains distance with greedy shortcutting.

## Waypoint and drive reservations

A waiting or pivoting robot reserves its centre point with the same 1.70 m planned separation used for drives. Only a moving robot reserves its entire drive segment. Once it parks, only the goal remains occupied. Both drives adjoining a waypoint include that point, so no other robot can pass through it during a delayed wait. The planner checks point–point, point–segment and segment–segment conflicts. Each selected order becomes a measured completion dependency in the existing JSON format.

With the default options on the supplied map Husky 1 drives directly from (3.5, −12) to (4, −1.5), turns east and waits there for Husky 3 to finish its second drive. Its eastbound drive starts at 21.83 s. The predicted makespan falls from 47.94 to 43.05 s. The offline result falls from 48.65 to 43.60 s.

Run **python3 -m unittest -v** on the supplied map to compare the regenerated schedule with baseline_paths.json, the original whole-segment plan, and exercise delayed arrivals and conflicting holds. The baseline is for regression tests only.

The motion limits in `timing.py` apply to planning and control. Changing them requires replanning. The controller checks scheduled departure times and waits for measured completion of prerequisite drives. It reports elapsed simulation time from readiness until the last measured arrival.

## Requirements

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. With the ROS 2 apt repository configured, install the simulator and Python dependencies.

```bash
sudo apt install ros-jazzy-clearpath-simulator python3-numpy python3-matplotlib python3-protobuf
source /opt/ros/jazzy/setup.bash
```

See the [Clearpath simulator installation guide](https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/install/) for setup details. Run the commands below from the repository root and source the ROS setup in each new terminal. The commands use Ubuntu's system Python, which can load the apt-installed Protobuf dependency used by the Gazebo message bindings.

## Change the warehouse

Edit `map_config.json`. Cell (1, 1) is centred at the origin. Columns increase along x and rows along negative y. After changing the floor or shelves, regenerate the world with `/usr/bin/python3 generate_warehouse.py`. Rerun planning and validation after any map or robot changes.

## Launch the warehouse

The [project launcher](launch/three_robots.launch.py) starts Gazebo through Clearpath's `clearpath_gz` package. Once the simulation clock is available, it spawns the robots one at a time and waits for drive odometry from each robot before spawning the next. Each robot spawns at the centre of its `start` cell in `map_config.json`. Set `spawn_yaw` in radians to change its starting heading. After changing a start or goal cell, rerun `mapf_demo.py` and restart the simulation.

If you already have generated Clearpath configurations under `~/clearpath_sim/robot1`, `robot2`, and `robot3`, run:

```bash
ros2 launch launch/three_robots.launch.py
```

On a fresh setup, copy the three [simulation robot configurations](config/) into your local Clearpath setup directory. The copy step preserves any existing `robot.yaml` files.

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

The `robot1`, `robot2`, and `robot3` directories follow the order of the robots in `map_config.json`. Clearpath writes the generated launch and parameter files under the local setup directory. Use `setup_root:=/path/to/clearpath_sim` for another setup directory or `headless:=true` to run without the Gazebo window. Use `generate:=true` on a fresh setup or after changing the local robot YAML files. The default reuses the generated files.

## Run in Gazebo

Start the visualizer in a second sourced terminal and wait for all three robot markers at their starts.

```bash
/usr/bin/python3 mapf_visualizer.py
```

In a third sourced terminal start the timed controller.

```bash
/usr/bin/python3 mapf_controller.py --arm
```

Ctrl+C sends zero velocities. Restart the simulation before replaying a plan. The optional speed and rounding flags from the grid demo are superseded by the timing model here.
