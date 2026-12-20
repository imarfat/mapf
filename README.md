# Makespan-optimal MAPF

This multi-agent path finding (MAPF) planner coordinates robots to minimize **makespan**, the time when the last robot reaches its goal. A completed search is optimal within the generated candidate routes and reservation rules. The included warehouse example uses three Husky A300 robots.

## Quick start

Run these commands from the project root with Python 3.10 or later. The included plan is ready to validate and simulate without ROS or Gazebo.

```bash
python3 mapf.py help
python3 validate_paths.py
python3 simulate.py
```

The checked-in plan predates waypoint refinement (40.80 s predicted, 41.30 s offline). Running the planner below generates the refined plan with a predicted makespan of **39.18 s** and an offline makespan of **39.70 s**. Only the plot requires Matplotlib.

```bash
python3 mapf.py --routing time --shortcut none
python3 visualizer.py --save plan.png
```

Running `python3 mapf.py` without flags replaces the saved plan using time routing and greedy shortcutting. Use `--help` on any command-line script to see its options.

## Project layout

| Path | Purpose |
|---|---|
| [mapf.py](mapf.py) | Generate candidate routes, schedule the fleet and save the validated plan |
| [planner/](planner/) | Geometry, routing, waypoint refinement, motion profiles, conflict search, reservations and validation |
| [config/map_config.json](config/map_config.json) | Warehouse geometry, robot starts, headings and goals |
| [plans/mapf_paths.json](plans/mapf_paths.json) | Saved waypoints, drive times and release dependencies |
| [validate_paths.py](validate_paths.py) and [simulate.py](simulate.py) | Check the saved plan and run the controller offline |
| [visualizer.py](visualizer.py) | Export a route plot and timeline or display live Gazebo poses |
| [controller.py](controller.py) and [gazebo.py](gazebo.py) | Execute the schedule and read robot poses |
| [generate_warehouse.py](generate_warehouse.py), [launch/](launch/) and [worlds/](worlds/) | Generate and launch the Gazebo warehouse |

## How it chooses a plan

The default command is equivalent to the first example below. Each planning command replaces `plans/mapf_paths.json` after validation.

```bash
python3 mapf.py --routing time --shortcut greedy --candidates 8 --solver conflict
python3 mapf.py --routing time --shortcut none
python3 mapf.py --routing hybrid --shortcut greedy --candidates 12
```

| Option | Effect |
|---|---|
| `--solver conflict` | Default. Minimize makespan, then total arrival time, then total distance. |
| `--solver makespan` | Minimize makespan only. Stop once no remaining branch can finish the fleet earlier. |
| `--solver exhaustive` | Check the same three objectives as `conflict` by enumerating route combinations. Use only on small libraries. |
| `--routing distance` | Dijkstra minimizes Euclidean path length, breaking ties by drive count. |
| `--routing time` | Default. Dijkstra minimizes solo execution time using the spawn yaw, pivots and rest-to-rest drives from `planner/timing.py`. |
| `--routing hybrid` | Combine the two seed sets and remove duplicates. |
| `--candidates N` | Keep up to N diverse seeds per robot per strategy before adding bend variants. Hybrid can therefore start with up to 2N seeds per robot. |
| `--shortcut none` | Keep the seeds and alternate right-angle bends without simplifying them. |
| `--shortcut greedy` | Also try one simplification per route by repeatedly driving to the last visible waypoint in route order. Keep the originals for waiting and remove duplicates. |

### Choosing a solver

`--routing time` ranks routes for each robot travelling alone. `--solver` determines how the planner compares complete fleet schedules. Both `conflict` and `makespan` use the same conflict-driven search and guarantee the same minimum predicted makespan for a given set of candidate routes when the search completes.

Suppose two schedules are tied for the best makespan.

| Schedule | Husky 1 | Husky 2 | Husky 3 | Makespan | Total arrival time |
|---|---:|---:|---:|---:|---:|
| A | 40 s | 39 s | 38 s | 40 s | 117 s |
| B | 40 s | 30 s | 25 s | 40 s | 95 s |

- **`python3 mapf.py`** uses `conflict` and prefers B. If total arrival time also ties, the shorter total distance wins.
- **`python3 mapf.py --solver makespan`** can return either schedule. If the fleet starts its next task together, both let it start at 40 s.

The difference is how much work remains after finding A. If a branch cannot finish before 40 s, `makespan` can discard it immediately. The default solver must still check whether that branch could improve either tie-breaker. This can take substantially longer when many schedules share the same makespan.

### Route generation and scheduling

The planner caches visible edges and lengths between common waypoints for the latest map. Each robot adds its own start and goal without changing the shared graph.

Time routing stores the incoming directed edge at each vertex. A drive costs the time to pivot from the previous heading plus the time to accelerate, travel and brake. The reverse search starts at zero on all edges entering the goal, with no final orientation required. It traverses transitions backwards using their forward costs. Matching the two searches on the same incoming edge charges the turn at an intermediate vertex exactly once. The seed ranking uses solo time, so it cannot anticipate waits imposed by other robots.

Waypoint refinement runs automatically. The planner first finds a minimum-makespan schedule and traces the drives and releases that determine the last arrival. It tries moving intermediate waypoints in eight directions, halving the step from half a cell to 1/32 of a cell. It checks clearance and retimes each proposal under the existing orders. The final solver can choose among all original routes and at most one refined route per robot, with fresh crossing orders.

Optimality is limited to the generated routes and the planner’s conservative reservations. A route may be excluded by the candidate limit or the requirement to clear the entire next drive before departure. A failed search does not establish physical infeasibility.

The conflict-driven solver starts with the fastest solo route for each robot. An unresolved crossing creates branches for changing either route or keeping both and imposing a permitted order. A committed order fixes the routes of both participants. The planner propagates delays along the affected dependencies and checks the winning schedule by full topological recomputation. An order that needs no wait still becomes an executable gate.

The scheduler rechecks pairs only when one of their routes or timings changes. For an open route choice against a fixed neighbour, it bounds unavoidable waiting across every remaining candidate. For fleets of three or more, it solves each initially conflicting pair in isolation over both full route libraries. The largest of the solo minima and pair makespans bounds the fleet makespan from below. It tries a deadline 5% above this bound for up to 4,000 nodes. If it finds no feasible plan within this trial, it restarts without the deadline. The trial never relaxes optimality.

## Waypoint and drive reservations

A waiting or pivoting robot reserves its centre point. A moving robot reserves its remaining segment. For each conflict order the planner finds the earliest point after which **all** of that remaining segment is at least 1.70 m from the other robot's **entire** next drive. It computes the arrival time at this virtual checkpoint using the acceleration, cruise and braking phases of the original drive. The robot continues without an extra stop. If the endpoint is too close, completion and the separate waypoint constraints still apply. Holds, starts and parked goals stay protected.

In `plans/mapf_paths.json`, a `requires` entry `[robot, drive]` uses a zero-based robot index and one-based drive number and requires measured completion. A third value gives the required fraction of that drive. Existing two-value plans remain valid. Regenerate plans after changing geometry or motion limits and use the updated validator and controller together.

Before departure the controller checks alignment, scheduled time and all measured releases. It projects each moving robot's centre onto its current drive, remembers the greatest fraction reached and checks the 0.10 m tracking bound against the remaining segment. Excessive retreat or lateral deviation interrupts execution. This relies on bounded tracking between samples. A sampled minimum alone cannot guarantee continuous separation.

Before waypoint refinement, using time routing without shortcutting, the whole-drive baseline gave 42.548 s predicted and 43.10 s offline. Keeping those routes and using checkpoints gives 40.899 s and 41.40 s. After replanning, Husky 3 drives directly from (6.5, −1.5) to (2, −11.5). At 17% progress it releases Husky 1's eastbound drive. The planned release is at 20.083 s and offline departure occurs at 20.35 s. Offline makespan falls to 41.30 s and minimum sampled separation changes from 1.955 m to 1.820 m.

Refining the turns of Husky 1 and Husky 3 moves the planned release to 19.301 s. The offline makespan falls to 39.70 s, with a minimum sampled separation of 1.706 m. The sampled distances do not establish continuous clearance.

## Gazebo requirements

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. With the ROS 2 apt repository configured, install the simulator and Python dependencies.

```bash
sudo apt install ros-jazzy-clearpath-simulator python3-numpy python3-matplotlib python3-protobuf
source /opt/ros/jazzy/setup.bash
```

See the [Clearpath simulator installation guide](https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/install/) for setup details. Run the commands below from the repository root and source the ROS setup in each new terminal. The commands use Ubuntu's system Python, which can load the apt-installed Protobuf dependency used by the Gazebo message bindings.

## Change the warehouse

Edit `config/map_config.json`. Cell (1, 1) is centred at the origin. Columns increase along x and rows along negative y. After changing the floor or shelves, regenerate the world with `/usr/bin/python3 generate_warehouse.py`. Rerun planning and validation after any map or robot changes.

## Launch the warehouse

The [project launcher](launch/three_robots.launch.py) starts Gazebo through Clearpath's `clearpath_gz` package. Once the simulation clock is available, it spawns the robots one at a time and waits for drive odometry from each robot before spawning the next. Each robot spawns at the centre of its `start` cell in `config/map_config.json`. Set `spawn_yaw` in radians to change its starting heading. After changing a start or goal cell, rerun `mapf.py` and restart the simulation.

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

The `robot1`, `robot2`, and `robot3` directories follow the order of the robots in `config/map_config.json`. Clearpath writes the generated launch and parameter files under the local setup directory. Use `setup_root:=/path/to/clearpath_sim` for another setup directory or `headless:=true` to run without the Gazebo window. Use `generate:=true` on a fresh setup or after changing the local robot YAML files. The default reuses the generated files.

## Run in Gazebo

Start the visualizer in a second sourced terminal and wait for all three robot markers at their starts.

```bash
/usr/bin/python3 visualizer.py
```

In a third sourced terminal, run the controller with `--arm` to enable motion. Without this flag it monitors readiness only.

```bash
/usr/bin/python3 controller.py --arm
```

Ctrl+C sends zero velocities. Restart the simulation before replaying a plan.
