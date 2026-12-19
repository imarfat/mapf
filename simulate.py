"""Exercise the actual feedback controller offline with a simple drive lag model."""
import argparse
import math
from itertools import combinations

from planner.common import Grid, load_config, load_plan, spawn_pose
from controller import PERIOD, TimedFleet


def simulate(config, plan, lag=0.12, gains=None):
    grid = Grid(**config["grid"])
    poses = [spawn_pose(grid, robot) for robot in config["robots"]]
    if gains is None:
        gains = [1.0] * len(poses)
    fleet = TimedFleet(plan)
    motors = [(0.0, 0.0)] * len(poses)
    response = 1 - math.exp(-PERIOD / lag) if lag else 1.0
    clearance = math.inf
    for tick in range(math.ceil((3 * plan["makespan"] + 30) / PERIOD)):
        commands = fleet.commands(tick * PERIOD, poses)
        for a, b in combinations(poses, 2):
            clearance = min(clearance, math.dist(a[:2], b[:2]))
        if all(arrival is not None for arrival in fleet.arrivals):
            return fleet.arrivals, clearance
        for i, (speed, yaw_rate) in enumerate(commands):
            x, y, yaw = poses[i]
            v, w = motors[i]
            v += response * (gains[i] * speed - v)
            w += response * (yaw_rate - w)
            motors[i] = v, w
            midpoint = yaw + w * PERIOD / 2
            poses[i] = (x + v * PERIOD * math.cos(midpoint),
                        y + v * PERIOD * math.sin(midpoint), yaw + w * PERIOD)
    raise RuntimeError(f"Execution timed out after completing {fleet.completed} legs.")


if __name__ == "__main__":
    argparse.ArgumentParser(description=__doc__).parse_args()
    config = load_config()
    plan = load_plan(config)
    arrivals, separation = simulate(config, plan)
    for robot, arrival in zip(config["robots"], arrivals):
        print(f"{robot['name']}  {arrival:.2f} s")
    print(f"Offline makespan {max(arrivals):.2f} s, minimum sampled separation {separation:.3f} m")
