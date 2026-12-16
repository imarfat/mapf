"""Recheck geometry, kinematics and executable dependencies before driving."""
import math
from graphlib import TopologicalSorter, CycleError
from itertools import combinations, pairwise

from mapf_common import Grid, load_config, load_plan, spawn_pose
from routes import valid_segment
from reservations import alternatives
from timing import motion_times


def validate(config, plan):
    routes = plan['routes']
    robots = config['robots']
    if not routes or len(routes) != len(robots) or plan['config'] != config:
        raise ValueError("Map or fleet changed. Run mapf_demo.py again.")
    grid = Grid(**config['grid'])
    parents = {}
    for i, (robot, route) in enumerate(zip(robots, routes)):
        points, legs = route['points'], route['legs']
        if len(points) != len(legs) + 1 or tuple(points[0]) != grid.to_world(*robot['start']) or (
            tuple(points[-1]) != grid.to_world(*robot['goal'])
        ):
            raise ValueError(f"Incorrect route endpoints or leg count for {robot['name']}")
        geometry = list(pairwise(points)) or [(points[0], points[0])]
        if not all(valid_segment(config, a, b) for a, b in geometry):
            raise ValueError(f"Insufficient obstacle clearance for {robot['name']}")
        arrival = 0.0
        durations = motion_times(points, spawn_pose(grid, robot)[2])
        for k, (leg, (turn, drive)) in enumerate(zip(legs, durations)):
            parents[i, k] = {(i, k - 1)} if k else set()
            start, end = leg['start'], leg['end']
            if not all(map(math.isfinite, (start, end, leg['turn']))) or drive <= 0:
                raise ValueError("Invalid motion duration")
            if start < arrival + turn - 1e-8 or abs(turn - leg['turn']) > 1e-8 or abs(end - start - drive) > 1e-8:
                raise ValueError("Inconsistent pivot or drive timing")
            for other, count in leg['requires']:
                if not 0 <= other < len(routes) or not 1 <= count <= len(routes[other]['legs']):
                    raise ValueError("Invalid release dependency")
                parents[i, k].add((other, count - 1))
                if routes[other]['legs'][count - 1]['end'] > start + 1e-8:
                    raise ValueError("Premature drive release")
            arrival = end
        if route['arrival'] != arrival:
            raise ValueError("Incorrect arrival time")
    if plan['makespan'] != max(route['arrival'] for route in routes):
        raise ValueError("Incorrect makespan")

    # Earlier plans may enforce a stronger gate on a preceding drive.
    # Accept implied orders, but never rely on predicted times alone.
    ancestors = {}
    try:
        for node in TopologicalSorter(parents).static_order():
            ancestors[node] = parents[node].copy()
            for parent in parents[node]:
                ancestors[node].update(ancestors[parent])
    except CycleError as exc:
        raise ValueError("Cyclic release dependencies") from exc

    for i, j in combinations(range(len(routes)), 2):
        for clause in alternatives(i, routes[i]['points'], j, routes[j]['points']):
            if not any(source in ancestors[target] for source, target in clause):
                raise ValueError(f"Unprotected reservation for robots {i+1}, {j+1}: {clause}")


if __name__ == '__main__':
    plan = load_plan(load_config())
    print(f"Validated geometry, motion times and release gates. Makespan {plan['makespan']:.2f} s.")
