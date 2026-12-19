"""Recheck geometry, kinematics and executable dependencies before driving."""
import math
from graphlib import TopologicalSorter, CycleError
from itertools import combinations, pairwise

from mapf_common import Grid, load_config, load_plan, segment_distance, spawn_pose
from routes import valid_segment
from reservations import alternatives, interpolate
from timing import CLEARANCE, drive_elapsed, motion_times


def validate(config, plan):
    routes = plan['routes']
    robots = config['robots']
    if not routes or len(routes) != len(robots) or plan['config'] != config:
        raise ValueError("Map or fleet changed. Run mapf.py again.")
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
            parents[i, k] = {(i, k - 1): 1.0} if k else {}
            start, end = leg['start'], leg['end']
            if not all(map(math.isfinite, (start, end, leg['turn']))) or drive <= 0:
                raise ValueError("Invalid motion duration")
            if start < arrival + turn - 1e-8 or abs(turn - leg['turn']) > 1e-8 or abs(end - start - drive) > 1e-8:
                raise ValueError("Inconsistent pivot or drive timing")
            for gate in leg['requires']:
                if not isinstance(gate, (list, tuple)) or len(gate) not in (2, 3):
                    raise ValueError("Invalid release dependency")
                other, count = gate[:2]
                if (type(other) is not int or type(count) is not int or other == i
                        or not 0 <= other < len(routes) or not 1 <= count <= len(routes[other]['legs'])):
                    raise ValueError("Invalid release dependency")
                source = routes[other]['legs'][count - 1]
                fraction = 1.0
                release = source['end']
                if len(gate) == 3:
                    fraction = gate[2]
                    if type(fraction) not in (int, float) or not 0 < fraction < 1:
                        raise ValueError("Invalid checkpoint fraction")
                    a, b = routes[other]['points'][count - 1:count + 1]
                    c, d = points[k:k + 2]
                    if segment_distance(interpolate(a, b, fraction), b, c, d) < CLEARANCE:
                        raise ValueError("Unsafe checkpoint suffix")
                    release = source['start'] + drive_elapsed(math.dist(a, b), fraction)
                if release > start + 1e-8:
                    raise ValueError("Premature drive release")
                key = (other, count - 1)
                parents[i, k][key] = max(fraction, parents[i, k].get(key, 0))
            arrival = end
        if route['arrival'] != arrival:
            raise ValueError("Incorrect arrival time")
    if plan['makespan'] != max(route['arrival'] for route in routes):
        raise ValueError("Incorrect makespan")

    # A transitive dependency on a checkpoint implies only that fraction,
    # never completion. Test it against each actual target segment below.
    ancestors = {}
    try:
        for node in TopologicalSorter(parents).static_order():
            ancestors[node] = parents[node].copy()
            for parent in parents[node]:
                for source, fraction in ancestors[parent].items():
                    ancestors[node][source] = max(fraction, ancestors[node].get(source, 0))
    except CycleError as exc:
        raise ValueError("Cyclic release dependencies") from exc

    def protected(source, target):
        fraction = ancestors[target].get(source)
        if fraction is None or fraction == 1:
            return fraction == 1
        i, k = source
        j, m = target
        a, b = routes[i]['points'][k:k + 2]
        c, d = routes[j]['points'][m:m + 2]
        return segment_distance(interpolate(a, b, fraction), b, c, d) >= CLEARANCE

    for i, j in combinations(range(len(routes)), 2):
        for clause in alternatives(i, routes[i]['points'], j, routes[j]['points']):
            if not any(protected(source, target) for source, target in clause):
                raise ValueError(f"Unprotected reservation for robots {i+1}, {j+1}: {clause}")


if __name__ == '__main__':
    plan = load_plan(load_config())
    print(f"Validated geometry, motion times and release gates. Makespan {plan['makespan']:.2f} s.")
