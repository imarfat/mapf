"""Minimize the last arrival over candidate routes and conflict orderings."""
import argparse
import sys
import json
import math
from dataclasses import dataclass
from functools import lru_cache
from graphlib import CycleError, TopologicalSorter
from itertools import combinations, pairwise, product
from tempfile import NamedTemporaryFile
from pathlib import Path

from planner.conflict_search import search
from planner.common import Grid, PATHS_FILE, load_config, spawn_pose
from planner.routes import DEFAULT_ROUTING, ROUTING, SHORTCUTS, candidate_routes
from planner.refinement import refine
from planner.reservations import alternatives, release_fraction
from planner.timing import drive_elapsed, motion_times
from planner.validation import validate


NO_SCHEDULE = "No compatible schedule in this route library. Try a larger --candidates value."


@dataclass
class Route:
    points: tuple
    times: tuple

    @property
    def solo(self):
        time = 0.0
        for turn, drive in self.times:
            time = time + turn + drive
        return time

    @property
    def length(self):
        return sum(math.dist(a, b) for a, b in pairwise(self.points))


def score(arrivals, routes):
    return max(arrivals), sum(arrivals), sum(route.length for route in routes)


def earliest(routes, edges, checkpoint=release_fraction):
    graph = TopologicalSorter()
    gates = {}
    for i, route in enumerate(routes):
        for k in range(len(route.times)):
            graph.add((i, k))
            if k:
                graph.add((i, k), (i, k - 1))
    for source, target in sorted(edges):
        graph.add(target, source)
        gates.setdefault(target, []).append(source)

    legs = [[None] * len(route.times) for route in routes]
    try:
        for i, k in graph.static_order():
            turn, drive = routes[i].times[k]
            start = (legs[i][k - 1]['end'] if k else 0.0) + turn
            requires = []
            for other, step in gates.get((i, k), ()):
                source = legs[other][step]
                gate = [other, step + 1]
                release = source['end']
                a, b = routes[other].points[step:step + 2]
                c, d = routes[i].points[k:k + 2]
                fraction = checkpoint(a, b, c, d)
                if fraction < 1:
                    gate.append(fraction)
                    release = source['start'] + drive_elapsed(math.dist(a, b), fraction)
                start = max(start, release)
                requires.append(gate)
            legs[i][k] = dict(start=start, end=start + drive, turn=turn, requires=requires)
    except CycleError:
        return None
    return legs


def solve(config, limit=8, routing=DEFAULT_ROUTING, shortcut="greedy", solver="conflict"):
    libraries = route_libraries(config, limit, routing, shortcut)
    # All solver modes refine the same initial schedule, so they compare
    # the same final libraries. Only the last search needs tie-breaking.
    initial = search(libraries, earliest, makespan_only=True)
    if initial is None:
        raise ValueError(NO_SCHEDULE)
    expanded = False
    for lib, route in zip(libraries, refine(config, *initial, earliest)):
        if route not in lib:
            lib.append(route)
            expanded = True
    if not expanded and solver == "makespan":
        return _validated_plan(config, *initial)
    return schedule(config, libraries, solver)


def route_libraries(config, limit, routing, shortcut):
    grid = Grid(**config['grid'])
    libraries = []
    for robot in config['robots']:
        yaw = spawn_pose(grid, robot)[2]
        options = [Route(points, tuple(motion_times(points, yaw)))
                   for points in candidate_routes(config, robot, limit, routing, shortcut)]
        if not options:
            raise ValueError(f"No route found for {robot['name']}. Check endpoints and obstacle clearance.")
        libraries.append(options)
    if not libraries:
        raise ValueError("Configure at least one robot.")

    return libraries


def schedule(config, libraries, solver="conflict"):
    if solver == "exhaustive":
        return exhaustive_schedule(config, libraries)
    if solver not in ("conflict", "makespan"):
        raise ValueError(f"Unknown solver: {solver}")
    result = search(libraries, earliest, makespan_only=solver == "makespan")
    if result is None:
        raise ValueError(NO_SCHEDULE)
    return _validated_plan(config, *result)


def _validated_plan(config, routes, legs):
    arrivals = [moves[-1]['end'] if moves else 0.0 for moves in legs]
    plan = dict(config=config, makespan=max(arrivals), routes=[
        dict(points=route.points, legs=moves, arrival=arrival)
        for route, moves, arrival in zip(routes, legs, arrivals)
    ])
    validate(config, plan)
    return plan


def exhaustive_schedule(config, libraries):
    checkpoint = lru_cache(maxsize=4096)(release_fraction)

    def lower_bound(routes):
        return score([r.solo for r in routes], routes)

    pair_orders = lru_cache(maxsize=4096)(alternatives)
    best = None
    best_score = (math.inf,) * 3
    for routes in sorted(product(*libraries), key=lower_bound):
        if lower_bound(routes) > best_score:
            break
        choices = [
            clause
            for i, j in combinations(range(len(routes)), 2)
            for clause in pair_orders(i, routes[i].points, j, routes[j].points)
        ]
        if () in choices:
            continue
        mandatory = frozenset(pair[0] for pair in choices if len(pair) == 1)
        stack = [mandatory]
        seen = set()
        while stack:
            edges = stack.pop()
            if edges in seen:
                continue
            seen.add(edges)
            legs = earliest(routes, edges, checkpoint)
            if legs is None:
                continue
            arrivals = [moves[-1]['end'] if moves else 0.0 for moves in legs]
            value = score(arrivals, routes)
            if value >= best_score:
                continue
            unresolved = next((pair for pair in choices if edges.isdisjoint(pair)), None)
            if unresolved:
                stack.extend(edges | {edge} for edge in unresolved)
                continue
            best_score = value
            best = dict(config=config, makespan=value[0], routes=[
                dict(points=route.points, legs=moves, arrival=arrival)
                for route, moves, arrival in zip(routes, legs, arrivals)
            ])
    if best is None:
        raise ValueError(NO_SCHEDULE)
    validate(config, best)
    return best


def main():
    parser = argparse.ArgumentParser(
        add_help=False,
        description="Plan routes from config/map_config.json and replace plans/mapf_paths.json.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Offline tools
  python3 validate_paths.py                    Check the saved plan
  python3 simulate.py                          Simulate the saved plan
  python3 visualizer.py --save plan.png        Export a figure

Gazebo tools
  python3 generate_warehouse.py                Rebuild the world after map edits
  ros2 launch launch/three_robots.launch.py    Start Gazebo
  python3 visualizer.py                        View live poses
  python3 controller.py                        Monitor without moving
  python3 controller.py --arm                  Execute the saved plan in Gazebo

Use --help on any of these Python commands for details.""")
    parser.add_argument('-h', '--help', action='help', help=argparse.SUPPRESS)
    routes = parser.add_argument_group('Route choices')
    routes.add_argument('--routing', choices=ROUTING, default=DEFAULT_ROUTING,
                        help='Rank routes by distance, solo travel time (default), or both (hybrid).')
    routes.add_argument('--shortcut', choices=SHORTCUTS, default='greedy',
                        help='Add shortcut routes (greedy, default) or keep only the original variants (none).')
    advanced = parser.add_argument_group('Advanced planning')
    advanced.add_argument('--candidates', type=int, default=8, metavar='N',
                          help='Seed routes per robot per strategy (default 8). Larger libraries can slow planning.')
    advanced.add_argument('--solver', choices=('conflict', 'makespan', 'exhaustive'), default='conflict',
                          help='Use conflict search (default), skip tie-breaks (makespan), or enumerate route combinations (exhaustive).')
    if sys.argv[1:] == ['help']:
        parser.print_help()
        return
    args = parser.parse_args()
    if args.candidates < 1:
        parser.error('--candidates must be positive')
    plan = solve(load_config(), args.candidates, args.routing, args.shortcut, args.solver)
    with NamedTemporaryFile('w', dir=PATHS_FILE.parent, delete=False) as output:
        json.dump(plan, output, indent=2, allow_nan=False)
        output.write('\n')
    Path(output.name).replace(PATHS_FILE)
    for robot, route in zip(plan['config']['robots'], plan['routes']):
        print(f"{robot['name']}  {route['arrival']:.2f} s  {len(route['legs'])} drives")
    print(f"Predicted makespan {plan['makespan']:.2f} s")


if __name__ == '__main__':
    main()
