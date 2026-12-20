"""Refine intermediate waypoints along the dependencies of the last arrival."""
from dataclasses import replace
from functools import lru_cache
from itertools import product
import math

from planner.common import Grid, spawn_pose
from planner.reservations import alternatives, release_fraction
from planner.routes import _visible, _warehouse
from planner.timing import POSITION_TOLERANCE, drive_elapsed, motion_times


# Two passes let adjacent bends respond to one another at the same scale.
LEVELS = 5
PASSES = 2


def critical_points(routes, legs):
    """Trace tight timing constraints backwards, including fractional releases."""
    last = max((moves[-1]['end'] for moves in legs if moves), default=0.)
    pending = [(i, len(moves)-1) for i, moves in enumerate(legs)
               if moves and moves[-1]['end'] == last]
    seen = set()
    points = {}
    while pending:
        i, k = pending.pop()
        if (i, k) in seen:
            continue
        seen.add((i, k))
        leg = legs[i][k]
        # The drive endpoints and the approach heading affect its timing.
        for p in (k+1, k, k-1):
            if 0 < p < len(legs[i]):
                points[i, p] = None
        if k and legs[i][k-1]['end'] + leg['turn'] == leg['start']:
            pending.append((i, k-1))
        for j, count, *fraction in leg['requires']:
            src = legs[j][count-1]
            release = src['end']
            if fraction:
                a, b = routes[j].points[count-1:count+1]
                release = src['start'] + drive_elapsed(math.dist(a, b), fraction[0])
            if release == leg['start']:
                pending.append((j, count-1))
    return reversed(points)


def refine(config, selected, legs, earliest):
    """Screen coordinate moves under existing orders. Return one route per robot."""
    grid = Grid(**config['grid'])
    floor, shelves = _warehouse(config, grid)
    yaws = [spawn_pose(grid, robot)[2] for robot in config['robots']]
    routes = list(selected)
    edges = {((gate[0], gate[1]-1), (i, k))
             for i, moves in enumerate(legs) for k, leg in enumerate(moves)
             for gate in leg['requires']}
    checkpoint = lru_cache(maxsize=4096)(release_fraction)

    def cost(moves):
        arrivals = [row[-1]['end'] if row else 0. for row in moves]
        return max(arrivals), sum(arrivals), sum(r.length for r in routes)

    # Retiming cannot introduce cycles: the edges stay fixed until the
    # final search. Old dependencies may conservatively outlive a crossing.
    best = cost(legs)
    for level, _ in product(range(LEVELS), range(PASSES)):
        step = grid.cell_size / (2 ** (level+1))
        for i, p in critical_points(routes, legs):
            original = winner = routes[i]
            path = original.points
            x, y = path[p]
            for dx, dy in product((0., step, -step), repeat=2):
                if dx == dy == 0:
                    continue
                point = (x+dx, y+dy)
                if point in path or any(
                    math.dist(point, end) <= POSITION_TOLERANCE or
                    not _visible(point, end, floor, shelves)
                    for end in (path[p-1], path[p+1])
                ):
                    continue
                candidate = path[:p] + (point,) + path[p+1:]
                # The old gates must still protect every crossing. A later
                # full search is free to remove or reverse any of them.
                if any(edges.isdisjoint(clause)
                       for j, other in enumerate(routes) if j != i
                       for clause in alternatives(i, candidate, j, other.points)):
                    continue
                routes[i] = replace(original, points=candidate,
                                    times=tuple(motion_times(candidate, yaws[i])))
                trial = earliest(routes, edges, checkpoint)
                value = cost(trial)
                if value < best:
                    best, winner, legs = value, routes[i], trial
            routes[i] = winner
    return routes
