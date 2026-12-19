"""Generate a small portfolio of any-angle routes for the time scheduler."""

import heapq
import math
from functools import lru_cache
from itertools import combinations, pairwise, product

from planner.common import Grid, point_segment_distance, segment_distance, spawn_pose
from planner.timing import ACCEL, SPEED, YAW_ACCEL, YAW_RATE, duration, motion_times

ROUTING = ("distance", "time", "hybrid")
DEFAULT_ROUTING = "time"
SHORTCUTS = ("none", "greedy")


CLEARANCE = 0.75  # 0.65 m enclosing radius plus 0.10 m tracking allowance
STAGING_SPACING = 2.0  # m
EPSILON = 1e-9


def _bounds(start, end, padding):
    return tuple((min(a, b) - padding, max(a, b) + padding) for a, b in zip(start, end))


def _warehouse(config, grid):
    half = grid.cell_size / 2
    floor = _bounds(grid.to_world(1, 1), grid.to_world(grid.rows, grid.cols), half)
    shelves = [
        _bounds(grid.to_world(r1, c1), grid.to_world(r2, c2), half)
        for r1, r2, c1, c2 in (shelf["cells"] for shelf in config["shelves"])
    ]
    return floor, shelves


def _segment_box_distance(start, end, box):
    if any(all(low <= value <= high for value, (low, high) in zip(p, box)) for p in (start, end)):
        return 0.0
    (left, right), (bottom, top) = box
    corners = ((left, bottom), (right, bottom), (right, top), (left, top))
    return min(segment_distance(start, end, a, b) for a, b in pairwise(corners + corners[:1]))


def _visible(start, end, floor, shelves):
    if any(len(p) != 2 or not all(map(math.isfinite, p)) for p in (start, end)):
        return False
    route_box = _bounds(start, end, 0)
    for (low, high), (floor_low, floor_high) in zip(route_box, floor):
        if low < floor_low + CLEARANCE - EPSILON or high > floor_high - CLEARANCE + EPSILON:
            return False
    for shelf in shelves:
        # A bounding-box gap rules out most shelves before the exact edge test.
        if any(max(a - d, c - b) >= CLEARANCE - EPSILON for (a, b), (c, d) in zip(route_box, shelf)):
            continue
        if _segment_box_distance(start, end, shelf) < CLEARANCE - EPSILON:
            return False
    return True


def valid_segment(config, a, b):
    """Check the swept disk along a complete segment, including stationary holds."""
    return _visible(a, b, *_warehouse(config, Grid(**config["grid"])))


def _vertices(grid, floor, shelves):
    # Square offsets supply useful tangent points. Visibility itself uses the
    # Euclidean margin, so lines can also pass diagonally around shelf corners.
    for shelf in shelves:
        for x, y in product(*[(lo - CLEARANCE, hi + CLEARANCE) for lo, hi in shelf]):
            yield x, y
            for offset in (-STAGING_SPACING, STAGING_SPACING):
                yield x + offset, y
                yield x, y + offset

    # Staging points give robots somewhere to yield away from a junction.
    stride = max(1, round(STAGING_SPACING / grid.cell_size))
    for row in range(1, grid.rows + 1, stride):
        for col in range(1, grid.cols + 1, stride):
            yield grid.to_world(row, col)
    yield from product(*[(lo + CLEARANCE, hi - CLEARANCE) for lo, hi in floor])


@lru_cache(maxsize=1)
def _static_graph(grid, floor, shelves):
    """Reuse the latest map's visible edges and lengths across robots."""
    graph = {}
    for point in sorted(set(_vertices(grid, floor, shelves))):
        if _visible(point, point, floor, shelves):
            graph[point] = {}
    for a, b in combinations(graph, 2):
        if _visible(a, b, floor, shelves):
            graph[a][b] = graph[b][a] = math.dist(a, b)

    return graph


def _route_graph(grid, floor, shelves, start, goal):
    base = _static_graph(grid, floor, shelves)
    if start in base and goal in base:
        return base

    # Copy only adjacency lists that gain a neighbour. Endpoints added for
    # one robot must never become extra waypoints for another.
    graph = base.copy()
    for point in (start, goal):
        if point in base:
            continue
        neighbours = {}
        for other, adjacent in graph.items():
            if _visible(point, other, floor, shelves):
                length = neighbours[other] = math.dist(point, other)
                if adjacent is base.get(other):
                    graph[other] = adjacent.copy()
                graph[other][point] = length
        graph[point] = neighbours
    return graph


def _tree(graph, source):
    """Shortest-distance tree with fewer legs preferred on equal lengths."""
    costs = {source: (0.0, 0)}
    parents = {source: None}
    queue = [(0.0, 0, source)]
    while queue:
        distance, legs, node = heapq.heappop(queue)
        if costs[node] != (distance, legs):
            continue
        for other, length in graph[node].items():
            candidate = (distance + length, legs + 1)
            if other not in costs or candidate < costs[other]:
                costs[other] = candidate
                parents[other] = node
                heapq.heappush(queue, (*candidate, other))
    return parents


def _to_root(parents, node):
    points = []
    while node is not None:
        points.append(node)
        node = parents[node]
    return tuple(points)


def _route_difference(first, second):
    """Largest waypoint displacement from the other polyline, in metres."""
    def deviation(route, reference):
        return max(
            (min(point_segment_distance(p, a, b) for a, b in pairwise(reference))
             for p in route[1:-1]),
            default=0.0,
        )
    return max(deviation(first, second), deviation(second, first))


def _distance_routes(graph, start, goal):
    from_start = _tree(graph, start)
    if goal not in from_start:
        return
    from_goal = _tree(graph, goal)
    yield _to_root(from_start, goal)[::-1]
    for via in from_start:
        yield _to_root(from_start, via)[::-1] + _to_root(from_goal, via)[1:]


def _turn(before, after):
    return duration(abs(math.remainder(after - before, math.tau)), YAW_RATE, YAW_ACCEL)


def _edge_tree(graph, edges, initial, reverse=False):
    """Dijkstra on directed drives. Reverse labels exclude the current drive."""
    costs = dict(initial)
    links = {edge: None for edge in costs}
    queue = [(cost, edge) for edge, cost in costs.items()]
    heapq.heapify(queue)
    while queue:
        cost, edge = heapq.heappop(queue)
        if costs[edge] != cost:
            continue
        a, b = edge
        heading, drive = edges[edge]
        for vertex in graph[a if reverse else b]:
            if reverse:
                # The forward transition (v,a) -> (a,b) pays for driving a->b.
                other = (vertex, a)
                turn = _turn(edges[other][0], heading)
                travel = drive
            else:
                other = (b, vertex)
                outgoing, travel = edges[other]
                turn = _turn(heading, outgoing)
            candidate = cost + turn + travel
            if candidate < costs.get(other, math.inf):
                costs[other] = candidate
                links[other] = edge
                heapq.heappush(queue, (candidate, other))
    return costs, links


def _time_routes(graph, start, goal, yaw):
    """Yield the fastest solo path first, then one minimum-time walk per via."""
    edges = {
        (a, b): (math.atan2(b[1] - a[1], b[0] - a[0]), duration(length, SPEED, ACCEL))
        for a in graph for b, length in graph[a].items()
    }
    initial = {}
    for b in graph[start]:
        heading, drive = edges[start, b]
        initial[start, b] = _turn(yaw, heading) + drive
    forward, previous = _edge_tree(graph, edges, initial)
    final = {(a, goal): 0.0 for a in graph[goal]}
    if not any(edge in forward for edge in final):
        return
    backward, following = _edge_tree(graph, edges, final, reverse=True)

    # Match the incoming edge, so the suffix includes exactly the pivot at via.
    best = {}
    for edge, elapsed in forward.items():
        via = edge[1]
        if via != start and edge in backward:
            choice = (elapsed + backward[edge], edge)
            if via not in best or choice < best[via]:
                best[via] = choice
    for via in [goal] + [v for v in best if v != goal]:
        _, edge = best[via]
        prefix = _to_root(previous, edge)[::-1]
        suffix = _to_root(following, edge)[1:]
        yield (start,) + tuple(b for a, b in prefix + suffix)


def _select_seeds(paths, cost, limit, cell_size):
    # Always retain the optimal solo path, even if it has a sharp turn.
    first = next(paths, None)
    if first is None:
        return []
    candidates = {first}
    for route in paths:
        # Exclude loops and acute reversals caused by a forced detour via a
        # staging point. They add pivots with little useful forward progress.
        if len(set(route)) == len(route) and all(
            math.dist(a, c) >= max(math.dist(a, b), math.dist(b, c)) - EPSILON
            for a, b, c in zip(route, route[1:], route[2:])
        ):
            candidates.add(route)

    # Keep one representative of each distinct route before filling spare
    # slots with similar variants. The scheduler evaluates their actual times.
    ordered = sorted(candidates, key=lambda route: (cost(route), len(route), route))
    chosen = []
    for separation in (STAGING_SPACING, cell_size, 0.0):
        for route in ordered:
            if route in chosen:
                continue
            if all(_route_difference(route, previous) >= separation for previous in chosen):
                chosen.append(route)
                if len(chosen) == limit:
                    return chosen
    return chosen


def _seed_routes(config, robot, limit=8, routing=DEFAULT_ROUTING):
    """Offer short alternatives via different aisles or waiting positions."""
    if routing not in ROUTING:
        raise ValueError(f"Unknown routing strategy: {routing}")
    grid = Grid(**config["grid"])
    floor, shelves = _warehouse(config, grid)
    start, goal = grid.to_world(*robot["start"]), grid.to_world(*robot["goal"])
    if limit <= 0 or not all(_visible(p, p, floor, shelves) for p in (start, goal)):
        return []
    if start == goal:
        return [(start,)]

    graph = _route_graph(grid, floor, tuple(shelves), start, goal)

    seeds = []
    if routing in ("distance", "hybrid"):
        def length(route):
            return sum(math.dist(a, b) for a, b in pairwise(route))

        seeds.extend(_select_seeds(_distance_routes(graph, start, goal), length, limit, grid.cell_size))
    if routing in ("time", "hybrid"):
        yaw = spawn_pose(grid, robot)[2]

        def solo(route):
            return sum(turn + drive for turn, drive in motion_times(route, yaw))

        seeds.extend(_select_seeds(_time_routes(graph, start, goal, yaw), solo, limit, grid.cell_size))
    return list(dict.fromkeys(seeds))


def _greedy_shortcut(route, floor, shelves):
    """Advance to the last visible waypoint in route order at each step."""
    points = [route[0]]
    i = 0
    while i < len(route) - 1:
        j = len(route) - 1
        # The original edge to i + 1 already passed the clearance test.
        while j > i + 1 and not _visible(route[i], route[j], floor, shelves):
            j -= 1
        points.append(route[j])
        i = j
    return tuple(points)


def _with_shortcuts(routes, floor, shelves):
    """Keep the original waiting positions and at most one variant per route."""
    options = dict.fromkeys(routes)
    for route in routes:
        options[_greedy_shortcut(route, floor, shelves)] = None
    return list(options)


def candidate_routes(config, robot, limit=8, routing=DEFAULT_ROUTING, shortcut="greedy"):
    """Try axis-aligned waiting positions, then shortcut seeds and bend variants."""
    if shortcut not in SHORTCUTS:
        raise ValueError(f"Unknown shortcut strategy: {shortcut}")
    seeds = _seed_routes(config, robot, limit, routing)
    routes = dict.fromkeys(seeds)
    floor, shelves = _warehouse(config, Grid(**config["grid"]))
    for route in seeds:
        for i, (a, c) in enumerate(zip(route, route[2:])):
            for bend in ((a[0], c[1]), (c[0], a[1])):
                if bend in route:
                    continue
                if _visible(a, bend, floor, shelves) and _visible(bend, c, floor, shelves):
                    routes[route[:i + 1] + (bend,) + route[i + 2:]] = None
    if shortcut == "none":
        return list(routes)
    return _with_shortcuts(routes, floor, shelves)
