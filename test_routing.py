"""Directed-edge routing and route library regression tests."""
import math
import unittest
from itertools import pairwise

from mapf_common import load_config
from routes import ROUTING, _seed_routes, _time_routes, candidate_routes, valid_segment
from timing import motion_times


def graph_of(*paths):
    graph = {}
    for path in paths:
        for a, b in pairwise(path):
            graph.setdefault(a, {})[b] = math.dist(a, b)
            graph.setdefault(b, {})[a] = math.dist(a, b)
    return graph


def elapsed(path, yaw=0.0):
    return sum(turn + drive for turn, drive in motion_times(path, yaw))


class TimeSearch(unittest.TestCase):
    def test_initial_orientation_and_angle_wrap(self):
        start, goal = (0, 0), (-4, 0)
        upper = (start, (-2, 1), goal)
        lower = (start, (-2, -1), goal)
        graph = graph_of(upper, lower)
        for yaw, expected in [(math.pi - .2, upper), (math.pi + .2, lower)]:
            self.assertEqual(next(_time_routes(graph, start, goal, yaw)), expected)

    def test_slower_prefix_wins_after_merge(self):
        start, merge, goal = (0, 0), (4, 0), (6, 1)
        upper = (start, (2, 1), merge, goal)
        lower = (start, (2, -1), merge, goal)
        yaw = .1
        self.assertLess(elapsed(upper[:-1], yaw), elapsed(lower[:-1], yaw))
        self.assertGreater(elapsed(upper, yaw), elapsed(lower, yaw))
        self.assertEqual(next(_time_routes(graph_of(upper, lower), start, goal, yaw)), lower)

    def test_suffix_depends_on_heading_after_forced_detour(self):
        start, merge, goal = (0, 0), (4, 0), (8, 0)
        upper, lower = (6, 1), (6, -1)
        for sign in (-1, 1):
            via = (2, sign)
            graph = graph_of((start, merge, upper, goal), (merge, lower, goal),
                             (start, via, merge))
            paths = [path for path in _time_routes(graph, start, goal, 0) if via in path]
            expected = min(((start, via, merge, b, goal) for b in (upper, lower)), key=elapsed)
            self.assertEqual(paths, [expected])

    def test_braking_makes_longer_route_faster(self):
        straight = ((0, 0), (1, 0), (2, 0), (3, 0), (4, 0))
        detour = ((0, 0), (2, .25), (4, 0))
        self.assertLess(elapsed(detour), elapsed(straight))
        paths = _time_routes(graph_of(straight, detour), (0, 0), (4, 0), 0)
        self.assertEqual(next(paths), detour)


class Libraries(unittest.TestCase):
    def test_independent_seed_budgets(self):
        config = load_config()
        robot = config['robots'][0]
        distance, timed, hybrid = [set(_seed_routes(config, robot, 8, mode)) for mode in ROUTING]
        self.assertEqual((len(distance), len(timed)), (8, 8))
        self.assertGreater(len(hybrid), 8)
        self.assertEqual(hybrid, distance | timed)

    def test_originals_clearance_and_union(self):
        config = load_config()
        robot = config['robots'][0]
        results = {}
        for mode in ROUTING:
            original = candidate_routes(config, robot, 8, mode, 'none')
            greedy = candidate_routes(config, robot, 8, mode, 'greedy')
            self.assertEqual(greedy[:len(original)], original)
            self.assertEqual(len(set(greedy)), len(greedy))
            self.assertLessEqual(len(greedy), 2 * len(original))
            self.assertTrue(all(valid_segment(config, a, b)
                                for path in greedy for a, b in pairwise(path)))
            results[mode] = set(greedy)
        self.assertEqual(results['hybrid'], results['distance'] | results['time'])
        self.assertEqual(set(candidate_routes(config, robot)), results['distance'])

    def test_stationary_and_disconnected(self):
        config = load_config()
        robot = config['robots'][0]
        for mode in ROUTING:
            self.assertEqual(candidate_routes(config, dict(robot, goal=robot['start']), 1, mode),
                             [((3.5, -12.0),)])
        graph = graph_of(((0, 0), (1, 0)), ((3, 0), (4, 0)))
        self.assertEqual(list(_time_routes(graph, (0, 0), (4, 0), 0)), [])
