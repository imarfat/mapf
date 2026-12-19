"""Regression tests for the supplied case study and small geometric conflicts."""
from copy import deepcopy
import json
from pathlib import Path
import unittest

from mapf_common import load_config, MIN_ROBOT_SEPARATION
from mapf_controller import TimedFleet
from mapf import solve
from reservations import alternatives
from routes import _with_shortcuts, candidate_routes
from simulate import simulate
from validate_paths import validate


class Shortcuts(unittest.TestCase):
    def test_keep_only_original_and_greedy_result(self):
        a, b, c, d = (1, 1), (2, 2), (3, 2), (4, 1)
        route = (a, b, c, d)
        options = _with_shortcuts([route], ((0, 5), (0, 5)), [])
        self.assertEqual(options, [route, (a, d)])

    def test_last_visible_waypoint_and_duplicate_shortcuts(self):
        a, b, c, d = (1, 1), (2, 3), (4, 4), (7, 1)
        routes = [(a, b, c, d), (a, (2, 4), c, d)]
        obstacle = ((3.5, 4.5), (1, 2))
        options = _with_shortcuts(routes, ((0, 8), (0, 5)), [obstacle])
        self.assertEqual(options, routes + [(a, c, d)])

    def test_stationary_and_single_drive_routes(self):
        routes = [((1, 1),), ((1, 1), (2, 2))]
        self.assertEqual(_with_shortcuts(routes, ((0, 3), (0, 3)), []), routes)

    def test_near_miss_still_requires_clearance(self):
        route = ((1, 1), (3, 4), (5, 1))
        # The direct line misses the obstacle by 0.5 m, below the 0.75 m margin.
        obstacle = ((2.75, 3.25), (1.5, 2))
        self.assertEqual(_with_shortcuts([route], ((0, 6), (0, 5)), [obstacle]), [route])

    def test_waiting_point_has_both_approaches(self):
        config = load_config()
        options = candidate_routes(config, config['robots'][0])
        direct = ((3.5, -12), (4, -1.5), (18, -1.5), (18.5, -3.5))
        self.assertIn(direct, options)
        self.assertIn((direct[0], (4, -8)) + direct[1:], options)


class Reservations(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # The CLI may have saved a different routing strategy on disk.
        cls.config = load_config()
        cls.plan = solve(cls.config)

    def test_crossing_final_drives_can_use_either_order(self):
        clauses = alternatives(0, [(-3, 0), (3, 0)], 1, [(0, -3), (0, 3)])
        self.assertEqual(clauses, ((((0, 0), (1, 0)), ((1, 0), (0, 0))),))

    def test_goal_blocks_later_traffic(self):
        clauses = alternatives(0, [(-3, 0), (0, 0)], 1, [(0, -3), (0, 3)])
        self.assertIn((((1, 0), (0, 0)),), clauses)

    def test_wait_cannot_straddle_crossing_traffic(self):
        clauses = alternatives(0, [(-3, 0), (0, 0), (3, 0)], 1, [(0, -3), (0, 3)])
        # Either leave the shared point first, or gate the inbound drive.
        self.assertIn((((0, 1), (1, 0)), ((1, 0), (0, 0))), clauses)

    def test_stationary_and_boundary(self):
        self.assertEqual(alternatives(0, [(0, 0)], 1, [(0, -2), (0, 2)]), ((),))
        self.assertEqual(alternatives(0, [(0, 0)], 1, [(1.69, 0)]), ((),))
        self.assertEqual(alternatives(0, [(0, 0)], 1, [(1.70, 0)]), ())
        self.assertEqual(alternatives(0, [(-3, 0), (0, 0)], 1, [(3, 0), (0, 0)]), ((),))

    def test_delayed_release(self):
        fleet = TimedFleet(self.plan)
        fleet.completed = [1, 0, 1]
        # Even after scheduled departure, the robot must await measured clearance.
        self.assertEqual(fleet._command(0, (4, -1.5, 0), 30, .05), (0, 0))
        fleet.completed[2] = 2
        self.assertGreater(fleet._command(0, (4, -1.5, 0), 30, .05)[0], 0)

    def test_missing_release_rejected(self):
        config = self.config
        plan = deepcopy(self.plan)
        plan['routes'][0]['legs'][1]['requires'] = []
        with self.assertRaisesRegex(ValueError, 'Unprotected'):
            validate(config, plan)

    def test_replan_and_compare(self):
        config = load_config()
        baseline = json.loads(Path(__file__).with_name('baseline_paths.json').read_text())
        validate(config, baseline)
        plan = self.plan
        first = plan['routes'][0]
        self.assertEqual(first['points'][1], (4, -1.5))
        release = first['legs'][1]['start']
        source = plan['routes'][2]['legs'][1]
        self.assertLess(source['start'], release)
        self.assertLess(release, source['end'])
        validate(config, json.loads(json.dumps(plan)))
        self.assertAlmostEqual(plan['makespan'], 41.302315, places=6)
        self.assertLess(plan['makespan'], baseline['makespan'])
        self.assertLess(max(simulate(config, plan)[0]), max(simulate(config, baseline)[0]))
        for robot in range(3):
            gains = [1.] * 3
            gains[robot] = .6
            arrivals, separation = simulate(config, plan, gains=gains)
            self.assertGreaterEqual(separation, MIN_ROBOT_SEPARATION)
            self.assertTrue(all(arrivals))


if __name__ == '__main__':
    unittest.main()
