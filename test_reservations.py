"""Regression tests for the supplied case study and small geometric conflicts."""
import json
from pathlib import Path
import unittest

from mapf_common import load_config, load_plan, MIN_ROBOT_SEPARATION
from mapf_controller import TimedFleet
from mapf_demo import solve
from reservations import alternatives
from simulate import simulate
from validate_paths import validate


class Reservations(unittest.TestCase):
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
        fleet = TimedFleet(load_plan(load_config()))
        fleet.completed = [2, 0, 1]
        # Even after scheduled departure, the robot must await measured clearance.
        self.assertEqual(fleet._command(0, (4, -1.5, 0), 30, .05), (0, 0))
        fleet.completed[2] = 2
        self.assertGreater(fleet._command(0, (4, -1.5, 0), 30, .05)[0], 0)

    def test_missing_release_rejected(self):
        config = load_config()
        plan = load_plan(config)
        plan['routes'][0]['legs'][2]['requires'] = []
        with self.assertRaisesRegex(ValueError, 'Unprotected'):
            validate(config, plan)

    def test_replan_and_compare(self):
        config = load_config()
        baseline = json.loads(Path(__file__).with_name('baseline_paths.json').read_text())
        validate(config, baseline)
        plan = solve(config)
        self.assertEqual(json.loads(json.dumps(plan)), load_plan(config))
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
