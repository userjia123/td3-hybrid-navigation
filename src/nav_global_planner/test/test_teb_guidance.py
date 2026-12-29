"""Offline tests. Execute with python3, no ROS master or simulator required."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from teb_guidance import Route, Supervisor


def arc(y):
    a = np.linspace(1.70, 4.57, 20)
    return np.column_stack((.18*np.cos(a), y+.18*np.sin(a)))


class GuidanceTest(unittest.TestCase):
    def setUp(self):
        self.plan = np.column_stack((np.linspace(-2.5, 3.6, 241), np.zeros(241)))
        self.rule = Supervisor(Route(self.plan))

    def feed(self, t, points, pose=(-1.28, 0., 0.)):
        self.rule.update(t, pose, points, self.plan)
        return self.rule.state

    def test_both_crossing_directions_and_slow_motion(self):
        for sign, speed in [(1, .14), (-1, .14), (1, .08)]:
            self.setUp()
            states = [self.feed(i/10, arc(sign*(-.90+speed*i/10)))
                      for i in range(int(18/speed))]
            self.assertIn('YIELD', states)
            self.assertNotIn('BYPASS', states)
            self.assertEqual(states[-1], 'FOLLOW')
            self.assertIsNone(self.rule.block)

    def test_no_repeated_evidence(self):
        for _ in range(60):
            self.assertEqual(self.feed(2., arc(0.)), 'YIELD')
        self.assertEqual(self.feed(6., arc(0.)), 'YIELD')
        self.assertEqual(len(self.rule.history), 1)

    def test_closed_and_open_flanks(self):
        def wall(y):
            return np.column_stack((np.linspace(-.9, .9, 100), np.full(100, y)))
        for i in range(25):
            self.feed(i/10, np.vstack([arc(0.), wall(-.65), wall(.65)]))
        self.assertEqual(self.rule.state, 'YIELD')
        self.feed(2.5, np.vstack([arc(0.), wall(.65)]))
        self.assertEqual(self.rule.state, 'BYPASS')
        self.assertEqual(self.rule.side, -1)
        self.assertLess(self.rule.via_points()[0][1], 0)

    def test_return_requires_heading_and_hold(self):
        for i in range(20):
            self.feed(i/10, arc(0.))
        self.assertEqual(self.rule.state, 'BYPASS')
        self.assertTrue(self.rule.via_points())
        self.feed(2., arc(0.), (-.3, .52, .15))
        self.feed(2.1, arc(0.), (.25, .51, -.3))
        for i in range(22, 34):
            self.assertEqual(self.feed(i/10, arc(0.), (.85, .03, -.4)), 'REJOIN')
        for i in range(34, 39):
            self.assertEqual(self.feed(i/10, arc(0.), (1., .03, 0)), 'REJOIN')
        self.assertEqual(self.feed(4., arc(0.), (1.12, .03, 0)), 'FOLLOW')
        self.assertFalse(self.rule.via_points())

    def test_rotated_corridor(self):
        self.plan = self.plan[:, ::-1].copy()
        self.rule = Supervisor(Route(self.plan))
        for i in range(18):
            self.feed(i/10, arc(0.)[:, ::-1], (0., -1.28, np.pi/2))
        self.assertEqual(self.rule.state, 'BYPASS')
        self.assertAlmostEqual(self.rule.angle, 0., places=6)

    def test_empty_corridor(self):
        for i in range(30):
            self.assertEqual(self.feed(i/10, arc(.9)), 'FOLLOW')
        self.assertFalse(self.rule.via_points())


if __name__ == '__main__':
    unittest.main()
