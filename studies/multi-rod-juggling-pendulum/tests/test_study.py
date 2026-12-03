import unittest

import numpy as np

from experiment import simulate
from model import MASS, flight, rod_collision


class JugglingTests(unittest.TestCase):
    def test_ballistic_linear_and_angular_momentum(self):
        p, v, n, w = flight(np.zeros(3), np.array([.2, 0., 3.]), np.array([0., 0., 1.]),
                            np.array([0., 7., 0.]), .6)
        self.assertAlmostEqual(p[0], .12)
        self.assertAlmostEqual(v[2], 3.-9.81*.6)
        self.assertAlmostEqual(np.linalg.norm(n), 1.)
        self.assertAlmostEqual(w@n, 0.)

    def test_pair_collision_normal_restitution_and_friction(self):
        n = np.array([1., 0., 0.])
        vertical = np.array([0., 0., 1.])
        a = (np.array([.012, 0., 0.]), vertical, np.array([-1., .17, 0.]), np.zeros(3))
        b = (-a[0], vertical, np.array([.8, 0., 0.]), np.zeros(3))
        impulse = rod_collision(a, b, np.zeros(3), n)
        self.assertAlmostEqual((a[2]-b[2]+2*impulse/MASS)@n, .27*1.8, places=11)
        self.assertLessEqual(np.linalg.norm(impulse[1:]), .31*impulse[0])
        np.testing.assert_allclose(a[2]+b[2], (a[2]+impulse/MASS)+(b[2]-impulse/MASS))

    def test_delayed_replan_and_matched_miss(self):
        success = simulate("Disturbed · replanned catch")["metrics"]
        failure = simulate("Disturbed · fixed catch")["metrics"]
        self.assertGreaterEqual(success["captures"], 10)
        self.assertTrue(success["admissible"])
        self.assertGreater(success["minimum_surface_gap_m"], .25)
        self.assertLess(success["peak_bus_w"], 180.)
        self.assertTrue(failure["terminated_at_floor"])
        self.assertEqual(failure["misses"], 1)
