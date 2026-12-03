import unittest

import numpy as np

from control import grounded_margin, modal_test
from experiment import simulate
from model import elasticity, graph, laplacian


class ArrayTests(unittest.TestCase):
    def test_ring_mode_rank_and_grounded_margin(self):
        n = 50
        e = graph(n, "ring")
        self.assertGreater(modal_test(n, e, [0])[3], 0)
        self.assertEqual(modal_test(n, e, [0, 1])[3], 0)
        self.assertGreater(modal_test(n, e, np.arange(0, n, 3))[2], 5)
        self.assertLess(grounded_margin(n, e, [0]), 0.)
        self.assertGreater(grounded_margin(n, e, np.arange(0, n, 3)), 0.)
        np.testing.assert_allclose(laplacian(n, e)@np.ones(n), 0.)

    def test_spring_torques_are_reciprocal(self):
        e = graph(50, "irregular")
        q, v = np.sin(np.arange(50))*.21, np.cos(.72*np.arange(50))
        torque, _ = elasticity(q, e)
        h = 1e-7
        self.assertAlmostEqual(torque.sum(), 0., places=12)
        self.assertAlmostEqual((elasticity(q+h*v, e)[1]-elasticity(q-h*v, e)[1])/(2*h),
                               -torque@v, places=6)

    def test_grid_failure_and_symmetric_obstruction(self):
        grid = simulate("100 rods · grid recovery")["metrics"]
        ring = simulate("10 rods · symmetric obstruction")["metrics"]
        self.assertTrue(grid["fault"])
        self.assertTrue(grid["achieved_capture"])
        self.assertLess(grid["final_rms_rad"], .004)
        self.assertFalse(ring["achieved_capture"])
        self.assertGreater(ring["blocked_unstable_modes"], 0)
