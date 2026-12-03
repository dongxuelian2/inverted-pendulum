import unittest

import numpy as np

from experiment import simulate, tangent_report
from model import LENGTH, latch_constraints, lock, mechanical


class ModularTests(unittest.TestCase):
    def test_impulse_is_mass_orthogonal(self):
        q = np.zeros(8)
        q[2] = sum(LENGTH[:2])
        before = np.array([.01, .07, -.026, .015, -.03, .01, 0., 0.])
        offset, after, impulse, heat = lock(q, before, "serial")
        gap, c, _ = latch_constraints(q, after, "serial", offset)
        mass = mechanical(q, before)[0]
        np.testing.assert_allclose(gap, 0., atol=1e-13)
        np.testing.assert_allclose(c@after, 0., atol=1e-13)
        np.testing.assert_allclose(mass@(after-before), c.T@impulse, atol=1e-13)
        self.assertGreater(heat, 0.)
        q[1] += .1
        self.assertIsNone(lock(q, before, "serial"))

    def test_actual_release_then_parallel_capture(self):
        m = simulate("Switch to parallel port", dt=.016, disturbance=.35)["metrics"]
        self.assertEqual([e["kind"] for e in m["events"]], ["release", "parallel lock"])
        self.assertTrue(m["latch_load_feasible"])
        self.assertLess(m["constraint_residual_m"], 1e-7)
        self.assertLess(abs(m["energy_defect_j"]), 2e-5)

    def test_locked_and_free_tangent_dimensions(self):
        r = tangent_report()
        self.assertEqual([r[name]["configuration_dimension"] for name in r], [8, 6, 6])
        self.assertGreater(min(v["minimum_unstable_pbh_singular_value"] for v in r.values()), .2)
