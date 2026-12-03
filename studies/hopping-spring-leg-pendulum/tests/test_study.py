import unittest

import numpy as np

from experiment import orbit, simulate
from model import MASS_MATRIX, geometry, impact


class HopperTests(unittest.TestCase):
    def test_entry_pad_impulse_and_heat(self):
        state = np.array([0., .608, 0., .3, -2.5, .17, .001])
        toe = np.array([.065, 0.])
        result, impulse, heat = impact(state, toe)
        *_, row, speed = geometry(state, toe)
        self.assertAlmostEqual(row@result[3:6], .925*speed, places=13)
        self.assertGreater(heat, 0.)
        np.testing.assert_allclose(MASS_MATRIX@(result[3:6]-state[3:6]), impulse*row)
        np.testing.assert_array_equal(state[:3], result[:3])

    def test_full_quotient_orbit(self):
        solved = orbit()
        self.assertLess(solved["spectral_radius"], .99)
        self.assertLess(solved["spectral_radius_refinement_delta"], 2e-3)
        self.assertGreater(solved["fixed_apex_height_m"], .9)

    def test_terrain_and_external_impulse(self):
        r = simulate("Forward · tiered platforms", disturbance=.6)["metrics"]
        self.assertGreaterEqual(r["touchdowns"], 8)
        self.assertGreaterEqual(r["peak_terrain_height_m"], .32)
        self.assertTrue(r["friction_feasible"])
        self.assertLess(abs(r["energy_defect_j"]), 5e-6)
