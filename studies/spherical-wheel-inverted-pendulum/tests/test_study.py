import json
from pathlib import Path
import unittest

import numpy as np

from control import state_to_pose
from model import Terrain, solve


class RollingTests(unittest.TestCase):
    def test_independent_sticking_solve_and_motor_balance(self):
        terrain = Terrain(False)
        q, v = state_to_pose(np.array([.2, -.43, .08, .036, .22, .05, -.16, .10]))
        inputs = np.array([.21, -.11, .07])
        a = solve(q, v, inputs, terrain, "schur")
        b = solve(q, v, inputs, terrain, "kkt")
        np.testing.assert_allclose(a[0], b[0], atol=1e-11)
        np.testing.assert_allclose(a[3], 0., atol=1e-11)
        np.testing.assert_allclose(a[7][2:5]+a[7][5:], 0., atol=1e-13)
        self.assertGreater(a[5], 45.)

    def test_terrain_aware_trajectory_and_independent_contact(self):
        data = json.loads(Path("results.json").read_text())
        base = data["scenarios"]["Curved terrain · feed-forward"]
        flat = data["scenarios"]["Same terrain · flat controller"]
        self.assertLess(base["rms_tracking_m"], .21*flat["rms_tracking_m"])
        self.assertLess(base["final_tracking_m"], .01)
        self.assertLess(base["peak_contact_slip_mps"], 2e-5)
        self.assertGreater(base["min_normal_load_n"], 40.)
        self.assertLess(abs(base["energy_defect_j"]), 1e-5)
        self.assertLess(data["verification"]["regularized_contact_rms_tracking_difference_m"], .01)
