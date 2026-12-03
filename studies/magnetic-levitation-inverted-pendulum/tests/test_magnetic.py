import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import Scenario, rollout, workspace
from experiment import field_crosscheck
from model import CoilArray, CURRENT_LIMIT, BUS_POWER_LIMIT, rotation


class MagneticTests(unittest.TestCase):
    def test_wrench_gradient_and_trim(self):
        for row in field_crosscheck():
            self.assertLess(row["quadrature_gradient_error"], .001)
            self.assertLess(row["winding_pack_error"], .03)
        row = workspace(CoilArray(), [(0., 0., 0.)], [0.])[0]
        self.assertLess(row["trim_defect_N"], 1e-10)
        self.assertGreater(row["min_weighted_wrench_singular_value"], .025)

    def test_upright_capture_tracking_and_disturbance(self):
        for winding in (False, True):
            t, x, u, _, goal, _, metrics = rollout(Scenario(true_winding=winding))
            self.assertTrue(metrics["passed"], metrics)
            self.assertLess(metrics["peak_position_error_m"], .0022)
            self.assertLess(abs(metrics["coil_energy_defect_J"]), .001)
            self.assertLess(abs(metrics["mechanical_energy_defect_J"]), 1e-6)
            self.assertLess(abs(metrics["thermal_energy_defect_J"]), 1e-7)
            self.assertLess(metrics["quaternion_norm_defect"], 1e-7)
            self.assertLessEqual(metrics["peak_current_A"], CURRENT_LIMIT)
            self.assertLessEqual(metrics["peak_absolute_bus_power_W"], BUS_POWER_LIMIT)
            self.assertGreater(np.max(abs(goal[:, 1])), .004)
            rest = x[-1, 6:10]
            self.assertTrue(np.allclose(rotation(rest), np.eye(3), atol=.004))
            self.assertTrue(np.all(x[0, 13:31] == 0))

    def test_fixed_control_grid_convergence(self):
        scene = Scenario(duration=.5, tracking=False, kick=0.)
        coarse = rollout(scene, substeps=2)
        fine = rollout(scene, substeps=4)
        self.assertLess(np.max(abs(coarse[1][:, :3]-fine[1][:, :3])), 2e-7)


if __name__ == "__main__":
    unittest.main()
