import json
from pathlib import Path
import unittest

import numpy as np

from model import kinematics, mechanical


class HullTests(unittest.TestCase):
    def test_jacobian_assembly(self):
        q = np.array([.18, -.12, .04, .03, -.032, .02, .17, -.05])
        v = np.array([.23, -.25, .34, .18, -.12, .08, .38, .21])
        _, _, _, j = kinematics(q)
        h = 1e-6
        self.assertGreater(np.linalg.eigvalsh(mechanical(q, v)[0])[0], .4)
        delta = (kinematics(q+h*v)[2]-kinematics(q-h*v)[2])/(2*h)
        np.testing.assert_allclose(delta, j@v, atol=2e-10)
        B = mechanical(q, v)[3]
        self.assertEqual(np.linalg.matrix_rank(B), 8)

    def test_matched_wave_policies_and_hanging_start(self):
        data = json.loads(Path("results.json").read_text())
        cases = data["scenarios"]
        forecast = cases["Random sea · predictive"]
        joint = cases["Random sea · joint feedback"]
        only = cases["Random sea · pendulum only"]
        self.assertLess(forecast["world_lean_rms_rad"], joint["world_lean_rms_rad"]*.4)
        self.assertLess(joint["world_lean_rms_rad"], only["world_lean_rms_rad"]*.4)
        self.assertLess(cases["Hanging launch in regular waves"]["final_relative_lean_rad"], .02)
        for report in cases.values():
            self.assertLess(abs(report["energy_defect_j"]), 1e-5)
        self.assertLess(data["verification"]["long_memory_model_world_lean_rms_rad"], .006)
