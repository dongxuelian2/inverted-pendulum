import json
from pathlib import Path
import unittest

import numpy as np

from model import BEARING, Cavity


class GranularTests(unittest.TestCase):
    def test_power_identity_with_contact_and_rotation(self):
        for candidate in ("granular", "liquid"):
            model = Cavity(12, .45, .43, .06, candidate)
            rng = np.random.default_rng(837)
            state = model.packed()
            state[1] = .32
            state[2:26] += .012*rng.normal(size=24)
            state[26:] += .07*rng.normal(size=len(state)-26)
            command = .25
            deriv, energy, heat, count, *_ = model.assemble(state, command)
            self.assertGreater(count, 0)
            eps = 1e-7
            plus = model.assemble(state+eps*deriv, command)[1]
            minus = model.assemble(state-eps*deriv, command)[1]
            self.assertAlmostEqual((plus-minus)/(2*eps), command*state[1]-BEARING*state[1]**2-heat,
                                   places=5)
            self.assertTrue(np.isfinite(energy))

    def test_full_contact_experiments_and_refinement(self):
        data = json.loads(Path("results.json").read_text())
        r = data["scenarios"]["Granular · 28 discs"]
        self.assertGreater(r["collision_heat_j"], 1.)
        self.assertGreater(r["bed_excursion_m"], .3)
        self.assertLess(r["final_abs_lean_rad"], .01)
        self.assertLess(abs(r["energy_defect_j"]), .012)
        self.assertLess(r["peak_motor_torque_nm"], 7.5)
        v = data["verification"]["full_horizon_step_refinement_differences"]
        self.assertLess(v["collision_heat_j"], .09)
        self.assertLess(v["absolute_work_j"], .1)
