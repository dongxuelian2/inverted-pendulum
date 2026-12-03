import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))
from experiment import DESIGN_IMPULSE, design_search, simulate
from model import Chain, CLEARANCE, POWER_LIMIT, segment_clearance
from visuals import energies


class SerialTests(unittest.TestCase):
    def test_independent_dynamics_and_power(self):
        rng = np.random.default_rng(1028)
        for n in range(1, 6):
            p = Chain(n)
            z = rng.uniform(-2., 2., 2*n)
            torque = 1.1
            derivative = p.rhs(z, torque)
            np.testing.assert_allclose(derivative, np.asarray(p.f(z, torque)).ravel(),
                                       atol=1e-10, rtol=2e-10)
            np.testing.assert_allclose(energies(p, z[None]).sum(), p.energy(z), atol=1e-12)
            self.assertTrue(np.all(np.linalg.eigvalsh(p.matrix(z)) > 0))
            h = 1e-6
            measured = (p.energy(z+h*derivative)-p.energy(z-h*derivative))/(2*h)
            self.assertAlmostEqual(measured, torque*z[n]-p.loss(z), 6)

    def test_crossing_and_modal_design(self):
        self.assertEqual(segment_clearance(np.array([[0, 0], [1, 1], [1, 0], [0, 1]])), 0)
        np.testing.assert_allclose(segment_clearance(np.array([[0, 0], [1, 0], [2., 0], [3., 0]])), 1)
        original = Chain(5)
        best = design_search()[0]
        self.assertAlmostEqual(sum(best["length_m"]), sum(original.length))
        self.assertAlmostEqual(sum(best["mass_kg"]), sum(original.mass))
        self.assertGreater(best["min_modal_torque"], original.diagnostics()["min_modal_torque"])

    def test_motored_balance_and_disturbance_replay(self):
        for n in range(1, 6):
            _, x, _, _, m = simulate(n, -DESIGN_IMPULSE if n in (4, 5) else 0.)
            self.assertTrue(m["passed"], m)
            np.testing.assert_array_equal(x[0], np.zeros(2*n))
            self.assertLessEqual(m["peak_power_W"], POWER_LIMIT)
            if n >= 3:
                self.assertGreaterEqual(m["clearance_bound_m"], CLEARANCE)
        a = simulate(5, DESIGN_IMPULSE)
        b = simulate(5, DESIGN_IMPULSE, method="RK45", tolerance=3e-12)
        self.assertTrue(a[-1]["passed"], a[-1])
        self.assertLess(np.max(abs(a[1]-b[1])), 5e-5)


if __name__ == "__main__":
    unittest.main()
