import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from control import rollout
from model import HALF_LENGTH, HEMISPHERE_RADIUS, Plate, geometry, impact
from plan import flat_launch, toss_launch


class FreeRodTests(unittest.TestCase):
    def test_platform_pose_rate_acceleration_consistency(self):
        for design in (flat_launch(), toss_launch()):
            t, h = design.duration/2, 2e-6
            a, b = design.contact(t-h), design.contact(t+h)
            sample = design.contact(t)
            np.testing.assert_allclose((b.position-a.position)/(2*h), sample.rate, atol=3e-8)
            np.testing.assert_allclose((b.rate-a.rate)/(2*h), sample.accel, atol=4e-8)

    def test_coulomb_sliding_impact(self):
        p = Plate(np.zeros(3), np.zeros(3), np.zeros(3))
        rod = np.array([0., HALF_LENGTH+HEMISPHERE_RADIUS, np.pi/2, 2., -.8, 0.])
        z, j, rate = impact(rod, p, -1, .20)
        moving = Plate(p.position, rate, p.accel)
        c = geometry(z, moving, -1)
        self.assertGreater(c["slip"], .25)
        self.assertAlmostEqual(c["gap_speed"], 0., 10)
        self.assertAlmostEqual(abs(j[1]), .20*j[0], 12)
        self.assertGreater(j[0], 0)

    def test_deployment_and_spin_catch(self):
        t, x, _, modes, force, _, d = rollout("deployment")
        self.assertTrue(d["passed"], d)
        self.assertIn("two tips", modes)
        self.assertGreater(d["minimum_cone_margin_N"], .5)
        self.assertAlmostEqual(d["release_s"]+d["flight_s"], .90, 10)
        self.assertAlmostEqual(x[0, 2], 0.)
        self.assertLess(d["terminal_tilt_rad"], .014)
        a = rollout("toss", kick=.007)
        b = rollout("toss", kick=.007, method="RK45", tolerance=3e-12)
        r = a[-1]
        self.assertTrue(r["passed"], r)
        self.assertGreater(r["flight_rotation_degrees"], 150.)
        self.assertGreater(r["minimum_release_separating_accel_m_s2"], 0.)
        self.assertLess(r["terminal_tilt_rad"], .004)
        self.assertIn("flight", a[3])
        self.assertIn("sliding", a[3])
        self.assertTrue(np.all(a[4][a[3]=="flight"] == 0.))
        self.assertLess(abs(r["energy_ledger_defect_J"]), 5e-4)
        self.assertLess(r["capture_linear_momentum_defect_Ns"], 1e-12)
        self.assertLess(np.max(abs(a[1]-b[1])), 3e-8)

    def test_friction_load_tradeoff(self):
        high = rollout("toss")[-1]
        low = rollout("toss", friction=.42)[-1]
        self.assertTrue(low["passed"], low)
        self.assertGreater(low["catch_normal_impulse_Ns"], 1.7*high["catch_normal_impulse_Ns"])
        self.assertLess(low["max_active_gap_error_m"], 5e-8)


if __name__ == "__main__":
    unittest.main()
