from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import Scenario, folded, rollout
from model import Tower, rod_clearance


class TowerTests(unittest.TestCase):
    def test_equilibrium_and_member_rank(self):
        p = Tower()
        a, tension, compression, feet, defect = p.properties(p.start)
        self.assertLess(np.max(abs(a)), 1e-8)
        self.assertTrue(np.all(tension > 0.))
        self.assertTrue(np.all(compression > 0.))
        self.assertGreater(min(feet[:,2]), 0.)
        stable = p.stiffness()
        plain = Tower(interlaced=False).stiffness()
        self.assertEqual(stable["tangent_dimension"], stable["winch_acceleration_rank"])
        self.assertLess(plain["winch_acceleration_rank"], stable["winch_acceleration_rank"])
        self.assertGreater(min(stable["tangent_modes"]), 40.)
        self.assertGreater(rod_clearance(p.coordinates(folded(p)),p.rods), .02)

    def test_deployment_and_member_failure(self):
        p = Tower()
        deployment = rollout(p, Scenario(deploy=True))[-1]
        self.assertTrue(deployment["passed"], deployment)
        self.assertGreater(deployment["height_change_m"], .145)
        self.assertLess(deployment["final_max_target_error_m"], .001)
        t, points, tension, _, _, failure = rollout(p, Scenario(kick=.12, broken=14))
        self.assertTrue(failure["passed"], failure)
        self.assertTrue(np.all(tension[t>1.38,14] == 0.))
        self.assertLess(failure["final_max_target_error_m"], .002)
        self.assertLess(abs(failure["energy_defect_J"]), 1e-6)

    def test_independent_compliant_struts(self):
        p = Tower()
        shock = Scenario(kick=.085,duration=1.75)
        stiff = rollout(p,shock)
        elastic = rollout(p,shock,method="Radau",tolerance=2e-7,compliant=True)
        self.assertLess(np.max(abs(elastic[1]-stiff[1])), 3e-6)
        self.assertGreater(elastic[-1]["minimum_rod_compression_N"], 0.)
        self.assertLess(abs(elastic[-1]["energy_defect_J"]), 1e-6)


if __name__ == "__main__":
    unittest.main()
