from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from control import simulate
from dispersive import DispersiveTank
from experiment import BASE, configure, resonance, run
from finite_volume import FiniteVolumeTank
from model import ModalTank


class SloshingTests(unittest.TestCase):
    def test_nonlinear_assembly_and_fluid_volume(self):
        p=ModalTank(BASE,3,True)
        q=DispersiveTank(BASE,3)
        state=np.array([.16,.72,.007,-.0004,.001,.18,-.25,.021,-.004,.002])
        np.testing.assert_allclose(p.rhs(state,4.9),q.rhs(state,4.9),rtol=1e-10,atol=1e-10)
        x,h=q.surface(state[:5],nodes=1001)
        self.assertAlmostEqual(np.trapezoid(h,x)*BASE.breadth,
                               BASE.width*BASE.breadth*BASE.depth,places=8)
        modal=resonance(BASE)
        self.assertGreater(modal["first_undamped_base_force_antiresonance_Hz"],
                           modal["dispersive_model_resonances_Hz"][0])

    def test_assisted_disturbance_balances(self):
        assist=run("assist")[-1]
        disturbed=run("disturbance")[-1]
        suppression=run("suppression")[-1]
        for r in (assist,disturbed,suppression):
            self.assertTrue(r["passed"],r)
            self.assertLess(abs(r["energy_defect_J"]),1e-6)
            self.assertLess(r["end_angle_rad"],.001)
            self.assertLess(r["peak_water_height_m"],.135)
        self.assertLess(assist["work_J"],.8*suppression["work_J"])
        self.assertGreater(assist["positive_horizontal_fluid_to_support_work_J"],
                           suppression["positive_horizontal_fluid_to_support_work_J"])

    def test_independent_finite_volume_conservation(self):
        p,r=configure("assisted")
        tank=FiniteVolumeTank(p.hw,48)
        derivative=tank.rhs(tank.start,7.)
        self.assertAlmostEqual(sum(derivative[4:52]),0.,places=13)
        e=simulate(p,r,"euler",48)[-1]
        self.assertTrue(e["passed"],e)
        self.assertLess(e["volume_defect_m3"],1e-14)
        self.assertLess(abs(e["momentum_defect_Ns"]),1e-8)
        self.assertLess(abs(e["energy_defect_J"]),.10)


if __name__=="__main__":
    unittest.main()
