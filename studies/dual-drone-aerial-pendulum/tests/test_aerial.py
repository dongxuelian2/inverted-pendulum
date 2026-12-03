from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from control import allocate, integrate, rotation_yaw
from experiment import Scenario, simulate
from model import DRONE, G, LOADED, MIX, ROD, grasp, kinetic, matrix, separate, state


class AerialTests(unittest.TestCase):
    def test_mixer_and_bounded_rotor_allocation(self):
        request=np.array([8.,.08,-.12,.008])
        act=allocate(request[0],request[1:])
        np.testing.assert_allclose(MIX@act,request,atol=1e-13)
        saturated=allocate(23.,[.4,.5,.2])
        self.assertTrue(np.all(saturated>=0.))
        self.assertTrue(np.all(saturated<=6.))

    def test_release_and_regrasp_conserve_momentum(self):
        original=state(np.array([.4,-.1,1.5]),rotation_yaw(.24),
                       np.array([.21,.18,.25]),np.array([.3,2.1,-.8]))
        empty,rod=separate(original,LOADED)
        momentum=DRONE.mass*empty[3:6]+ROD.mass*rod[3:6]
        np.testing.assert_allclose(momentum,LOADED.mass*original[3:6],atol=1e-14)
        self.assertAlmostEqual(kinetic(original,LOADED),
                               kinetic(empty,DRONE)+kinetic(rod,ROD),12)
        result,returned,impulse=grasp(empty,rod)
        np.testing.assert_allclose(result,original,atol=1e-14)
        np.testing.assert_allclose(returned.inertia,LOADED.inertia,atol=1e-14)
        self.assertAlmostEqual(impulse["loss_J"],0.,12)
        start=rod.copy()
        for i in range(40):
            rod=integrate(rod,ROD,None,.006)
        dt=.24
        np.testing.assert_allclose(rod[:3],start[:3]+dt*start[3:6]+.5*dt**2*G,atol=1e-12)
        before=matrix(start[6:10])@ROD.inertia@start[10:]
        after=matrix(rod[6:10])@ROD.inertia@rod[10:]
        np.testing.assert_allclose(before,after,atol=1e-11)

    def test_two_alternating_captures(self):
        r=simulate()[-1]
        self.assertTrue(r["passed"],r)
        self.assertEqual([p["receiver"] for p in r["passes"]],[1,0])
        self.assertEqual([p["tip_sign"] for p in r["passes"]],[1,-1])
        self.assertLess(r["ending_rod_upright_error_deg"],5.)
        self.assertGreater(r["min_rod_rotor_clearance_m"],.018)
        for p in r["passes"]:
            self.assertGreater(p["rod_rotation_degrees"],145.)
            self.assertLess(p["capture_position_error_m"],.012)
            self.assertLess(p["capture_linear_impulse_Ns"],.02)
            self.assertLess(p["angular_defect_Nms"],1e-13)

    def test_delay_wind_and_estimate_error(self):
        r=simulate(Scenario(passes=1,wind=.06,latency=.016,estimate_error=.003))[-1]
        self.assertTrue(r["passed"],r)
        self.assertLess(r["passes"][0]["capture_position_error_m"],.016)
        self.assertLess(r["ending_rod_upright_error_deg"],4.)


if __name__=="__main__":
    unittest.main()
