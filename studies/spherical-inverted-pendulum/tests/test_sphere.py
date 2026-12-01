import unittest

import numpy as np

from experiment import experiment, heading_matrix, load_references, passes_limits, summarize
from model import Plant, from_chart
from optimize import symbolic


class SphereTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.refs=load_references()

    def test_global_invariants_and_energy(self):
        plant=Plant()
        z=from_chart(np.array([.5,.23,.63,-.71,.7,.3,.9,-.12]))
        f=np.array([-2.,6.])
        dz=plant.dynamics(z,f)
        n,w=z[4:7],z[7:10]
        self.assertAlmostEqual(n@w,0.,places=12)
        self.assertAlmostEqual(n@dz[7:10]+w@w,0.,places=12)
        h=1e-6
        dE=(sum(plant.energy(z+h*dz))-sum(plant.energy(z-h*dz)))/(2*h)
        self.assertAlmostEqual(dE,f@z[2:4]-plant.cart_drag*(z[2:4]@z[2:4])-plant.hinge_drag*(w@w),places=8)

    def test_chart_transcription_and_global_azimuth_equivariance(self):
        plant=Plant()
        x=np.array([.5,.23,2.52,-.68,.7,.3,.9,-.12])
        f=np.array([2.,-5.])
        flow,_=symbolic(plant)
        dz=np.array(flow(x,f)).ravel()
        h=2e-6
        independent=(from_chart(x+h*dz)-from_chart(x-h*dz))/(2*h)
        actual=plant.dynamics(from_chart(x),f)
        np.testing.assert_allclose(actual,independent,atol=2e-8)
        for angle in (-120.,-34.,90.,154.):
            rot=heading_matrix(angle)
            z=from_chart(x)
            d=actual.copy()
            for ids in (slice(0,2),slice(2,4),slice(4,6),slice(7,9)):
                z[ids]=rot@z[ids]
                d[ids]=rot@d[ids]
            np.testing.assert_allclose(plant.dynamics(z,rot@f),d,atol=1e-12)

    def test_shared_restricted_region_benchmark(self):
        rows={}
        for case in ("tight-planar","tight-spatial","fast"):
            _,ref,run=experiment(case,self.refs)
            rows[case]=summarize(ref,run)
            self.assertTrue(passes_limits(rows[case]),rows[case])
            self.assertLess(rows[case]["final_angle_deg"],.02)
        self.assertLess(rows["fast"]["swing_deadline_s"],rows["tight-planar"]["swing_deadline_s"])
        self.assertLess(rows["tight-spatial"]["swing_work_j"],.45*rows["tight-planar"]["swing_work_j"])
        self.assertGreater(rows["fast"]["max_out_of_plane_tilt_deg"],55.)

    def test_multidirectional_recovery_and_integrator_agreement(self):
        _,ref,run=experiment("recover",self.refs)
        row=summarize(ref,run)
        self.assertTrue(passes_limits(row))
        self.assertLess(row["final_angle_deg"],.10)
        self.assertLess(row["unit_sphere_residual"],2e-7)
        _,_,other=experiment("recover",self.refs,method="RK45")
        np.testing.assert_allclose(run["z"],other["z"],atol=2e-6)
        _,ref,failed=experiment("planar-kick",self.refs)
        self.assertGreater(summarize(ref,failed)["final_angle_deg"],30.)

    def test_spatial_path_tracking(self):
        _,ref,run=experiment("track",self.refs)
        row=summarize(ref,run)
        self.assertTrue(passes_limits(row))
        self.assertLess(row["peak_tracking_error_m"],.021)
        self.assertLess(row["energy_residual_j"],1e-6)
        self.assertGreater(np.max(abs(run["z"][run["t"]>run["tracking_start"],1])),.08)
