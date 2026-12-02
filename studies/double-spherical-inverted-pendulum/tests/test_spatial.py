import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import sensitivity
from experiment import simulate
from model import Plant, cartesian_to_chart, chart_model, chart_to_cartesian


class SpatialDynamicsTests(unittest.TestCase):
    def test_chart_and_cartesian_agree_at_generic_xyz_pose(self):
        plant = Plant()
        f, _ = chart_model(plant)
        z = np.array([.1, -.07, -.65, .44, 1.7, -.31, .9, .4, 2., -.3, .42, .82])
        u = [.6, -.37]
        z_cart = chart_to_cartesian(z)
        np.testing.assert_allclose(cartesian_to_chart(z_cart, z), z, atol=4e-16)
        dz = np.asarray(f(z, u)).ravel()
        h = 1e-6
        mapped = (chart_to_cartesian(z+h*dz)-chart_to_cartesian(z-h*dz))/(2*h)
        d = plant.prepare()
        np.testing.assert_allclose(d.rhs(z_cart, u), mapped, atol=4e-9)
        self.assertGreater(np.min(np.linalg.eigvalsh(d.matrix)), .001)
        self.assertGreater(min(abs(x) for x in sensitivity(plant)["modal_force_coupling"]), .05)

    def test_spatial_launch_arbitrary_axis_impulse_and_tracking(self):
        _, _, _, _, _, _, r = simulate("disturbance")
        self.assertLess(r["terminal_state_error"], 1e-5)
        self.assertLess(r["tracking_error_m"], .009)
        self.assertLessEqual(r["peak_force_N"], 30.)
        self.assertLess(r["peak_elliptical_workspace"], 1.)
        self.assertGreater(r["noncoplanarity_peak"], .30)
        self.assertLess(r["maximum_norm_error"], 5e-8)
        self.assertLess(r["maximum_tangent_error"], 5e-8)
        self.assertLess(abs(r["energy_defect_J"]), 1e-7)
        self.assertLess(r["momentum_defect_Ns"], 1e-7)
        self.assertLess(r["terminal_sampled_radius"], 1.)

    def test_matched_budget_and_independent_integrator(self):
        _, xs, _, _, _, _, rs = simulate("spatial")
        _, _, _, _, _, _, rp = simulate("planar")
        _, xr, _, _, _, _, _ = simulate("spatial", method="RK45", tolerance=2e-12)
        self.assertLess(rs["swing_work_J"], .65*rp["swing_work_J"])
        self.assertLess(np.max(abs(xs-xr)), 3e-6)
        self.assertLess(rp["transverse_peak_m"], 1e-10)


if __name__ == "__main__":
    unittest.main()
