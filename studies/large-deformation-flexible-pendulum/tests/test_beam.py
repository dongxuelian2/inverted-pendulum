import unittest

import numpy as np
from scipy.integrate import quad

from experiment import bent_recovery, load_seeds, run_case, summarize, within_budgets
from model import Beam
from optimize import symbolic


class BeamTest(unittest.TestCase):
    def test_inextensible_centerline_large_rotation(self):
        beam = Beam(modes=3, quadrature=20)
        q = np.array([-.3, 2.39, .65, -.21, .06])
        s = .47
        r = beam.shape(q, np.array([s]))[0]
        theta = lambda u: q[1:] @ np.cos(beam.wave_numbers*u)
        expected = np.array([q[0]+quad(lambda u: np.sin(theta(u)),0,s)[0],
                             quad(lambda u: np.cos(theta(u)),0,s)[0]])
        np.testing.assert_allclose(r,expected,atol=2e-11)
        delta = 1e-6
        left,right = beam.shape(q,np.array([s-delta,s+delta]))
        self.assertAlmostEqual(np.linalg.norm(right-left)/(2*delta),1.,places=8)

    def test_independent_inertia_and_energy_gradients(self):
        beam = Beam(modes=3)
        rng = np.random.default_rng(13)
        q = np.r_[.5, 1.93, .1*rng.normal(size=3)]
        v = rng.normal(size=beam.dofs)
        z = np.r_[q,v]
        f = -8.4
        dz = beam.rhs(z,f)
        flow, loads, _ = symbolic(beam)
        np.testing.assert_allclose(dz,np.array(flow(z,f)).ravel(),atol=1e-7)
        np.testing.assert_allclose(beam.samples(z,f)[-1],np.array(loads(z,f)).ravel()[:2],atol=1e-8)
        h = 1e-7
        derivative = (sum(beam.energy(*np.split(z+h*dz,2))) -
                      sum(beam.energy(*np.split(z-h*dz,2))))/(2*h)
        self.assertAlmostEqual(derivative,f*v[0]-v@beam.damping@v,places=6)

    def test_space_convergence_and_rigid_limit(self):
        beam = Beam(modes=0)
        h,_ = beam.terms(np.array([0.,0.]),np.zeros(2))
        self.assertAlmostEqual(h[1,1],beam.mass*beam.length**2/3,places=12)
        f = [Beam(modes=n,quadrature=22).linear_frequency()[1].real for n in (1,3,6,8)]
        self.assertLess(abs(f[-1]-f[-2]),.0001)
        self.assertLess(abs(f[-1]-f[-2]),abs(f[0]-f[-1])/50)

    def test_constrained_swing_and_kick_recovery(self):
        beam, run = run_case("flexible",seeds=load_seeds(),kick=.60)
        record = summarize(beam,run)
        self.assertTrue(within_budgets(record))
        self.assertLess(record["final_rigid_angle_deg"],.30)
        self.assertLess(record["energy_residual_j"],2e-6)
        self.assertGreater(record["peak_bending_j"],.005)

    def test_large_initial_bend_recovery(self):
        # The first cosine mode gives a 1.10 rad end-to-end tangent difference.
        seeds = load_seeds()
        for rigidity in (.18, .11):
            for bend in (.55, -.55):
                with self.subTest(rigidity=rigidity, bend=bend):
                    beam, run = bent_recovery(seeds, rigidity, bend)
                    row = summarize(beam, run)
                    self.assertTrue(within_budgets(row), row)
                    self.assertGreater(row["peak_curvature_per_m"], 2.6)
                    self.assertLess(row["final_state_inf_norm"], .005)
                    self.assertLess(row["energy_residual_j"], 2e-6)
                    if rigidity == .18 and bend == .55:
                        import xml.etree.ElementTree as ET
                        import tempfile
                        from pathlib import Path
                        from experiment import display
                        from tools.make_artifacts import make_svg
                        with tempfile.TemporaryDirectory() as directory:
                            output = Path(directory) / "bent-animation.svg"
                            make_svg({"flexible": display(beam, run)}, output=output,
                                     title="Recovery from a pre-bent beam")
                            root = ET.parse(output).getroot()
                            animations = [node for node in root.iter()
                                          if node.tag.split("}")[-1].startswith("animate")]
                            self.assertEqual(len(animations), 21)
                            self.assertTrue(all(node.get("repeatCount") == "indefinite"
                                                for node in animations))


    def test_time_and_space_replay_convergence(self):
        seeds = load_seeds()
        _, first = run_case("flexible",seeds=seeds,step=.02)
        _, second = run_case("flexible",seeds=seeds,step=.02,method="RK45")
        np.testing.assert_allclose(first["state"],second["state"],atol=4e-6)
        _, finer = run_case("flexible",seeds=seeds,step=.02,replay_modes=5)
        self.assertLess(abs(finer["work"][-1]-first["work"][-1]),.005)
        self.assertLess(np.max(abs(finer["shape"][:,-1]-first["shape"][:,-1])),.005)
