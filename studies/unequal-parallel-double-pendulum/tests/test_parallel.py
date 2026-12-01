import unittest
from dataclasses import replace

import numpy as np

from analysis import resonant_run, spectrum
from control import replay
from experiment import references, summarize, within_limits
from model import Plant
from optimize import symbolic


class ParallelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plant=Plant()
        cls.refs=references()

    def test_model_symbolic_and_energy_flux(self):
        p=self.plant
        z=np.array([.17,1.05,2.43,.37,-.6,.96])
        u=3.03
        flow,_=symbolic(p)
        dz=p.dynamics(z,u)
        np.testing.assert_allclose(dz,np.array(flow(z,u)).ravel(),atol=1e-11)
        self.assertGreater(np.linalg.eigvalsh(p.mass_matrix(z[:3]))[0],0)
        h=1e-6
        total=(p.energy(z+h*dz).sum()-p.energy(z-h*dz).sum())/(2*h)
        loss=p.cart_drag*z[3]**2+p.damping_rate*(p.inertias@z[4:]**2)
        self.assertAlmostEqual(total,u*z[3]-loss,places=8)
        rel=(p.relative_energies(z+h*dz)-p.relative_energies(z-h*dz))/(2*h)
        np.testing.assert_allclose(rel,p.modal_energy_flux(z,u)-p.damping_rate*p.inertias*z[4:]**2,
                                   atol=2e-9)

    def test_force_linearization_and_effective_length_degeneracy(self):
        p=self.plant
        _,jac=symbolic(p)
        for signs in ((1,1),(1,-1),(-1,1),(-1,-1)):
            a,b=p.force_pair(signs)
            aa,bb=(np.asarray(part) for part in jac(p.equilibrium(signs),0.))
            np.testing.assert_allclose(a,aa,atol=1e-11)
            np.testing.assert_allclose(b,bb.ravel(),atol=1e-11)
        same=replace(p,lengths=(.43,.43))
        self.assertLess(spectrum(same)[-1],1e-12)
        self.assertGreater(spectrum(same,(1,-1))[-1],.3)
        unequal_but_resonant=replace(p,lengths=(.43,.5),inertia_factors=(1/3,.43/(.5*3)))
        self.assertLess(spectrum(unequal_but_resonant)[-1],1e-12)
        for f in (-12.,0.,9.):
            z=np.array([.1,1.31,1.31,.3,.8,.8])
            a=unequal_but_resonant.dynamics(z,f)
            self.assertAlmostEqual(a[4],a[5],places=12)

    def test_resonance_selectivity_and_spacing(self):
        p=self.plant
        self.assertAlmostEqual(p.clearance_bound(),.074)
        for rod in (0,1):
            r=resonant_run(p,rod)
            energies=r["final_cycle_mean_excitation_j"]
            self.assertGreater(energies[rod],35*energies[1-rod])
            self.assertLess(r["peak_force_n"],2.)

    def test_matched_deadline_and_phase_policy(self):
        scores={}
        for name in ("joint","sync","sequence"):
            ref=self.refs[name]["reference"]
            run=replay(self.plant,ref)
            row=summarize(self.plant,ref,run)
            self.assertTrue(within_limits(row))
            self.assertLess(row["energy_residual_j"],2e-6)
            self.assertLess(row["final_angle_deg"],.03)
            self.assertEqual(row["swing_deadline_s"],2.8)
            scores[name]=row
        self.assertLess(scores["joint"]["swing_work_j"],.60*scores["sync"]["swing_work_j"])
        self.assertLess(scores["sync"]["rms_phase_gap_deg"],scores["joint"]["rms_phase_gap_deg"])
        self.assertLess(scores["sequence"]["peak_cart_travel_m"],scores["joint"]["peak_cart_travel_m"])

    def test_asymmetric_recovery_and_mixed_transition(self):
        p=self.plant
        ref=self.refs["joint"]["reference"]
        first=replay(p,ref,kick=.39)
        second=replay(p,ref,kick=.39,method="RK45")
        np.testing.assert_allclose(first["z"],second["z"],atol=2e-6)
        self.assertLess(summarize(p,ref,first)["final_angle_deg"],.03)
        for case in ("mixed","lower"):
            r=self.refs[case]["reference"]
            out=summarize(p,r,replay(p,r,kick=.15))
            self.assertTrue(within_limits(out))
            self.assertLess(out["final_angle_deg"],.2)
