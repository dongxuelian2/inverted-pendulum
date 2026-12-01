import unittest

import numpy as np

from control import simulate
from experiment import acceptable, load_references, summarize
from model import Plant
from optimize import symbolic


class ContactTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases=load_references()
        cls.runs={}
        for name in ("avoid","allow","exploit","wedge"):
            case=cls.cases[name]
            p=Plant(**case["plant"])
            ref=case["reference"]
            cls.runs[name]=p,ref,simulate(p,ref)

    def test_symbolic_and_independent_force_model(self):
        p=Plant(wedge=True)
        z=np.array([.1,1.41,.2,-.6])
        data,_=symbolic(p)
        f,g,_,energy=data(z,6.3)
        acceleration,_=p.acceleration(z,6.3)
        np.testing.assert_allclose(np.r_[z[2:],acceleration],np.array(f).ravel(),atol=1e-11)
        np.testing.assert_allclose([p.gap(z[:2],wall) for wall in p.surfaces],np.array(g).ravel(),atol=1e-12)
        self.assertAlmostEqual(float(energy),p.energy(z),places=12)

    def test_wall_impulse_and_restitution(self):
        p=Plant(restitution=.28)
        a=.78
        face=p.surfaces[1]
        z=np.array([p.right-p.length*np.sin(a),a,1.3,.9])
        out,impulse,loss=p.impact(z,face)
        j=p.face_jacobian(z[:2],face)
        mass,_=p.terms(z[:2],z[2:])
        self.assertAlmostEqual(j[0]@out[2:],-p.restitution*j[0]@z[2:],places=12)
        np.testing.assert_allclose(mass@(out[2:]-z[2:]),j.T@impulse,atol=1e-12)
        self.assertLessEqual(abs(impulse[1]),p.friction*impulse[0]+1e-10)
        self.assertGreater(loss,0.)

    def test_matched_policies_and_sloping_obstacle(self):
        records={name:summarize(*case) for name,case in self.runs.items()}
        for name,(plant,_,_) in self.runs.items():
            report=records[name]
            self.assertTrue(acceptable(plant,report),report)
            self.assertLess(report["max_energy_balance_error_j"],2e-7)
        self.assertGreater(records["avoid"]["minimum_tip_gap_m"],.007)
        self.assertEqual(records["avoid"]["impact_count"],0)
        self.assertEqual(records["allow"]["impact_count"],1)
        self.assertLess(records["allow"]["absolute_work_j"],.93*records["avoid"]["absolute_work_j"])
        self.assertGreater(records["exploit"]["supported_s"],.021)
        self.assertGreater(records["exploit"]["peak_reaction_n"],1.)
        self.assertEqual(self.runs["wedge"][2]["impacts"][0]["surface"],2)

    def test_impact_time_and_support_converge(self):
        plant,ref,first=self.runs["exploit"]
        second=simulate(plant,ref,method="RK45",sample=.003)
        a,b=summarize(plant,ref,first),summarize(plant,ref,second)
        self.assertEqual(a["impact_count"],b["impact_count"])
        self.assertLess(abs(first["impacts"][0]["time"]-second["impacts"][0]["time"]),2e-6)
        self.assertLess(abs(a["supported_s"]-b["supported_s"]),2e-6)
        self.assertLess(abs(a["absolute_work_j"]-b["absolute_work_j"]),.001)

    def test_nonpreassigned_recovery(self):
        plant,ref,_=self.runs["exploit"]
        run=simulate(plant,ref,kick=.30,kick_time=.64)
        s=summarize(plant,ref,run)
        self.assertLess(s["end_angle_deg"],.07)
        self.assertTrue(acceptable(plant,s),s)
        # The event sequence can change when feedback sees a pulse.
        self.assertEqual(s["impact_count"],0)
