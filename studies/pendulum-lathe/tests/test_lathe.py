"""Conservation, independent dynamics, hybrid process, and artifact regressions."""

import base64
import json
import unittest
from xml.etree import ElementTree

import numpy as np

from analysis import eigen_report
from control import PHASES, POWER_CAP, Settings
from experiment import ROOT, SLICE, simulate, summarize
from geometry import ANCHORS, ARM, CAP, COUNT, DENSITY, HEIGHT, LENGTH, NQ, RADIUS, WORK
from machining import Grid, swept_edge
from model import assemble, attach
from replay import FRAME_LAYOUT, case
from verification import closure_audit, dynamic_audit, impulse_audit


class Mathematics(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(29,24)
        self.blank = self.grid.blank()
        self.gram, self.bend = self.grid.properties(self.blank)

    def test_uniform_cylinder_moments(self):
        gram,_ = self.grid.properties(np.full_like(self.blank,RADIUS))
        mass = DENSITY*np.pi*RADIUS**2*LENGTH
        self.assertAlmostEqual(gram[0,0],mass,places=11)
        self.assertAlmostEqual(gram[1,1],mass*LENGTH**2/12,places=12)
        self.assertAlmostEqual(gram[4,4]+gram[5,5],mass*RADIUS**2/2,places=12)
        np.testing.assert_allclose(gram[0,[1,4,5]],0.,atol=1e-14)

    def test_sector_wrap_and_removal(self):
        radii=self.blank.copy()
        phase0,phase1=np.pi-.11,-np.pi+.12
        r0=np.array([[.04,phase0,.050,1.]])
        r1=np.array([[.04,phase1,.049,1.]])
        volume=swept_edge(radii,self.grid.x,self.grid.dx,self.grid.da,r0,r1,np.array([.027]))
        edited=np.unique(np.flatnonzero(np.any(radii!=self.blank,axis=0)))
        # The contact crosses at the two centers adjacent to the branch cut only.
        self.assertLessEqual(len(edited),2)
        self.assertTrue(all(abs(self.grid.angles[i]-np.pi)<.31 for i in edited))
        if not edited.size:
            r0[0,1]=np.pi-.22
            r1[0,1]=-np.pi+.22
            volume=swept_edge(radii,self.grid.x,self.grid.dx,self.grid.da,r0,r1,np.array([.027]))
        self.assertGreater(volume[0],0.)
        self.assertTrue(np.all(radii<=self.blank))
        gram,_=self.grid.properties(radii)
        self.assertAlmostEqual(self.gram[0,0]-gram[0,0],DENSITY*volume[0],places=12)
        self.assertLess(gram[4,4]+gram[5,5],self.gram[4,4]+self.gram[5,5])

    def test_latch_potential_gradient_and_damping(self):
        d=np.array([.003,-.005,.012])
        v=np.array([.31,-.26,-.18])
        args=(.7,36000.,105.,14e-6,600.)
        force,u,dissipation=attach(d,v,*args)
        forward=attach(d+1e-7*v,v,*args)[1]
        backward=attach(d-1e-7*v,v,*args)[1]
        self.assertAlmostEqual((forward-backward)/(2e-7),-force @ v-dissipation,places=6)
        self.assertGreater(u,0.)

    def test_independent_spinning_multibody_and_closed_chain(self):
        rng=np.random.default_rng(314)
        q=rng.normal(0.,.13,NQ)
        q[WORK:WORK+3]=[.012,.003,HEIGHT-.002]
        q[WORK+6:]*=.008
        v=rng.normal(0.,.41,NQ)
        v[WORK+5]=68.
        checks=dynamic_audit(q,v,ANCHORS,self.gram,self.bend,1.)
        self.assertLess(checks["mass_abs"],1e-10)
        self.assertLess(checks["bias_abs"],5e-5)
        self.assertLess(checks["potential_abs_j"],1e-10)
        self.assertGreater(checks["smallest_mass_eigenvalue"],.002)
        closure=closure_audit(q,v,ANCHORS,self.gram,self.bend)
        self.assertLess(max(closure.values()),1e-9)

    def test_impulse_momentum_restitution_and_loss(self):
        q=np.zeros(NQ);q[WORK+2]=HEIGHT
        v=np.linspace(-.8,.6,NQ)
        mass=assemble(q,v,ANCHORS,self.gram,self.bend,1.)[0]
        j=np.zeros((2,NQ))
        j[0,2],j[0,WORK+1],j[1,5],j[1,WORK+5]=1.,-1.,1.,-1.
        check=impulse_audit(mass,j,v,.32)
        self.assertLess(max(check.values()),1e-10)

    def test_modes_require_every_station(self):
        report=eigen_report(Settings())
        self.assertGreaterEqual(report["open_unstable"],14)
        self.assertGreater(report["min_unstable_mode_actuation"],1e-4)
        self.assertGreater(report["min_unstable_pbh_singular"],1e-5)
        self.assertLess(report["sampled_max_real_per_s"],-.05)
        self.assertEqual(len(report["module_disabled_max_real_per_s"]),COUNT)
        self.assertTrue(all(x>.05 for x in report["module_disabled_max_real_per_s"].values()))


class CompleteCycle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.trial=simulate()
        cls.result=summarize(cls.trial)

    def test_guarded_cycle_and_physical_capture(self):
        r=self.result
        self.assertEqual(r["status"],"complete")
        self.assertEqual(r["cycles"],1)
        measured=[e["stage"] for e in r["events"] if e["stage"] in PHASES]
        self.assertEqual(measured,list(PHASES))
        self.assertEqual(sum(e["stage"]=="Insert transferred" for e in r["events"]),1)
        self.assertLess(r["max_grip_deflection_mm"],10.)
        self.assertGreater(r["min_link_clearance_mm"],5.)
        self.assertLess(r["max_unplanned_penetration_mm"],3.)
        self.assertLess(r["max_stroke_excess_mm"],4.)

    def test_machined_part_and_energy(self):
        run=self.trial
        r=self.result
        self.assertGreater(r["removed_cm3"],2000.)
        self.assertLess(r["contour_rms_mm"],3.)
        self.assertLess(r["roundness_rms_pv_mm"],1.5)
        self.assertLess(r["rpm_error_rms"],8.)
        self.assertLess(r["relative_rms_mm"],r["absolute_rms_mm"])
        self.assertLess(r["energy_balance_peak_j"],6.)
        initial=run["grid"].properties(run["blank"])[0]
        self.assertAlmostEqual(initial[0,0]-run["gram"][0,0],DENSITY*run["removed"],places=9)
        self.assertLess(r["polar_inertia_kg_m2"],initial[4,4]+initial[5,5])
        self.assertTrue(np.all(np.diff(run["telemetry"][:,SLICE["removed_cm3"]])>=0.))
        np.testing.assert_array_less(run["peak"][0],CAP.ravel()+1e-8)
        np.testing.assert_array_less(run["peak"][1],POWER_CAP.ravel()+1e-8)

    def test_replay_schema_and_archived_svg(self):
        data=case(self.trial,"Round-trip")
        self.assertEqual(len(data["telemetry"]),len(self.trial["frames"]))
        width=sum(block[0] for block in FRAME_LAYOUT)
        raw=np.frombuffer(base64.b64decode(data["frames"]),dtype="<i4").reshape(width,-1)
        reconstructed=np.cumsum(raw[:NQ],axis=1)/FRAME_LAYOUT[0][1]
        np.testing.assert_allclose(reconstructed[:,-1],self.trial["frames"][-1][0],atol=5.1e-6,rtol=0.)
        self.assertEqual(len(data["stock"]["x"])*len(data["stock"]["angle"]),self.trial["radii"].size)
        root=ElementTree.parse(ROOT/"animation.svg").getroot()
        self.assertGreater(len(root.findall(".//{*}animate")),18)
        self.assertLess((ROOT/"animation.svg").stat().st_size,250_000)
        results=json.loads((ROOT/"results.json").read_text())
        self.assertAlmostEqual(results["cycles"]["hierarchical"]["duration_s"],self.result["duration_s"],places=2)
        self.assertEqual(results["cycles"]["fault"]["status"],"complete")
        self.assertLess(results["cycles"]["fault"]["recovery_time_s"],2.)
        self.assertEqual(results["cycles"]["fault_central"]["status"],"slider stop overtravel")
        self.assertLess(results["convergence"]["rk4_half"]["profile_difference_rms_mm"],.3)
        self.assertLess(abs(results["cycles"]["hierarchical"]["contour_rms_mm"]-self.result["contour_rms_mm"]),.025)


if __name__ == "__main__":
    unittest.main()
