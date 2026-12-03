import json
from pathlib import Path
import unittest

import numpy as np

from model import Cable, SPAN, shape


class TightropeTests(unittest.TestCase):
    def test_cubic_partition_and_cell_crossing(self):
        h = .2
        for s in np.linspace(.23, 4.65, 75):
            _, b, first, second = shape(s, h)
            self.assertAlmostEqual(sum(b), 1.)
            self.assertAlmostEqual(sum(first), 0.)
            self.assertAlmostEqual(sum(second), 0.)
        nodes = np.cos(np.arange(25)*.13)
        linear = lambda x: shape(x, h)
        left, right = linear(2.6-1e-10), linear(2.6+1e-10)
        for i in range(1, 4):
            self.assertAlmostEqual(left[i]@nodes[left[0]], right[i]@nodes[right[0]], places=7)

    def test_discrete_power_identity(self):
        model = Cable(12)
        x = np.linspace(0., SPAN, 13)[1:-1]
        q = np.r_[np.c_[x, .009*np.sin(x), -.03*x*(5-x)].ravel(), 2.13, .05, -.02]
        v = np.random.default_rng(69).normal(size=len(q))*.057
        u = np.array([.13, -.18, .06])
        state = (0., 0., 0.)
        details = model.assemble(q, v, u, state, True)
        a, energy, heat = details[0], details[6], details[7]
        h = 1e-7
        plus = model.assemble(q+h*v, v+h*a, u, state, True)[6]
        minus = model.assemble(q-h*v, v-h*a, u, state, True)[6]
        self.assertAlmostEqual((plus-minus)/(2*h), u@v[-3:]-heat, places=5)
        self.assertTrue(np.isfinite(energy))

    def test_fine_mesh_audit(self):
        data = json.loads(Path("results.json").read_text())
        fine = data["scenarios"]["Fine-mesh verification"]
        self.assertGreater(fine["minimum_tension_n"], 50.)
        self.assertLess(fine["maximum_cable_strain"], .045)
        self.assertLess(abs(fine["energy_defect_j"]), 2e-5)
        self.assertLess(data["verification"]["spatial_refinement_final_position_difference_m"], .01)
