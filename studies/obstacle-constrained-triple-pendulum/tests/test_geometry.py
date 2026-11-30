import unittest

import numpy as np
from scipy.integrate import solve_ivp

from triple_pendulum.geometry import SCENES, Scene, clearances, segment_distance
from triple_pendulum.model import Plant
from triple_pendulum.verify import POINTS, TO_BERNSTEIN, bernstein_steps, certify


class GeometryTests(unittest.TestCase):
    def test_segment_crossing_and_collinear_overlap(self):
        segment = [np.array(p, dtype=float) for p in ((0, 0), (1, 0))]
        for a, b in (((.5, -1), (.5, 1)), ((.4, 0), (.8, 0)), ((1, 0), (2, 0))):
            self.assertEqual(segment_distance(*segment, np.array(a), np.array(b)), 0.)
        self.assertAlmostEqual(segment_distance(*segment, np.array([2., 1.]), np.array([3., 1.])),
                               np.sqrt(2))

    def test_collision_with_segment_interior(self):
        p = Plant()
        scene = Scene("interior", ((-1, 1), (-1, 1)), ((.03, -.18, .025),))
        gap = clearances(p, scene, np.zeros(3))
        self.assertAlmostEqual(gap[4], -.007, places=10)
        self.assertGreater(gap[5], .1)

    def test_continuous_certificate_detects_between_sample_collision(self):
        p = Plant()
        scene = Scene("sweep", ((-1, 1), (-1, 1)), ((.22, 0., .04),))
        samples = np.zeros((8, 6))
        samples[:, 0] = 2 * np.pi * POINTS * (1 - POINTS)
        self.assertGreater(clearances(p, scene, samples[[0, -1], :3]).min(), 0.)
        self.assertLess(certify(p, scene, TO_BERNSTEIN @ samples)[0], 0.)

    def test_continuous_certificate_checks_overspeed_and_angle(self):
        p = Plant()
        scene = SCENES["open"]
        samples = np.zeros((8, 6))
        samples[:, 2] = 12 * POINTS * (1 - POINTS)
        samples[:, 5] = 108 * POINTS * (1 - POINTS)
        result = certify(p, scene, TO_BERNSTEIN @ samples)
        self.assertLess(result[2], 0.)
        self.assertLess(result[3], 0.)

    def test_bernstein_bounds_enclose_dense_output(self):
        p = Plant()
        x = np.array([.1, -.08, .2, 1., -.3, .4])
        result = solve_ivp(lambda t, z: p.rhs(z, .6), (0., .11), x, method="DOP853",
                           dense_output=True, rtol=1e-9, atol=1e-11)
        for start, stop, coefficients in zip(result.t, result.t[1:], bernstein_steps(result)):
            dense = result.sol(np.linspace(start, stop, 51)).T
            self.assertTrue(np.all(dense <= coefficients.max(axis=0) + 1e-10))
            self.assertTrue(np.all(dense >= coefficients.min(axis=0) - 1e-10))

    def test_all_presets_obstruct_both_rigid_rotations(self):
        for key, scene in SCENES.items():
            if key == "open":
                continue
            with self.subTest(scene=key):
                p = Plant()
                self.assertTrue(scene.endpoints_fit(p, 1))
                self.assertLess(np.max(clearances(
                    p, scene, np.array([[np.pi/2, 0, 0], [-np.pi/2, 0, 0]])
                ).min(axis=-1)), -.1)


if __name__ == "__main__":
    unittest.main()
