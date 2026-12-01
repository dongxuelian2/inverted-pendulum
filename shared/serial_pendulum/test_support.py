"""Shared model and closed-loop acceptance checks for the three studies."""
import unittest
import numpy as np
from .model import Plant
from .control import plan, rollout


def suite(order):
    class SerialTests(unittest.TestCase):
        def test_equilibria_mass_and_power(self):
            rng = np.random.default_rng(11)
            for cart in (False, True):
                p = Plant(order, cart)
                np.testing.assert_allclose(p.rhs(p.goal*0, 0), 0, atol=1e-10)
                np.testing.assert_allclose(p.rhs(p.goal, 0), 0, atol=1e-10)
                A, B = map(np.asarray, p.jac(p.goal, 0))
                C = np.hstack([np.linalg.matrix_power(A, i)@B for i in range(2*p.d)])
                self.assertEqual(np.linalg.matrix_rank(C), 2*p.d)
                for _ in range(8):
                    z = rng.uniform(-1, 1, 2*p.d)
                    M = np.asarray(p.matrix(z))
                    np.testing.assert_allclose(M, M.T, atol=1e-12)
                    self.assertGreater(np.min(np.linalg.eigvalsh(M)), 0)
                    f = p.rhs(z, .4)
                    numerical = (float(p.energy(z+1e-6*f))-float(p.energy(z-1e-6*f)))/2e-6
                    self.assertAlmostEqual(numerical, .4*z[p.d]-float(p.loss(z)), places=6)

        def test_independent_swing_up_and_disturbance(self):
            for cart in (False, True):
                with self.subTest(cart=cart):
                    p = Plant(order, cart)
                    X, U = plan(p)
                    np.testing.assert_allclose(X[:, 0], 0, atol=1e-8)
                    np.testing.assert_allclose(X[:, -1], p.goal, atol=1e-8)
                    for kick in (0., .001):
                        _, _, _, metrics = rollout(p, X, U, 4., kick=kick)
                        self.assertTrue(metrics["passed"], metrics)
                        self.assertLessEqual(metrics["peak_input"], p.limit+1e-9)
                    _, _, _, fine = rollout(p, X, U, 4., kick=.001, rtol=1e-11)
                    self.assertTrue(fine["passed"], fine)
                    self.assertAlmostEqual(fine["absolute_work"], metrics["absolute_work"], places=2)

    SerialTests.__name__ = f"Order{order}Tests"
    return SerialTests
