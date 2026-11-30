import unittest

import numpy as np
from scipy.integrate import solve_ivp

from triple_pendulum.model import DOWN, DRIVE, UP, Plant, rk4
from triple_pendulum.control import upright_gain


def cartesian_inverse_dynamics(plant, q, v, a):
    """Evaluate COM accelerations and virtual work in Cartesian coordinates."""
    theta = np.cumsum(q)
    omega = np.cumsum(v)
    alpha = np.cumsum(a)
    tangent = np.column_stack((np.cos(theta), np.sin(theta)))
    radial = np.column_stack((np.sin(theta), -np.cos(theta)))
    wrench = np.zeros(3)
    for k, (length, mass) in enumerate(zip(plant.lengths, plant.masses)):
        distances = np.array((*plant.lengths[:k], length / 2))
        terms = distances[:, None] * tangent[:k + 1]
        acceleration = alpha[:k + 1] @ terms - (
            omega[:k + 1]**2 * distances) @ radial[:k + 1]
        force = mass * (acceleration + [0, plant.gravity])
        jacobian = np.cumsum(terms[::-1], axis=0)[::-1]
        spin_torque = mass * length**2 / 12 * alpha[k]
        wrench[:k + 1] += jacobian @ force + spin_torque
    return wrench + v * plant.damping


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.plant = Plant()

    def test_equilibria_and_mass_matrix(self):
        for state in (DOWN, UP, -UP):
            np.testing.assert_allclose(self.plant.rhs(state, 0.), 0, atol=2e-12)
        rng = np.random.default_rng(1729)
        q, v = rng.normal(size=(2, 40, 3))
        mass, _, _ = self.plant.terms(q, v)
        np.testing.assert_allclose(mass, mass.swapaxes(-2, -1), atol=1e-15)
        self.assertGreater(np.linalg.eigvalsh(mass).min(), 0.)

    def test_cartesian_inverse_dynamics_and_single_actuator(self):
        for x in np.random.default_rng(37).normal(size=(30, 6)):
            for torque in (-3.2, 0., 5.):
                derivative = self.plant.rhs(x, torque)
                residual = cartesian_inverse_dynamics(self.plant, x[:3], x[3:], derivative[3:])
                np.testing.assert_allclose(residual, DRIVE * torque, atol=2e-12)

    def test_power_balance_with_input_and_joint_damping(self):
        x0 = np.array([.5, -.6, .4, -.3, .2, -.6])

        def rhs(t, x):
            torque = np.cos(3 * t)
            power = torque * x[3] - np.dot(self.plant.damping, x[3:6]**2)
            return np.r_[self.plant.rhs(x[:6], torque), power]

        result = solve_ivp(rhs, (0., 1.4), np.r_[x0, 0.], method="DOP853",
                           rtol=1e-11, atol=1e-12)
        states = result.y[:6].T
        energy = np.sum(self.plant.energy(states), axis=0)
        np.testing.assert_allclose(energy - energy[0], result.y[6], atol=3e-10)

    def test_rk4_converges_under_step_refinement(self):
        x = np.array([.7, -.2, .3, .6, -.4, .2])
        dt = .1
        exact = solve_ivp(lambda t, z: self.plant.rhs(z, 1 - 2*t/dt), (0, dt), x,
                          method="DOP853", rtol=2e-13, atol=2e-14).y[:, -1]
        errors = [np.linalg.norm(rk4(self.plant, x, 1., -1., dt, n) - exact)
                  for n in (4, 8, 16)]
        self.assertGreater(errors[0] / errors[1], 12)
        self.assertGreater(errors[1] / errors[2], 12)

    def test_sampled_upright_linearization_is_stabilizable(self):
        a, b, gain, _ = upright_gain(self.plant, UP)
        controllability = np.column_stack([np.linalg.matrix_power(a, k) @ b for k in range(6)])
        self.assertEqual(np.linalg.matrix_rank(controllability), 6)
        self.assertGreater(max(abs(np.linalg.eigvals(a))), 1.)
        self.assertLess(max(abs(np.linalg.eigvals(a - b @ gain[None, :]))), .96)


if __name__ == "__main__":
    unittest.main()
