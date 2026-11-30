import unittest

import numpy as np
from numpy.testing import assert_allclose

from model import (DOWN, LIMITS, MODES, PARAMS, UP, actuator_command, cart_impulse,
                   energies, powers, rhs)


class NonlinearModelTests(unittest.TestCase):
    def test_same_unforced_endpoints(self):
        for mode in MODES:
            for state in (DOWN, UP):
                with self.subTest(mode=mode, angle=state[1]):
                    assert_allclose(rhs(state, [0, 0], mode), 0, atol=1e-14)

    def test_cartesian_energy_and_generalized_power(self):
        rng = np.random.default_rng(1130)
        p = PARAMS
        for mode in MODES:
            for _ in range(24):
                theta, v, omega = rng.uniform([-np.pi, -3, -7], [np.pi, 3, 7])
                s, ds = rng.uniform([-.15, -1.1], [.15, 1.1]) if mode != "fixed" else (0., 0.)
                state = np.array([0., theta, s, v, omega, ds])
                force = rng.uniform([-17, -7], [17, 7])
                if mode != "active":
                    force[1] = 0.
                kinetic = .5 * p.cart_mass * v**2
                gravity = p.first_moment * p.gravity
                for radius, radial_speed in ((p.length + s, ds), (-s, -ds)):
                    vx = v + radial_speed * np.sin(theta) + radius * omega * np.cos(theta)
                    vy = radial_speed * np.cos(theta) - radius * omega * np.sin(theta)
                    kinetic += .5 * p.slider_mass * (vx**2 + vy**2)
                    gravity += p.slider_mass * p.gravity * radius * np.cos(theta)
                assert_allclose(energies(state)[:2], [kinetic, gravity], atol=1e-14)
                direction = rhs(state, force, mode)
                eps = 1e-6
                rate = (energies(state + eps * direction) - energies(state - eps * direction)) / (2 * eps)
                port = powers(state, force)
                self.assertAlmostEqual(rate.sum(), port[0] + port[1] - port[2], places=7)

    def test_mode_equations_and_unpowered_radial_release(self):
        p = PARAMS
        state = np.array([.1, .4, .09, .3, -4., -.2])
        passive = rhs(state, [4., 5.], "passive")
        active = rhs(state, [4., 5.], "active")
        assert_allclose(active - passive, [0, 0, 0, 0, 0, 5 / (2 * p.slider_mass)])
        zero_radial = state.copy()
        zero_radial[[2, 5]] = 0
        fixed = rhs(zero_radial, [4., 0.], "fixed")
        unlocked = rhs(zero_radial, [4., 0.], "passive")
        self.assertEqual(fixed[5], 0.)
        assert_allclose(fixed[:5], unlocked[:5])
        self.assertGreater(unlocked[5], 0.)

    def test_actuator_force_and_power_envelope(self):
        state = UP.copy()
        assert_allclose(actuator_command(state, [90., -60.], "active"),
                        [LIMITS.cart_force, -LIMITS.radial_force])
        state[[3, 5]] = [3.1, -1.1]
        force = actuator_command(state, [90., -60.], "active")
        assert_allclose(force * state[[3, 5]], [LIMITS.cart_power, LIMITS.radial_power])
        force = actuator_command(state, [90., -60.], "passive")
        self.assertEqual(force[1], 0.)

    def test_cart_impulse_changes_only_cart_and_angular_momenta(self):
        state = np.array([.4, .8, .1, -.4, .7, .25])
        p = PARAMS
        delta = cart_impulse(state, .34) - state
        cross = p.first_moment * np.cos(state[1])
        inertia = p.slider_mass * ((p.length + state[2])**2 + state[2]**2)
        assert_allclose(delta[[0, 1, 2, 5]], 0)
        assert_allclose(np.array([[p.total_mass, cross], [cross, inertia]]) @ delta[[3, 4]],
                        [.34, 0.], atol=1e-14)


if __name__ == "__main__":
    unittest.main()
