"""Nonlinear dynamics of a cart with two linked axial sliders."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Parameters:
    cart_mass: float = 1.0
    slider_mass: float = 0.2
    length: float = 0.50
    gravity: float = 9.81
    stiffness: float = 45.0
    cart_drag: float = 0.10
    pivot_drag: float = 0.012
    radial_drag: float = 0.30

    @property
    def total_mass(self):
        return self.cart_mass + 2 * self.slider_mass

    @property
    def first_moment(self):
        return self.slider_mass * self.length


@dataclass(frozen=True)
class Limits:
    travel: float = 0.88
    speed: float = 3.30
    radial_travel: float = 0.16
    radial_speed: float = 1.15
    cart_force: float = 18.0
    radial_force: float = 7.5
    cart_power: float = 31.0
    radial_power: float = 4.0


PARAMS = Parameters()
NO_SPRING = Parameters(stiffness=0.)
LIMITS = Limits()
MODES = ("fixed", "passive", "active")
DOWN = np.array([0., np.pi, 0., 0., 0., 0.])
UP = np.zeros(6)


def dynamics(state, force, mode, p=PARAMS, sin=np.sin, cos=np.cos):
    """Return derivatives in order x, theta, s, cart speed, omega, radial speed.

    Scalar operations also support the symbolic expressions used by the solver.
    """
    _, theta, s, v, omega, radial_speed = state
    cart_force, radial_force = force
    if mode == "fixed":
        s = radial_speed = 0
    m = p.slider_mass
    h = p.first_moment
    length = p.length + s
    inertia = m * (length**2 + s**2)
    inertia_derivative = 2 * m * (length + s)
    cross = h * cos(theta)
    horizontal = cart_force - p.cart_drag * v + h * sin(theta) * omega**2
    angular = (h * p.gravity * sin(theta) - p.pivot_drag * omega
               - inertia_derivative * radial_speed * omega)
    determinant = p.total_mass * inertia - cross**2
    acceleration = (inertia * horizontal - cross * angular) / determinant
    angular_acceleration = (p.total_mass * angular - cross * horizontal) / determinant
    if mode == "fixed":
        radial_acceleration = 0
    else:
        radial_load = radial_force if mode == "active" else 0
        radial_acceleration = (radial_load + 0.5 * inertia_derivative * omega**2
                               - p.stiffness * s - p.radial_drag * radial_speed) / (2 * m)
    return v, omega, radial_speed, acceleration, angular_acceleration, radial_acceleration


def rhs(state, force, mode, p=PARAMS):
    return np.asarray(dynamics(state, force, mode, p))


def energies(state, p=PARAMS):
    """Kinetic, gravitational (zero at hanging rest), and spring energies."""
    _, theta, s, v, omega, radial_speed = state
    m = p.slider_mass
    kinetic = (0.5 * p.total_mass * v**2 + p.first_moment * np.cos(theta) * v * omega
               + 0.5 * m * ((p.length + s)**2 + s**2) * omega**2 + m * radial_speed**2)
    gravity = p.first_moment * p.gravity * (1 + np.cos(theta))
    return np.array([kinetic, gravity, 0.5 * p.stiffness * s**2])


def powers(state, force, p=PARAMS):
    """Signed mechanical power at each motor and positive dissipated power."""
    _, _, _, v, omega, radial_speed = state
    cart_force, radial_force = force
    loss = p.cart_drag * v**2 + p.pivot_drag * omega**2 + p.radial_drag * radial_speed**2
    return np.array([cart_force * v, radial_force * radial_speed, loss])


def rk4(state, force, mode, step, p=PARAMS, bounded=False):
    def derivative(z):
        applied = actuator_command(z, force, mode) if bounded else force
        return rhs(z, applied, mode, p)

    k1 = derivative(state)
    k2 = derivative(state + 0.5 * step * k1)
    k3 = derivative(state + 0.5 * step * k2)
    k4 = derivative(state + step * k3)
    return state + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def actuator_command(state, requested, mode, limits=LIMITS):
    """Project commands onto the instantaneous symmetric force/power limits."""
    velocities = np.abs(state[[3, 5]])
    maximum_force = np.array([limits.cart_force, limits.radial_force])
    maximum_power = np.array([limits.cart_power, limits.radial_power])
    bound = maximum_power / np.maximum(velocities, maximum_power / maximum_force)
    force = np.clip(requested, -bound, bound)
    if mode != "active":
        force[1] = 0
    return force


def cart_impulse(state, impulse, p=PARAMS):
    """Apply a horizontal impulse to the cart through the inertia matrix."""
    _, theta, s, _, _, _ = state
    moment = p.slider_mass * ((p.length + s)**2 + s**2)
    cross = p.first_moment * np.cos(theta)
    determinant = p.total_mass * moment - cross**2
    result = state.copy()
    result[3] += moment * impulse / determinant
    result[4] -= cross * impulse / determinant
    return result
