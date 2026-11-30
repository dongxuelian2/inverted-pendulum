"""Rigid-body model in unwrapped relative joint coordinates, in SI units."""

from dataclasses import dataclass

import numpy as np

SUM = np.tril(np.ones((3, 3)))
DRIVE = np.array([1., 0., 0.])
DOWN = np.zeros(6)
UP = np.array([np.pi, 0., 0., 0., 0., 0.])


@dataclass(frozen=True)
class Plant:
    lengths: tuple = (.36, .30, .24)
    masses: tuple = (.65, .42, .27)
    damping: tuple = (.025, .014, .008)
    radius: float = .012
    gravity: float = 9.81

    def __post_init__(self):
        if any(np.shape(values) != (3,) for values in
               (self.lengths, self.masses, self.damping)):
            raise ValueError("Expected three lengths, masses, and damping coefficients")
        values = np.r_[self.lengths, self.masses, self.damping, self.radius, self.gravity]
        if (not np.isfinite(values).all() or np.min(values[:6]) <= 0
                or np.min(values[6:9]) < 0 or np.min(values[9:]) <= 0):
            raise ValueError("Invalid physical parameters")

        # h[k,i] is the length of link i included in the position of COM k.
        lengths, masses = np.asarray(self.lengths), np.asarray(self.masses)
        h = (SUM - .5 * np.eye(3)) * lengths
        inertia = masses * lengths**2 / 12.
        object.__setattr__(self, "_coupling", h.T @ (masses[:, None] * h) + np.diag(inertia))
        object.__setattr__(self, "_gravity", self.gravity * (masses @ h))

    def terms(self, q, v):
        """Return M, Coriolis/centrifugal vector, and potential gradient."""
        theta, omega = q @ SUM.T, v @ SUM.T
        delta = theta[..., :, None] - theta[..., None, :]
        mass = SUM.T @ (self._coupling * np.cos(delta)) @ SUM
        velocity = np.sum(self._coupling * np.sin(delta) * omega[..., None, :]**2,
                          axis=-1) @ SUM
        gravity = (self._gravity * np.sin(theta)) @ SUM
        return mass, velocity, gravity

    def rhs(self, state, torque):
        v = state[..., 3:]
        mass, velocity, gravity = self.terms(state[..., :3], v)
        force = np.asarray(torque)[..., None] * DRIVE - velocity - gravity - v * self.damping
        acceleration = np.linalg.solve(mass, force[..., None])[..., 0]
        return np.concatenate((np.broadcast_to(v, acceleration.shape), acceleration), axis=-1)

    def joints(self, q):
        theta = q @ SUM.T
        links = np.stack((np.sin(theta), -np.cos(theta)), axis=-1)
        points = np.cumsum(links * np.asarray(self.lengths)[:, None], axis=-2)
        return np.concatenate((np.zeros_like(points[..., :1, :]), points), axis=-2)

    def energy(self, state):
        """Kinetic and gravitational energy, with V=0 in the hanging state."""
        q, v = state[..., :3], state[..., 3:]
        mass, _, _ = self.terms(q, v)
        kinetic = .5 * np.sum(v * (mass @ v[..., None])[..., 0], axis=-1)
        potential = (1. - np.cos(q @ SUM.T)) @ self._gravity
        return kinetic, potential

    def linearize(self, state, torque):
        """Complex-step derivative of the analytic dynamics, including the linear solve."""
        variables = np.r_[state, torque] + 1e-25j * np.eye(7)
        derivative = self.rhs(variables[:, :6], variables[:, 6]).imag.T / 1e-25
        return derivative[:, :6], derivative[:, 6:]


def rk4(plant, x, u0, u1, h, substeps=1):
    """Integrate a linearly interpolated input over one interval, batched over states."""
    dt = h / substeps
    for k in range(substeps):
        left = u0 + (u1 - u0) * (k / substeps)
        mid = u0 + (u1 - u0) * ((k + .5) / substeps)
        right = u0 + (u1 - u0) * ((k + 1.) / substeps)
        a = plant.rhs(x, left)
        b = plant.rhs(x + .5 * dt * a, mid)
        c = plant.rhs(x + .5 * dt * b, mid)
        d = plant.rhs(x + dt * c, right)
        x = x + dt / 6 * (a + 2 * b + 2 * c + d)
    return x
