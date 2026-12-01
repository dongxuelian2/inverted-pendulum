"""Geometrically exact planar inextensible beam with a passive base hinge."""

from dataclasses import dataclass
from functools import cached_property

import numpy as np
from numpy.polynomial.legendre import leggauss


@dataclass(frozen=True)
class Beam:
    modes: int = 3
    stiffness: float = .18
    length: float = .65
    mass: float = .24
    cart_mass: float = .72
    radius: float = .004
    cart_drag: float = .11
    damping_time: float = .003
    quadrature: int = 12
    gravity: float = 9.81

    @property
    def dofs(self):
        return self.modes + 2

    @cached_property
    def wave_numbers(self):
        return np.arange(self.modes + 1) * np.pi / self.length

    @cached_property
    def elastic(self):
        return np.diag(np.r_[0., self.stiffness * self.length / 2 * self.wave_numbers**2])

    @cached_property
    def damping(self):
        full = np.diag(np.r_[self.cart_drag, np.zeros(self.modes+1)])
        return full + self.damping_time * self.elastic

    @cached_property
    def gauss(self):
        nodes, weights = leggauss(self.quadrature)
        return (1 + nodes)/2, weights/2

    @cached_property
    def mass_grid(self):
        nodes, weights = self.gauss
        s = self.length * nodes
        return s, self.mass * weights, self.integration_grid(s)

    def integration_grid(self, s):
        nodes, weights = self.gauss
        return np.cos(s[:, None, None] * nodes[None, :, None] * self.wave_numbers), s[:, None]*weights

    def kinematics(self, q, v):
        _, _, (basis, weights) = self.mass_grid
        theta = basis @ q[1:]
        omega = basis @ v[1:]
        tangent = np.stack((np.sin(theta), np.cos(theta)), axis=-1)
        normal = np.stack((np.cos(theta), -np.sin(theta)), axis=-1)
        position = np.einsum("sq,sqd->sd", weights, tangent)
        position[:, 0] += q[0]
        jac = np.einsum("sq,sqd,sqk->sdk", weights, normal, basis)
        jac = np.concatenate((np.broadcast_to([1., 0.], (len(position), 2))[:, :, None], jac), axis=2)
        convection = -np.einsum("sq,sqd,sq->sd", weights, tangent, omega**2)
        return position, jac, convection

    def terms(self, q, v):
        _, jac, convection = self.kinematics(q, v)
        mass = self.mass_grid[1]
        inertia = np.einsum("s,sdi,sdj->ij", mass, jac, jac)
        inertia[0, 0] += self.cart_mass
        convection[:, 1] += self.gravity
        bias = np.einsum("s,sdi,sd->i", mass, jac, convection)
        return inertia, bias + self.elastic @ q + self.damping @ v

    def rhs(self, z, force):
        q, v = np.split(z, 2)
        inertia, bias = self.terms(q, v)
        bias[0] -= force
        return np.r_[v, np.linalg.solve(inertia, -bias)]

    def energy(self, q, v):
        position, jac, _ = self.kinematics(q, v)
        speed = jac @ v
        weights = self.mass_grid[1]
        kinetic = .5 * (np.einsum("s,sd,sd->", weights, speed, speed) + self.cart_mass*v[0]**2)
        gravitational = self.gravity * weights @ position[:, 1]
        bending = .5 * q @ self.elastic @ q
        return np.array([kinetic, gravitational, bending])

    def shape(self, q, s):
        basis, weights = self.integration_grid(np.asarray(s))
        angle = basis @ q[1:]
        return np.stack((q[0]+(weights*np.sin(angle)).sum(axis=1), (weights*np.cos(angle)).sum(axis=1)), axis=1)

    def samples(self, state, force, sections=81):
        q, v = np.split(state, 2)
        s = np.linspace(0, self.length, sections)
        dphi = -self.wave_numbers * np.sin(np.outer(s, self.wave_numbers))
        curvature = dphi @ q[1:]
        moment = self.stiffness * (curvature + self.damping_time * (dphi @ v[1:]))
        _, jac, c = self.kinematics(q, v)
        c += jac @ self.rhs(state, force)[self.dofs:]
        c[:, 1] += self.gravity
        pin_force = self.mass_grid[1] @ c
        return self.shape(q, s), curvature, moment, pin_force

    def endpoint(self, upright):
        state = np.zeros(2 * self.dofs)
        state[1] = 0. if upright else np.pi
        return state

    def linear_frequency(self, upright=False):
        state = self.endpoint(upright)
        q, v = np.split(state, 2)
        inertia, _ = self.terms(q, v)
        from scipy.linalg import eigvalsh
        phi, weights = self.mass_grid[2]
        rigid_sign = 1 if upright else -1
        gravity = -rigid_sign*self.gravity*np.einsum("s,sj,sjk,sjl->kl", self.mass_grid[1], weights, phi, phi)
        # Constrain cart translation for this diagnostic.
        eigenvalues = eigvalsh(self.elastic[1:, 1:] + gravity, inertia[1:, 1:])
        return np.sqrt(eigenvalues.astype(complex)) / (2*np.pi)
