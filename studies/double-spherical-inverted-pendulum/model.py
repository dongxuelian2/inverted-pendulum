"""Constrained Cartesian dynamics of two distributed-mass spherical links."""

from dataclasses import dataclass

import casadi as ca
import numpy as np

UP = np.array([0., 0., 1.])
FORCE_LIMIT = 30.


@dataclass(frozen=True)
class Plant:
    length: tuple = (.52, .37)
    mass: tuple = (.23, .17)
    cart_mass: float = .74
    gravity: float = 9.81
    cart_drag: float = .09
    link_drag: float = .002
    inertia_scale: tuple = (1., 1.)

    @property
    def coefficients(self):
        a, b = self.length
        m, n = self.mass
        h = np.array([[a/2, 0.], [a, b/2]])
        gram = h.T @ (np.array(self.mass)[:, None]*h)
        gram += np.diag(np.array(self.mass)*np.asarray(self.length)**2
                        * np.asarray(self.inertia_scale)/12)
        moment = np.array(self.mass) @ h
        return gram, moment, self.cart_mass + m + n

    @property
    def mass_matrix(self):
        gram, moment, total = self.coefficients
        matrix = np.zeros((8, 8))
        matrix[:2, :2] = total*np.eye(2)
        matrix[2:, 2:] = np.kron(gram, np.eye(3))
        for i, p in enumerate(moment):
            start = 2 + 3*i
            matrix[:2, start:start+2] = p*np.eye(2)
            matrix[start:start+2, :2] = p*np.eye(2)
        return matrix

    @property
    def damping(self):
        matrix = np.zeros((8, 8))
        matrix[:2, :2] = self.cart_drag*np.eye(2)
        matrix[2:, 2:] = self.link_drag*np.kron([[2., -1.], [-1., 1.]], np.eye(3))
        return matrix

    @property
    def gradient(self):
        return np.r_[np.zeros(2), np.kron(self.gravity*self.coefficients[1], UP)]

    def prepare(self):
        return CartesianDynamics(self)

    def points(self, state):
        q = state[:8]
        edges = np.asarray(self.length)[:, None]*q[2:].reshape(2, 3)
        return np.r_[q[:2], 0.] + np.vstack([np.zeros(3), np.cumsum(edges, axis=0)])


class CartesianDynamics:
    def __init__(self, plant):
        self.matrix = plant.mass_matrix
        self.inverse = np.linalg.inv(self.matrix)
        self.gradient = plant.gradient
        self.damping = plant.damping

    @staticmethod
    def constraints(q):
        jac = np.zeros((2, 8))
        jac[0, 2:5] = q[2:5]
        jac[1, 5:8] = q[5:8]
        return jac

    def rhs(self, state, force):
        q, v = np.split(state, 2)
        jac = self.constraints(q)
        free = self.inverse @ (np.r_[force, np.zeros(6)] - self.gradient - self.damping@v)
        curvature = np.sum(v[2:].reshape(2, 3)**2, axis=1)
        reaction = np.linalg.solve(jac@self.inverse@jac.T, -curvature - jac@free)
        return np.r_[v, free + self.inverse@jac.T@reaction]

    def energy(self, state):
        q, v = np.split(state, 2)
        return np.array([.5*v@self.matrix@v, self.gradient@q])

    def impulse(self, state, impulse):
        jac = self.constraints(state[:8])
        free = self.inverse @ impulse
        correction = np.linalg.solve(jac@self.inverse@jac.T, -jac@free)
        return state + np.r_[np.zeros(8), free + self.inverse@jac.T@correction]

    def momentum(self, state):
        return (self.matrix @ state[8:])[:2]


def chart_to_cartesian(state):
    q, v = np.split(state, 2)
    theta, phi = q[2::2], q[3::2]
    dtheta, dphi = v[2::2], v[3::2]
    s, c, h, k = np.sin(theta), np.cos(theta), np.sin(phi), np.cos(phi)
    directions = np.c_[s*k, h, c*k]
    rates = np.c_[c*k*dtheta-s*h*dphi, k*dphi, -s*k*dtheta-c*h*dphi]
    return np.r_[q[:2], directions.ravel(), v[:2], rates.ravel()]


def cartesian_to_chart(state, target):
    q, v = np.split(state, 2)
    x, y, z = q[2:].reshape(2, 3).T
    dx, dy, dz = v[2:].reshape(2, 3).T
    theta = np.arctan2(x, z)
    theta += 2*np.pi*np.round((target[2:6:2]-theta)/(2*np.pi))
    projected = np.hypot(x, z)
    phi = np.arctan2(y, projected)
    return np.r_[q[:2], np.c_[theta, phi].ravel(), v[:2],
                 np.c_[(z*dx-x*dz)/projected**2, dy/projected].ravel()]


def chart_model(plant):
    q, v, u = ca.SX.sym("q", 6), ca.SX.sym("v", 6), ca.SX.sym("u", 2)
    vectors = []
    for i in (2, 4):
        theta, phi = q[i], q[i+1]
        vectors.append(ca.vertcat(ca.sin(theta)*ca.cos(phi), ca.sin(phi),
                                  ca.cos(theta)*ca.cos(phi)))
    position = ca.vertcat(q[:2], *vectors)
    jac = ca.jacobian(position, q)
    rate = jac@v
    mass = ca.DM(plant.mass_matrix)
    matrix = jac.T@mass@jac
    bias = jac.T@mass@(ca.jacobian(rate, q)@v)
    gradient = jac.T@(ca.DM(plant.gradient) + ca.DM(plant.damping)@rate)
    acceleration = ca.solve(matrix, ca.vertcat(u, ca.SX.zeros(4)) - bias - gradient)
    state = ca.vertcat(q, v)
    rhs = ca.vertcat(v, acceleration)
    return (ca.Function("chart_rhs", [state, u], [rhs]),
            ca.Function("chart_jac", [state, u], [ca.jacobian(rhs, state),
                                                  ca.jacobian(rhs, u)]))
