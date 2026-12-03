"""Fixed-base serial chains with uniform links and one base torque."""

import casadi as ca
import numpy as np

GRAVITY = 9.81
TORQUE_LIMIT = 5.0
POWER_LIMIT = 65.0
SPEED_LIMIT = 30.0
CLEARANCE = 0.012


class Chain:
    def __init__(self, count, length=None, mass=None):
        self.n = count
        self.length = np.asarray(length if length is not None else
                                 [.7, .5, .35, .28, .23][:count])
        self.mass = np.asarray(mass if mass is not None else
                               [.2, .15, .1, .08, .065][:count])
        if (count < 1 or self.length.shape != (count,) or self.mass.shape != (count,)
                or np.any(self.length <= 0) or np.any(self.mass <= 0)):
            raise ValueError("Each link must have a positive length and mass.")
        self.goal = np.r_[np.full(count, np.pi), np.zeros(count)]
        self.relation = np.eye(count) - np.eye(count, k=-1)
        self.damping = .001 * self.relation.T @ self.relation
        self.drive = np.eye(count)[0]
        self.limit = TORQUE_LIMIT
        h = np.tril(np.broadcast_to(self.length, (count, count))).copy()
        np.fill_diagonal(h, self.length / 2)
        self.first_moment = self.mass @ h
        self.gram = h.T @ (self.mass[:, None] * h) + np.diag(
            self.mass * self.length**2 / 12)
        q, v = ca.SX.sym("q", count), ca.SX.sym("v", count)
        torque = ca.SX.sym("torque")
        delta = ca.repmat(q, 1, count) - ca.repmat(q.T, count, 1)
        matrix = self.gram * ca.cos(delta)
        kinetic = ca.dot(v, matrix @ v) / 2
        potential = GRAVITY * ca.dot(self.first_moment, 1 - ca.cos(q))
        inertia = ca.jacobian(ca.gradient(kinetic, v), q) @ v - ca.gradient(kinetic, q)
        state = ca.vertcat(q, v)
        acceleration = ca.solve(
            matrix, self.drive * torque - inertia - ca.gradient(potential, q)
            - self.damping @ v)
        rhs = ca.vertcat(v, acceleration)
        self.f = ca.Function("chain_rhs", [state, torque], [rhs])
        self.jac = ca.Function("chain_jac", [state, torque],
                               [ca.jacobian(rhs, state), ca.jacobian(rhs, torque)])

    def matrix(self, z):
        q = z[:self.n]
        return self.gram * np.cos(q[:, None] - q)

    def rhs(self, z, torque):
        q, v = np.split(z, 2)
        inertia = (self.gram * np.sin(q[:, None] - q)) @ (v * v)
        force = self.drive * torque - inertia - GRAVITY * self.first_moment * np.sin(q)
        return np.r_[v, np.linalg.solve(self.matrix(z), force - self.damping @ v)]

    def energy(self, z):
        q, v = np.split(z, 2)
        return .5 * v @ self.matrix(z) @ v + GRAVITY * self.first_moment @ (1 - np.cos(q))

    def loss(self, z):
        v = z[self.n:]
        return v @ self.damping @ v

    def points(self, q):
        edges = self.length[:, None] * np.c_[np.sin(q), -np.cos(q)]
        return np.vstack([np.zeros(2), np.cumsum(edges, axis=0)])

    def diagnostics(self):
        matrix = self.matrix(self.goal)
        # Symmetric eigenproblem in energy-normalized coordinates.
        from scipy.linalg import eigh
        curvature = np.diag(GRAVITY * self.first_moment)
        growth_squared, modes = eigh(curvature, matrix)
        drive = modes.T @ self.drive
        return {
            "mass_condition": float(np.linalg.cond(matrix)),
            "undamped_growth_rates": np.sqrt(growth_squared).tolist(),
            "modal_torque": drive.tolist(),
            "min_modal_torque": float(np.min(abs(drive))),
        }


def segment_clearance(points):
    """Minimum centerline distance over all pairs lacking a shared joint."""
    points = np.asarray(points, dtype=float)
    first, second = np.triu_indices(len(points) - 1, 2)
    if not len(first):
        return np.inf
    a, b, c, d = points[first], points[first + 1], points[second], points[second + 1]
    ab, cd = b - a, d - c

    def cross(u, v):
        return u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]

    den = cross(ab, cd)
    nonparallel = np.abs(den) > 1e-14
    num_t, num_u = cross(c - a, cd), cross(c - a, ab)
    t = np.divide(num_t, den, out=np.full_like(den, -1.), where=nonparallel)
    u = np.divide(num_u, den, out=np.full_like(den, -1.), where=nonparallel)
    if np.any((0 <= t) & (t <= 1) & (0 <= u) & (u <= 1)):
        return 0.

    def distance(p, origin, direction):
        s = np.clip(np.sum((p - origin) * direction, axis=1)
                    / np.sum(direction**2, axis=1), 0, 1)
        return np.linalg.norm(p - origin - direction * s[:, None], axis=1)

    return float(np.min([distance(a, c, cd), distance(b, c, cd),
                         distance(c, a, ab), distance(d, a, ab)]))
