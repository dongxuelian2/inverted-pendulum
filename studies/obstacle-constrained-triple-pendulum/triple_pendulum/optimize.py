"""Bounded nonlinear trajectory optimization with sparse local derivatives."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import Bounds, minimize

from .geometry import clearances
from .model import DOWN, UP, rk4

STATE_SCALE = np.array([1., 1., 1., 8., 8., 8.])
CLEARANCE_BUFFER = .006
ANGLE_RESERVE = .015
SPEED_RESERVE = .35
SUBNODES = np.array([.25, .50, .75])[:, None]


@dataclass
class Plan:
    time: np.ndarray
    state: np.ndarray
    torque: np.ndarray
    method: str
    iterations: int
    defect: float
    slack: float
    converged: bool
    message: str


class Transcription:
    """Two-endpoint interval functions and their assembled nonlinear program."""

    def __init__(self, plant, scene, intervals, direction, method, substeps=4, *, coarse_path=False):
        self.plant, self.scene = plant, scene
        self.n, self.h = intervals, scene.duration / intervals
        self.method, self.substeps = method, substeps
        self.probes = SUBNODES[1:2] if coarse_path else SUBNODES
        self.speed_reserve = .20 if coarse_path else SPEED_RESERVE
        self.target = direction * UP
        self.scale = np.r_[STATE_SCALE, scene.torque_max]
        self.time = np.linspace(0., scene.duration, intervals + 1)
        max_values = np.r_[np.asarray(scene.angle_max) - ANGLE_RESERVE,
                           np.asarray(scene.speed_max) - self.speed_reserve,
                           .97 * scene.torque_max] / self.scale
        if np.min(max_values) <= 0:
            raise ValueError("Limits are smaller than the planning reserves")
        lower = np.tile(-max_values, (intervals + 1, 1))
        upper = np.tile(max_values, (intervals + 1, 1))
        lower[0] = upper[0] = 0.
        lower[-1] = upper[-1] = np.r_[self.target, 0.] / self.scale
        self.bounds = Bounds(lower.ravel(), upper.ravel())
        self._cached_z = None

    def midpoint(self, left, right):
        a, b = left[..., :6], right[..., :6]
        fa = self.plant.rhs(a, left[..., 6])
        fb = self.plant.rhs(b, right[..., 6])
        mid = (a + b) / 2 + self.h / 8 * (fa - fb)
        return mid, fa, fb

    def interval_defect(self, left, right):
        a, b = left[..., :6], right[..., :6]
        u, v = left[..., 6], right[..., 6]
        if self.method == "shooting":
            predicted = rk4(self.plant, a, u, v, self.h, self.substeps)
        else:
            mid, fa, fb = self.midpoint(left, right)
            predicted = a + self.h / 6 * (fa + 4 * self.plant.rhs(mid, (u + v) / 2) + fb)
        return (b - predicted) / STATE_SCALE

    def subnodes(self, left, right):
        a, b = left[..., None, :6], right[..., None, :6]
        fa = self.plant.rhs(left[..., :6], left[..., 6])[..., None, :]
        fb = self.plant.rhs(right[..., :6], right[..., 6])[..., None, :]
        s = self.probes
        return (1 + 2 * s) * (1 - s)**2 * a + s**2 * (3 - 2 * s) * b + (
            self.h * s * (1 - s) * ((1 - s) * fa - s * fb))

    def path(self, state, midpoint=False):
        gaps = clearances(self.plant, self.scene, state[..., :3])
        geometry = 5 * (gaps - CLEARANCE_BUFFER)
        if not midpoint:
            return geometry
        angle = self.scene.angle_max - np.abs(state[..., :3]) - ANGLE_RESERVE
        speed = (self.scene.speed_max - np.abs(state[..., 3:]) - self.speed_reserve) / 8
        return np.concatenate((geometry, angle, speed), axis=-1)

    def evaluate(self, z):
        if self._cached_z is None or not np.array_equal(z, self._cached_z):
            self._cached_z = z.copy()
            nodes = z.reshape(-1, 7) * self.scale
            self._defect = self.interval_defect(nodes[:-1], nodes[1:]).ravel()
            inner = self.subnodes(nodes[:-1], nodes[1:])
            self._path = np.r_[self.path(nodes[1:-1, :6]).ravel(), self.path(inner, True).ravel()]
        return self._defect, self._path

    def block_matrix(self, left, right):
        n, rows, columns = left.shape
        result = np.zeros((n * rows, (n + 1) * columns))
        i = np.arange(n)[:, None, None]
        r = i * rows + np.arange(rows)[None, :, None]
        c = i * columns + np.arange(columns)[None, None, :]
        result[r, c] = left
        result[r, c + columns] = right
        return result

    def defect_jac(self, z):
        nodes = z.reshape(-1, 7) * self.scale
        steps = np.eye(7) * (1e-25j * self.scale)
        left, right = nodes[:-1, None, :], nodes[1:, None, :]
        dl = self.interval_defect(left + steps, right).imag / 1e-25
        dr = self.interval_defect(left, right + steps).imag / 1e-25
        return self.block_matrix(dl.swapaxes(1, 2), dr.swapaxes(1, 2))

    def path_jac(self, z):
        nodes = z.reshape(-1, 7) * self.scale
        steps = np.eye(7) * (1e-6 * self.scale)
        left, right = nodes[:-1, None, :], nodes[1:, None, :]

        def in_interval(a, b):
            return self.path(self.subnodes(a, b), True).reshape(self.n, 7, -1)

        dl = (in_interval(left + steps, right) - in_interval(left - steps, right)) / 2e-6
        dr = (in_interval(left, right + steps) - in_interval(left, right - steps)) / 2e-6
        interior = self.block_matrix(dl.swapaxes(1, 2), dr.swapaxes(1, 2))
        inner = nodes[1:-1, None, :6]
        dn = (self.path(inner + steps[:, :6]) - self.path(inner - steps[:, :6])) / 2e-6
        n, _, rows = dn.shape
        at_nodes = np.zeros((n * rows, (self.n + 1) * 7))
        i = np.arange(n)[:, None, None]
        at_nodes[i * rows + np.arange(rows)[None, :, None],
                 (i + 1) * 7 + np.arange(7)[None, None, :]] = dn.swapaxes(1, 2)
        return np.vstack((at_nodes, interior))

    def objective(self, z):
        w = z[6::7]
        # Integral of squared linearly interpolated effort and a mesh-scaled slew penalty.
        return self.h / 3 * np.sum(w[:-1]**2 + w[:-1] * w[1:] + w[1:]**2) + (
            .00025 / self.h * np.sum(np.diff(w)**2))

    def objective_jac(self, z):
        w = z[6::7]
        dw = np.diff(w)
        grad = np.zeros_like(z)
        grad[6:-7:7] += self.h / 3 * (2 * w[:-1] + w[1:]) - .0005 / self.h * dw
        grad[13::7] += self.h / 3 * (2 * w[1:] + w[:-1]) + .0005 / self.h * dw
        return grad

    def guess(self, direction, seed, warm=None):
        s = self.time / self.time[-1]
        if warm is not None:
            knots = warm.time / warm.time[-1]
            state = np.column_stack([np.interp(s, knots, component) for component in warm.state.T])
            state[:, 3:] *= warm.time[-1] / self.time[-1]
            nodes = np.column_stack((state, np.interp(s, knots, warm.torque)))
        else:
            route = np.array([(0., 0.), (-1.5, -1.), (1.5, 1.), (-2., 1.4),
                              (1.2, -2.), (-2., -1.7)])[seed % 6]
            fold = np.sin(np.pi * s)**2
            q = np.column_stack((np.pi * s**2 * (3 - 2 * s), fold[:, None] * route))
            v = np.column_stack((6 * np.pi * s * (1 - s),
                                 np.pi * np.sin(2 * np.pi * s[:, None]) * route)) / self.time[-1]
            _, _, gravity = self.plant.terms(q, v)
            nodes = direction * np.column_stack((q, v, gravity[:, 0]))
        return np.clip((nodes / self.scale).ravel(), self.bounds.lb, self.bounds.ub)

    def solve(self, direction, seed, max_iterations, warm, restore):
        initial = self.guess(direction, seed, warm)
        result = minimize(
            (lambda z: .005 * np.sum((z - initial)**2)) if restore else self.objective,
            initial, jac=(lambda z: .01 * (z - initial)) if restore else self.objective_jac,
            method="SLSQP", bounds=self.bounds,
            constraints=[
                {"type": "eq", "fun": lambda z: self.evaluate(z)[0], "jac": self.defect_jac},
                {"type": "ineq", "fun": lambda z: self.evaluate(z)[1], "jac": self.path_jac},
            ],
            options={"ftol": 2e-8, "maxiter": max_iterations},
        )
        defect, slack = self.evaluate(result.x)
        nodes = result.x.reshape(-1, 7) * self.scale
        return Plan(self.time, nodes[:, :6], nodes[:, 6], self.method, result.nit,
                    float(np.max(np.abs(defect))), float(np.min(slack)),
                    bool(result.success), str(result.message))


def optimize(plant, scene, *, intervals=32, direction=1, method="collocation",
             seed=0, max_iterations=110, warm=None, substeps=4, restore=False, coarse_path=False):
    if method not in {"collocation", "shooting"} or direction not in {-1, 1}:
        raise ValueError("Unknown transcription or direction")
    if not 8 <= intervals <= 100 or max_iterations < 1 or substeps < 1:
        raise ValueError("Invalid optimization size")
    if not scene.endpoints_fit(plant, direction):
        raise ValueError("An endpoint violates a geometric or joint constraint")
    if scene.angle_max[0] < np.pi + ANGLE_RESERVE:
        raise ValueError("Base angle limit is smaller than the goal plus the planning reserve")
    problem = Transcription(plant, scene, intervals, direction, method, substeps,
                            coarse_path=coarse_path)
    return problem.solve(direction, seed, max_iterations, warm, restore)
