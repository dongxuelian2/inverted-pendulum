"""Planar chains of massless rods and point masses on a vibrating support."""

from dataclasses import dataclass

import numpy as np
from scipy.linalg import eigvalsh

G = 9.81


@dataclass(frozen=True)
class Wave:
    frequency: float
    amplitude: float
    harmonic: float = 0.0

    @property
    def omega(self):
        return 2 * np.pi * self.frequency

    def evaluate(self, t):
        phase = self.omega * np.asarray(t)
        a, b, w = self.amplitude, self.harmonic, self.omega
        return np.array([
            a * np.cos(phase) + b * np.cos(3 * phase),
            -w * (a * np.sin(phase) + 3 * b * np.sin(3 * phase)),
            -w**2 * (a * np.cos(phase) + 9 * b * np.cos(3 * phase)),
        ])

    @property
    def speed_variance(self):
        return self.omega**2 * (self.amplitude**2 + 9 * self.harmonic**2) / 2


class Chain:
    def __init__(self, links, damping=0.65, length_scale=1.0, mass_scale=1.0):
        self.n = links
        self.length = length_scale * np.array([0.25, 0.25, 0.25])[:links]
        self.mass = mass_scale * np.array([0.36, 0.045, 0.006])[:links]
        tail = np.cumsum(self.mass[::-1])[::-1]
        i = np.arange(links)
        self.h0 = tail[np.maximum.outer(i, i)] * np.outer(self.length, self.length)
        self.c = tail * self.length
        self.damping = damping
        self.d = damping * self.h0
        self.b = np.eye(links) - np.eye(links, k=1)

    @property
    def modal_rates(self):
        return eigvalsh(np.diag(self.c), self.h0)

    def inertia(self, q):
        return self.h0 * np.cos(np.subtract.outer(q, q))

    def bias(self, q, v, support_acceleration):
        centripetal = (self.h0 * np.sin(np.subtract.outer(q, q))) @ (v**2)
        return centripetal + self.d @ v - (G + support_acceleration) * self.c * np.sin(q)

    def acceleration(self, q, v, support_acceleration, torque):
        return np.linalg.solve(
            self.inertia(q), self.b @ torque - self.bias(q, v, support_acceleration)
        )

    def support_force(self, q, v, acceleration, support_acceleration):
        return (0.35 + self.mass.sum()) * (G + support_acceleration) - self.c @ (
            np.cos(q) * v**2 + np.sin(q) * acceleration
        )

    def points(self, q, support_height):
        increments = self.length[:, None] * np.stack((np.sin(q), np.cos(q)), axis=1)
        return np.r_[[[0, support_height]], [0, support_height] + increments.cumsum(axis=0)]

    def energy(self, q, v, support_height, support_speed):
        translated = 0.35 + self.mass.sum()
        return (0.5 * v @ self.inertia(q) @ v - support_speed * (self.c * np.sin(q)) @ v
                + 0.5 * translated * support_speed**2
                + G * (translated * support_height + self.c @ np.cos(q)))
