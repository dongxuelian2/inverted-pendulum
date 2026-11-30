"""Sampled tracking and balance controllers for the nonlinear plant."""

import numpy as np
from scipy.linalg import solve_discrete_are

from model import DOWN, PARAMS, UP, actuator_command, rk4


class Controller:
    def __init__(self, mode, duration, commands, p=PARAMS, balance_step=0.02):
        self.mode = mode
        self.p = p
        self.step = duration / len(commands)
        self.commands = np.asarray(commands)
        self.balance_step = balance_step
        self.indices = [0, 1, 3, 4] if mode == "fixed" else list(range(6))
        self.channels = 2 if mode == "active" else 1
        self.q = np.diag(np.array([12, 24, 55, 1.6, 1.5, 3])[self.indices])
        self.r = np.diag([0.15, 0.21][:self.channels])

        self.reference = [DOWN.copy()]
        for force in self.commands:
            self.reference.append(self.advance(self.reference[-1], force, self.step))
        self.reference = np.array(self.reference)

        _, terminal = self.balance_gain(0, self.step)
        self.tracking = []
        riccati = terminal
        for state, force in reversed(list(zip(self.reference[:-1], self.commands))):
            a, b = self.linearize(state, force, self.step)
            gain = np.linalg.solve(self.r + b.T @ riccati @ b, b.T @ riccati @ a)
            riccati = self.q + a.T @ riccati @ (a - b @ gain)
            riccati = (riccati + riccati.T) / 2
            self.tracking.append(gain)
        self.tracking.reverse()

        self.height_grid = np.linspace(-0.11, 0.12, 13) if mode == "active" else np.array([0.])
        self.balance = np.array([self.balance_gain(s, balance_step)[0] for s in self.height_grid])

    def advance(self, state, force, step):
        middle = rk4(state, force, self.mode, step / 2, self.p)
        return rk4(middle, force, self.mode, step / 2, self.p)

    def linearize(self, state, force, step):
        eps = 1e-5
        a = np.empty((len(self.indices), len(self.indices)))
        b = np.empty((len(self.indices), self.channels))
        for column, index in enumerate(self.indices):
            delta = np.zeros(6)
            delta[index] = eps
            dy = self.advance(state + delta, force, step) - self.advance(state - delta, force, step)
            a[:, column] = dy[self.indices] / (2 * eps)
        for column in range(self.channels):
            delta = np.zeros(2)
            delta[column] = eps
            dy = self.advance(state, force + delta, step) - self.advance(state, force - delta, step)
            b[:, column] = dy[self.indices] / (2 * eps)
        return a, b

    def balance_gain(self, height, step):
        reference = UP.copy()
        reference[2] = height
        rest_force = np.array([0., self.p.stiffness * height])
        a, b = self.linearize(reference, rest_force, step)
        # At upright, the passive radial oscillator is stable and uncontrollable
        # in the linear model. Leave its stable dynamics in the Riccati equation.
        riccati = solve_discrete_are(a, b, self.q, self.r)
        return np.linalg.solve(self.r + b.T @ riccati @ b, b.T @ riccati @ a), riccati

    def apply(self, state, reference, feedforward, gain):
        error = state - reference
        error[1] = np.arctan2(np.sin(error[1]), np.cos(error[1]))
        force = feedforward.copy()
        force[:self.channels] -= gain @ error[self.indices]
        return actuator_command(state, force, self.mode)

    def track(self, state, index):
        return self.apply(state, self.reference[index], self.commands[index], self.tracking[index])

    def stabilize(self, state, radial_reference):
        s, speed, acceleration = radial_reference if self.mode == "active" else (0., 0., 0.)
        reference = np.array([0., 0., s, 0., 0., speed])
        feedforward = np.array([0., self.p.stiffness * s + self.p.radial_drag * speed
                                + 2 * self.p.slider_mass * acceleration])
        gain = np.array([np.interp(s, self.height_grid, values)
                         for values in self.balance.reshape(len(self.height_grid), -1).T])
        return self.apply(state, reference, feedforward, gain.reshape(self.balance.shape[1:]))


def height_profile(time):
    """Piecewise quintics with continuous position, speed and acceleration."""
    start, finish, before, after = (
        (0.40, 1.05, 0., 0.12) if time < 1.34 else
        (1.34, 2.34, 0.12, -0.11) if time < 2.85 else
        (2.85, 3.50, -0.11, 0.)
    )
    duration = finish - start
    phase = np.clip((time - start) / duration, 0, 1)
    delta = after - before
    displacement = before + delta * phase**3 * (10 - 15 * phase + 6 * phase**2)
    speed = delta * 30 * phase**2 * (1 - phase)**2 / duration
    acceleration = delta * 60 * phase * (1 - phase) * (1 - 2 * phase) / duration**2
    return displacement, speed, acceleration
