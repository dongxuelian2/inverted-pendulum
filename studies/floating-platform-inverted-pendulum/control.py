"""Coupled hull LQR, wave feed-forward and an explicit thruster allocation."""
import numpy as np
from scipy.linalg import solve_continuous_are

from model import DRAG, actuator_map, mechanical

THRUSTER_LIMIT, MOTOR_LIMIT = 8.5, 12.


class Pilot:
    def __init__(self, policy, launch):
        self.policy, self.launch = policy, launch
        zero = np.zeros(8)
        mass, _, _, _ = mechanical(zero, zero)
        inverse = np.linalg.inv(mass)
        h = 1e-6
        stiffness = np.column_stack([(mechanical(h*d, zero)[1]-mechanical(-h*d, zero)[1])/(2*h)
                                     for d in np.eye(8)])
        a = np.block([[np.zeros((8, 8)), np.eye(8)],
                      [inverse@stiffness, -inverse@np.diag(DRAG)]])
        self.a, self.inverse = a, inverse
        b = np.vstack((np.zeros((8, 8)), inverse))
        if policy == "pendulum":
            b = b[:, -2:]
        q = np.diag([15., 15., 55., 260., 260., 25., 320., 320.,
                     3., 3., 10., 32., 32., 4., 21., 21.])
        r = np.diag([.7, .7, .18, .22, .22, .9, .16, .16] if b.shape[1] == 8 else [.16, .16])
        self.gain = np.linalg.solve(r, b.T@solve_continuous_are(a, b, q, r))

    def force(self, t, q, v, sea, strength):
        r = q.copy()
        if self.launch and t < 3.5:
            phase = np.clip(t/3.5, 0., 1.)
            target = np.pi*(1-phase**3*(10-15*phase+6*phase**2))
            speed = -30*np.pi*phase**2*(1-phase)**2/3.5
            accel = -60*np.pi*phase*(1-phase)*(1-2*phase)/3.5**2
            mass, passive, _, _ = mechanical(q, v)
            target = np.array([target, 0.])
            acceleration = np.array([accel, 0.])+27*(target-q[6:])+9*(np.array([speed, 0.])-v[6:])
            wrench = -self.gain @ np.r_[np.r_[q[:6], 0., 0.], np.r_[v[:6], 0., 0.]]
            wrench[-2:] = mass[6:, 6:]@acceleration-passive[6:]+DRAG[6:]*v[6:]
        else:
            wrench = -self.gain @ np.r_[r, v]
        if self.policy == "pendulum":
            return np.r_[np.zeros(8), np.clip(wrench, -MOTOR_LIMIT, MOTOR_LIMIT)]
        if self.policy == "forecast":
            current = sea.load(t, q, strength)
            predicted = sea.load(t+.26, q, strength)
            wrench[:6] -= .83*(.65*current[:6]+.35*predicted[:6])
        mapping = actuator_map(q)
        allocation = np.linalg.lstsq(mapping[:6, :8], wrench[:6], rcond=None)[0]
        return np.r_[np.clip(allocation, -THRUSTER_LIMIT, THRUSTER_LIMIT),
                     np.clip(wrench[6:], -MOTOR_LIMIT, MOTOR_LIMIT)]
