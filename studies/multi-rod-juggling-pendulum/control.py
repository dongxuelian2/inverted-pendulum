"""Finite-duration SE(3)-compatible grasp phases and ballistic event prediction."""
import numpy as np
from scipy.interpolate import BPoly


def blend(start, stop, q0, v0, q1, v1, a0=None):
    boundary = np.zeros_like(q0)
    return BPoly.from_derivatives(
        [start, stop], [[q0, v0, boundary if a0 is None else a0], [q1, v1, boundary]])


def shot(lane, turn, flight_time):
    side = (-1)**turn
    start = np.array([-.18*side, lane, .88, 0.])
    stop = np.array([.18*side, lane, .88, 2*np.pi*side])
    velocity = (stop-start)/flight_time
    velocity[2] = 9.81*flight_time/2
    return start, stop, velocity


def stance(start, stop, q0, v0, q1, v1, upright):
    dwell_in = start + .42*(stop-start)
    dwell_out = stop - .42*(stop-start)
    hold = np.r_[.5*(q0[:3]+q1[:3]), upright]
    hold[2] -= .10
    still = np.zeros(4)
    return (blend(start, dwell_in, q0, v0, hold, still),
            blend(dwell_in, dwell_out, hold, still, hold, still),
            blend(dwell_out, stop, hold, still, q1, v1))
