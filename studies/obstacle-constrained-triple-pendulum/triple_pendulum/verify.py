"""Continuous-time bounds for the piecewise polynomial numerical rollout."""

from math import comb

import numpy as np

from .geometry import clearances
from .model import SUM

# DOP853 dense output is degree seven on each accepted step. Evaluate at
# eight abscissae and change basis to Bernstein coefficients on [0,1].
POINTS = np.linspace(0, 1, 8)
BASIS = np.column_stack([comb(7, k) * POINTS**k * (1 - POINTS)**(7 - k)
                         for k in range(8)])
TO_BERNSTEIN = np.linalg.inv(BASIS)
MIDPOINT = np.array([comb(7, k) / 128 for k in range(8)])
ROUNDING_PAD = 1e-8


def bernstein_steps(solution):
    starts, stops = solution.t[:-1], solution.t[1:]
    nodes = starts[:, None] + (stops - starts)[:, None] * POINTS
    samples = solution.sol(nodes.ravel()).T.reshape(-1, 8, 6)
    return TO_BERNSTEIN @ samples


def bisect(coefficients):
    left, right = [coefficients[0]], [coefficients[-1]]
    for _ in range(7):
        coefficients = (coefficients[:-1] + coefficients[1:]) / 2.
        left.append(coefficients[0])
        right.append(coefficients[-1])
    return np.array(left), np.array(right[::-1])


def bounds(plant, scene, coefficients):
    center = MIDPOINT @ coefficients
    deviations = (coefficients[:, :3] - center[:3]) @ SUM.T
    # Each point of a segment moves no further than the maximum endpoint
    # displacement from the midpoint configuration (the capsule radius is fixed).
    link_motion = np.asarray(plant.lengths) * np.max(np.abs(deviations), axis=0)
    tip_motion = np.cumsum(link_motion)
    gap = clearances(plant, scene, center[:3])
    boundary_motion = np.r_[np.repeat(tip_motion[-1], 4), np.tile(tip_motion, len(scene.disks))]
    envelope = np.max(np.abs(coefficients), axis=0)
    return np.array([(gap[:-1] - boundary_motion).min(),
                     gap[-1] - tip_motion[0] - tip_motion[-1],
                     min(scene.angle_max - envelope[:3]),
                     min(scene.speed_max - envelope[3:])]) - ROUNDING_PAD


def certify(plant, scene, coefficients, depth=0):
    """Return lower bounds; a nonpositive result does not imply a collision."""
    lower = bounds(plant, scene, coefficients)
    if depth >= 10 or (lower[0] >= .0015 and np.all(lower[1:] > 0)):
        return lower
    center = MIDPOINT @ coefficients
    # Subdivision cannot certify an interval with a witnessed violation.
    geometry = clearances(plant, scene, center[:3])
    if (np.min(geometry) <= 0
            or np.any(np.abs(center[:3]) >= scene.angle_max)
            or np.any(np.abs(center[3:]) >= scene.speed_max)):
        return lower
    if np.all(lower > 0) and lower[0] >= .65 * geometry[:-1].min():
        return lower
    a, b = bisect(coefficients)
    return np.minimum(certify(plant, scene, a, depth + 1),
                      certify(plant, scene, b, depth + 1))
