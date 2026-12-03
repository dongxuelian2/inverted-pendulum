"""Docking in a selectable port with bounded carriage and pivot servos."""
import numpy as np

from model import LIMIT, MASS, drives, mechanical, port


def command(t, q, v, topology, destination, travel, excursion, split=2):
    position, jac, _ = port(q, v, destination, split=split)
    target_speed = jac @ v
    phase = np.clip((t-.65)/travel, 0., 1.)
    sine, cosine = np.sin(2*np.pi*phase), np.cos(2*np.pi*phase)
    translation = np.array([excursion, -.10])
    position += translation*(1-cosine)/2
    target_speed += translation*np.pi/travel*sine
    # The lift is never removed. Its force includes the static supported weight.
    force = np.empty(5)
    force[0] = -18*q[0]-8*v[0]
    force[1:3] = 66*(position-q[1:3]) + 17*(target_speed-v[1:3])
    force[2] += 9.81*(1.8 + MASS[split:].sum())
    force[3] = -12*q[3]-2.9*v[3]
    force[4] = -11*q[3+split]-2.5*v[3+split]
    return np.clip(force, -LIMIT, LIMIT)


def projected_linearization(q, topology, tangent):
    """Return first-order linear pair on admissible velocities."""
    zero = np.zeros(8)
    n = tangent.shape[1]
    mass = tangent.T @ mechanical(q, zero)[0] @ tangent
    delta = 1e-6
    derivative = np.column_stack([
        (mechanical(q+delta*d, zero)[1]-mechanical(q-delta*d, zero)[1])/(2*delta)
        for d in tangent.T
    ])
    damping = np.column_stack([mechanical(q, d)[1]-mechanical(q, zero)[1]
                               for d in delta*tangent.T])/delta
    a = np.block([[np.zeros((n, n)), np.eye(n)],
                  [np.linalg.solve(mass, tangent.T@derivative),
                   np.linalg.solve(mass, tangent.T@damping)]])
    b = np.vstack((np.zeros((n, len(LIMIT))),
                   np.linalg.solve(mass, tangent[drives(2)].T)))
    return a, b
