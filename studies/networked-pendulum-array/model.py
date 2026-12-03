"""Tip springs between fixed-pivot planar pendula and sparse motor torques."""
import numpy as np

GRAVITY = 9.81
DAMPING = .13
STIFFNESS = 17.


def graph(n, kind):
    edges = [(i, i+1) for i in range(n-1)]
    if kind == "ring":
        edges.append((n-1, 0))
    if kind == "grid":
        width = int(np.sqrt(n))
        edges = [(i, i+1) for i in range(n-1) if (i+1) % width]
        edges += [(i, i+width) for i in range(n-width)]
    if kind == "irregular":
        rng = np.random.default_rng(324)
        edges.extend(tuple(sorted(rng.choice(n, 2, replace=False))) for _ in range(n//2))
    return np.array(sorted(set(edges)), dtype=int)


def laplacian(n, edges):
    incidence = np.zeros((len(edges), n))
    incidence[np.arange(len(edges)), edges[:, 0]] = 1
    incidence[np.arange(len(edges)), edges[:, 1]] = -1
    return incidence.T @ incidence


def elasticity(angle, edges):
    # Two orthogonal links in guides implement the zero-neutral tip
    # displacement coupling even when the pivot positions differ.
    a, b = edges.T
    difference = angle[a]-angle[b]
    edge_torque = STIFFNESS*np.sin(difference)
    torque = (np.bincount(b, edge_torque, minlength=len(angle))
              - np.bincount(a, edge_torque, minlength=len(angle)))
    potential = 2*STIFFNESS*np.sum(np.sin(difference/2)**2)
    return torque, potential


def acceleration(angle, speed, torque, edges, inertia):
    spring, _ = elasticity(angle, edges)
    return (GRAVITY*np.sin(angle) + spring - DAMPING*speed + torque)/inertia


def energy(angle, speed, edges, inertia):
    return (.5*np.dot(inertia, speed**2) + GRAVITY*np.sum(np.cos(angle))
            + elasticity(angle, edges)[1])
