"""Measured per-link energy and matched four- and five-link geometry."""

import numpy as np

from experiment import simulate, SEED_CASES
from model import Chain, GRAVITY
from support import payload, PALETTE


def energies(plant, state):
    n = plant.n
    angles, rates = state[:, :n], state[:, n:]
    lengths = plant.length
    links = lengths*rates
    dv = np.stack([links*np.cos(angles), links*np.sin(angles)], axis=-1)
    velocity = np.cumsum(dv, axis=1)-.5*dv
    height = lengths*(1-np.cos(angles))
    height = np.cumsum(height, axis=1)-.5*height
    return (.5*plant.mass*np.sum(velocity**2, axis=-1)
            + (plant.mass*lengths**2/24)*rates**2
            + GRAVITY*plant.mass*height)


def geometry(plant, run):
    t, x, u, points, _ = run
    energy = energies(plant, x)
    p = np.stack([points[:, :, 0], np.zeros_like(points[:, :, 0]), points[:, :, 1]], axis=-1)
    edges = [[i, i+1, PALETTE[i%len(PALETTE)], 7-i*.55] for i in range(plant.n)]
    markers = [[i, "#e2edf4", 4] for i in range(plant.n+1)]
    traces = [(f"Link {i+1} energy (J)", energy[:, i], 3) for i in range(plant.n)]
    # Keep the torque color distinct from all physical link colors.
    traces += [("Base torque (N·m)", u, 2)]
    return t, p, edges, markers, traces


def interactive(count, run):
    plant = Chain(count)
    t, points, edges, markers, traces = geometry(plant, run)
    return payload(t, points, traces, edges, markers, [0., 0., -.04], 1.08, -2.20)


def resimulate(params):
    count_text, case = params["scene"].split("-", maxsplit=1)
    count = int(count_text)
    impulse = float(params["kick"])
    if count not in (4, 5) or case not in SEED_CASES or not -.0008 <= impulse <= .0008:
        raise ValueError("Choose a valid scenario and angular impulse in [−0.0008, 0.0008].")
    return interactive(count, simulate(count, impulse, SEED_CASES[case][1]))
