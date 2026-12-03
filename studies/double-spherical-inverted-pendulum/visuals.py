"""Cart, spherical joints, and space curves from the integrated trajectory."""

import numpy as np

from experiment import simulate
from model import Plant
from support import payload, PALETTE

EDGES = [[0, 1, PALETTE[0], 6], [1, 2, PALETTE[1], 6], [0, 3, "#ec8bb5", 4],
         [5, 6, "#587985", 4], [6, 7, "#587985", 4], [7, 8, "#587985", 4],
         [8, 5, "#587985", 4]]
MARKERS = [[0, "#e2edf4", 4], [1, PALETTE[0], 5], [2, PALETTE[1], 6], [4, "#a5becf", 3]]
CENTER = [0., 0., -.03]
RADIUS = .82


def geometry(run):
    t, x, u, nodes, energy, goal, _ = run
    base = nodes[:, 0]
    force = base + .022*np.c_[u, np.zeros(len(u))]
    deck = np.array([[-.10, -.07, -.024], [+ .10, -.07, -.024],
                     [.10, .07, -.024], [-.10, .07, -.024]])
    points = np.concatenate([nodes, force[:, None], np.c_[goal, np.full(len(t), -.025)][:, None],
                             base[:, None]+deck], axis=1)
    tilt = np.degrees(np.arccos(np.clip(x[:, [4, 7]], -1., 1.)))
    traces = [("Link 1 tilt (°)", tilt[:, 0], 1),
              ("Link 2 tilt (°)", tilt[:, 1], 1),
              ("Kinetic energy (J)", energy[:, 0], 2),
              ("Potential energy (J)", energy[:, 1], 2),
              ("Cart force (N)", np.linalg.norm(u, axis=1), 2),
              ("Cart y (m)", x[:, 1], 3)]
    return t, points, traces


def interactive(run):
    t, points, traces = geometry(run)
    data = payload(t, points, traces, EDGES.copy(), MARKERS, CENTER, RADIUS, -.92)
    fixed = []
    for j, color in [(0, "#467b7b"), (2, "#745e45")]:
        keep = np.unique(np.linspace(0, np.searchsorted(t, 2.65), 46).astype(int))
        start = points.shape[1]+len(fixed)
        fixed.extend(np.round(points[keep, j], 5).tolist())
        data["edges"] += [[i-1, i, color, 1.3] for i in range(start+1,start+len(keep))]
    data["fixed"] = fixed
    return data


def resimulate(params):
    name = params["scene"]
    mass_scale = float(params["mass"])
    impulse = float(params["kick"])
    if not (.90 <= mass_scale <= 1.10 and -.022 <= impulse <= .022):
        raise ValueError("Choose mass scale in [0.90, 1.10] and impulse in [−0.022, 0.022].")
    plant = Plant(mass=(.23, .17*mass_scale))
    return interactive(simulate(name, plant=plant,
                                impulse=(impulse, -.82*impulse, .53*impulse)))
