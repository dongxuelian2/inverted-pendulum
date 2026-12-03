"""Measured force, winding current, and local-field geometry."""

import numpy as np
from scipy.integrate import cumulative_trapezoid

from control import rollout
from experiment import SCENARIOS
from model import CoilArray, rotation
from support import indices, payload, PALETTE

COILS = CoilArray().quadrature(10)
PROBES = np.array([[-.018, .018, -.025], [-.018, .018, .0], [-.018, .018, .025]])
PROBE_FIELD = COILS.field(PROBES)


def geometry(run):
    t, x, u, wrench, goal, energy, _ = run
    pose = np.array([rotation(q) for q in x[:, 6:10]])
    p = x[:, :3]
    current = x[:, 13:31]
    field = np.einsum("pcj,tc->tpj", PROBE_FIELD, current)
    points = np.concatenate([p[:, None]+np.array([-.047, 0., .047])[None, :, None]
                             *pose[:, None, :, 2],
                             (p+.018*pose[:, :, 0])[:, None],
                             (p+.18*wrench[:, :3])[:, None],
                             (p+7.*wrench[:, 3:])[:, None],
                             goal[:, None], np.broadcast_to(PROBES,(len(t),len(PROBES),3)),
                             PROBES+8.*field], axis=1)
    edges = [[0, 2, "#e2edf4", 7], [1, 3, PALETTE[1], 3],
             [1, 4, PALETTE[0], 3], [1, 5, PALETTE[3], 3]]
    edges += [[7+j, 10+j, PALETTE[2], 2] for j in range(3)]
    markers = [[0, PALETTE[1], 5], [2, PALETTE[0], 5], [6, "#a5becf", 3]]
    watts = np.sum(abs(u*current), axis=1)
    traces = [("Tilt (°)", np.degrees(np.arccos(np.clip(pose[:, 2, 2], -1, 1))), 2),
              ("Bus power (W)", watts, 1),
              ("Bus energy (J)", cumulative_trapezoid(watts, t, initial=0), 1),
              ("Mechanical energy (mJ)", 1000*energy, 2),
              ("Largest current (A)", np.max(abs(current), axis=1), 2),
              ("Z force (N)", wrench[:, 2], 3)]
    return t, points, edges, markers, current, traces


def interactive(run):
    t, points, edges, markers, current, traces = geometry(run)
    data = payload(t, points, traces, edges, markers, [0., 0., 0.], .067, -.058)
    pattern = COILS.path
    first = points.shape[1]
    markers.append([1, "#e2edf4", 4])
    data["fixed"] = np.round(pattern.reshape(-1, 3), 5).tolist()
    for ring in range(len(pattern)):
        for j in range(pattern.shape[1]):
            a, b = j, (j+1) % pattern.shape[1]
            edges.append([first+10*ring+a, first+10*ring+b, "#456278", 1, ring])
    for frame, j in zip(data["frames"], indices(t)):
        frame["style"] = [[PALETTE[0] if a > 0 else PALETTE[1], round(.7+abs(a)*.35, 2)]
                          for a in current[j]]
    return data


def simulate(params):
    from dataclasses import replace
    scene = SCENARIOS[params["scene"]]
    tilt, kick = float(params["tilt"]), float(params["kick"])
    if not (0. <= tilt <= 40. and 0. <= kick <= .002):
        raise ValueError("Choose a tilt in [0, 40] and an impulse scale in [0, 0.002].")
    return interactive(rollout(replace(scene, tilt_degrees=tilt, kick=kick)))
