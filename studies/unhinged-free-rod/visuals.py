"""Physical capsule, moving contact plate, reaction arrow and operation history."""

import numpy as np
from scipy.integrate import cumulative_trapezoid

from control import rollout
from experiment import CASES
from model import G, HALF_LENGTH, ROD_INV_MASS, ROD_MASS
from support import payload, indices, PALETTE

EDGES = [[0,1,"#e2edf4",8], [2,3,"#789eab",9], [4,5,PALETTE[0],4,0]]
MARKERS = [[0,PALETTE[1],6], [1,PALETTE[2],6], [6,"#e2edf4",3]]


def geometry(run):
    t, z, plate, modes, wrench, power, _ = run
    pos = z[:, :2] - plate[:, :2]
    direction = np.c_[np.cos(z[:, 2]), np.sin(z[:, 2])]
    tangent = np.c_[np.cos(plate[:, 2]), np.sin(plate[:, 2])]
    normal = np.c_[-tangent[:, 1], tangent[:, 0]]
    nz = np.sum(normal*wrench[:, :2], axis=1)
    seat = np.divide(wrench[:, 2], nz, out=np.zeros(len(z)), where=abs(nz)>1e-8)
    foot = seat[:, None]*tangent
    endpoints = np.stack([pos-HALF_LENGTH*direction, pos+HALF_LENGTH*direction,
                          -.46*tangent, .46*tangent, foot, foot+.024*wrench[:, :2],
                          pos], axis=1)
    p = np.stack([endpoints[:, :, 0], np.zeros_like(endpoints[:, :, 0]), endpoints[:, :, 1]], axis=-1)
    mechanical = ROD_MASS*G*z[:,1]+.5*np.sum(z[:,3:]**2/ROD_INV_MASS,axis=1)
    motor = cumulative_trapezoid(np.sum(abs(power), axis=1), t, initial=0)
    traces = [("Rod rotation (°)", np.degrees(z[:,2]-z[0,2]), 1),
              ("Contact normal (N)", nz, 2),
              ("Rod energy (J)", mechanical, 2),
              ("Drive work (J)", motor, 1),
              ("Platform x (m)", plate[:, 0], 2),
              ("Platform z (m)", plate[:, 1], 2)]
    return t, p, traces, modes


def interactive(run):
    t, p, traces, modes = geometry(run)
    data = payload(t, p, traces, EDGES, MARKERS, [0., 0., .20], .43, -.14)
    for frame, j in zip(data["frames"], indices(t)):
        color = PALETTE[3] if modes[j] == "sliding" else PALETTE[0]
        frame["style"] = [[color, 4 if modes[j] != "flight" else 0]]
    return data


def resimulate(params):
    key = params["scene"]
    case, _, _ = CASES[key]
    mu, kick = float(params["friction"]), float(params["kick"])
    if not (.34 <= mu <= .95 and -.016 <= kick <= .016):
        raise ValueError("Use friction in [0.34, 0.95] and impulse in [−0.016, 0.016].")
    return interactive(rollout(case, mu, kick))
