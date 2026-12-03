"""Follow the actual loaded and slack members in an orbitable 3D view."""

from dataclasses import replace
import numpy as np
from scipy.integrate import cumulative_trapezoid

from control import rollout
from experiment import SCENES
from model import Tower
from support import PALETTE, indices, payload


def geometry(plant, run):
    time, points, tension, compression, power, _ = run
    bars = [[int(i), int(j), "#ffbc77", 5., k] for k,(i,j) in enumerate(plant.rods)]
    ties = [[int(i), int(j), "#76d4c6", 2., len(bars)+k]
            for k,(i,j) in enumerate(plant.cables)]
    markers = [[i, "#e2edf4", 3.5] for i in range(len(plant.q0))]
    traces = [("Payload height (m)", np.mean(points[:,-3:,2],axis=1), 3),
              ("Payload position x (m)", np.mean(points[:,-3:,0],axis=1), 3),
              ("Maximum cable force (N)", np.max(tension,axis=1), 2),
              ("Maximum strut compression (N)", np.max(compression,axis=1), 2),
              ("Slack cables", np.count_nonzero(tension<1e-9,axis=1), 0),
              ("Absolute winch work (J)",
               cumulative_trapezoid(np.sum(abs(power),axis=1),time,initial=0),3)]
    return time, points, bars+ties, markers, traces


def interactive(plant, run):
    t,p,edges,markers,traces = geometry(plant,run)
    data = payload(t,p,traces,edges,markers,[0.,0.,.47],.54,-.02)
    tension, compression = run[2], run[3]
    for frame,i in zip(data["frames"],indices(t)):
        rods = [["#ffbd77", round(3.+.27*force,2)] for force in compression[i]]
        cable = [[PALETTE[0], round(1.+min(3.,force)*.66,2)] if force>1e-9
                 else ["#506176", .7] for force in tension[i]]
        frame["style"] = rods+cable
    return data


def resimulate(params):
    scene = SCENES[params["scene"]]
    kick, failure = float(params["kick"]), int(params["failure"])
    p = Tower()
    if not (-.18 <= kick <= .18 and -1 <= failure < len(p.cables)):
        raise ValueError("Impulse must be in [−0.18, 0.18] and cable index in [−1, 26].")
    if params["scene"] == "failure" and failure<0:
        failure = scene.broken
    return interactive(p, rollout(p,replace(scene,kick=kick,broken=failure)))
