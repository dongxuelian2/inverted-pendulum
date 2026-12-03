"""Deployment, payload positioning, top disturbances, and single-cable failures."""

from dataclasses import replace
import numpy as np

from control import Scenario, rollout
from model import Tower

SCENES = {
    "deploy": Scenario(deploy=True),
    "passive-deploy": Scenario(deploy=True, active=False),
    "active": Scenario(kick=.085),
    "passive": Scenario(kick=.085, active=False),
    "failure": Scenario(kick=.12, broken=14),
    "payload": Scenario(target_shift=.025),
}


def sweep():
    rows = []
    for angle in (154., 158., 162., 166.):
        for interlaced in (False, True):
            for stress in (2., 4., 7.):
                p = Tower(interlaced=interlaced, prestress=stress,
                          angle=np.deg2rad(angle))
                modal = p.stiffness()
                rows.append({"twist_degrees": angle, "interlaced": interlaced,
                             "prestress_parameter": stress,
                             "peak_equilibrium_tension_N": float(np.max(p.tension0)),
                             "centerline_compression_N": float(np.max(p.compression0)),
                             **modal})
    return rows


def benchmark():
    p = Tower()
    runs = {name: rollout(p, case) for name,case in SCENES.items()}
    shock = replace(SCENES["active"], duration=2.4)
    rigid = rollout(p, shock)
    flexible = rollout(p, shock, method="Radau", compliant=True, tolerance=2e-7)
    refined = rollout(p, SCENES["failure"], method="RK45", tolerance=2e-11)
    return runs, {"scenarios": {k: run[-1] for k,run in runs.items()},
                  "nominal_linearization": p.stiffness(),
                  "layout_and_prestress_sweep": sweep(),
                  "finite_axial_compliance": flexible[-1],
                  "max_compliant_position_difference_m": float(np.max(np.linalg.norm(
                      rigid[1]-flexible[1],axis=2))),
                  "independent_RK45_max_position_difference_m": float(np.max(np.linalg.norm(
                      refined[1]-runs["failure"][1],axis=2)))}
