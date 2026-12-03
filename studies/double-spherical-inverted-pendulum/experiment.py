"""Matched-budget benchmarks and geometry-sensitive modal diagnostics."""

from dataclasses import replace
from pathlib import Path

import numpy as np

from control import rollout, sensitivity
from model import Plant

HERE = Path(__file__).resolve().parent
AREA = [1.10, .85]
KICK = (.017, -.014, .009)
SCENARIOS = {
    "planar": ("planar", (0., 0., 0.), True),
    "spatial": ("spatial", (0., 0., 0.), True),
    "disturbance": ("spatial", KICK, True),
    "planar-disturbance": ("planar", KICK, True),
    "open-loop": ("spatial", KICK, False),
}


def plan(name):
    with np.load(HERE/(name+".npz"), allow_pickle=False) as z:
        return z["x"], z["u"], float(z["duration"])


def simulate(name, plant=Plant(), impulse=None, method="DOP853", tolerance=3e-10):
    strategy, impulse_default, feedback = SCENARIOS[name]
    x, u, duration = plan(strategy)
    track = plan("tracking")
    return rollout(plant, x, u, duration, AREA,
                   impulse=impulse_default if impulse is None else impulse,
                   feedback=feedback, tracking_plan=track[:2],
                   method=method, tolerance=tolerance)


def benchmark():
    runs = {name: simulate(name) for name in SCENARIOS}
    refined = simulate("disturbance", method="RK45", tolerance=2e-12)
    sensitivity_data = []
    nominal = Plant()
    for length in (.18, .37, .68):
        for mass in (.055, .17, .38):
            for inertia in (.30, 1., 2.20):
                p = replace(nominal, length=(.52, length), mass=(.23, mass),
                            inertia_scale=(1., inertia))
                sensitivity_data.append({"length_ratio": length/.52, "mass_ratio": mass/.23,
                                         "second_link_inertia_scale": inertia, **sensitivity(p)})
    report = {
        "cases": {name: run[-1] for name, run in runs.items()},
        "geometry_sweep": sensitivity_data,
        "independent_rk45_max_position_difference_m": float(
            np.max(np.linalg.norm(runs["disturbance"][1][:, :2]-refined[1][:, :2], axis=1))),
    }
    return runs, report
