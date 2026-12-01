"""Common-deadline beam experiments and numerical acceptance metrics."""

from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from control import Tracker, replay
from model import Beam
from optimize import CURVATURE, FORCE, MOMENT, PIN_LOAD, POWER, SPEED, TRAVEL

ROOT = Path(__file__).resolve().parent
DEADLINE = 1.7
DURATION = 3.6
CASES = {
    "rigid": (0, .18, "work"),
    "flexible": (3, .18, "work"),
    "suppressed": (3, .18, "suppress"),
    "stiffer": (3, .32, "work"),
}


def load_seeds():
    return json.loads((ROOT / "references.json").read_text())


def summarize(beam, run):
    n = beam.dofs
    state = run["state"]
    final = state[-1]
    upright = abs(np.arctan2(np.sin(final[1]),np.cos(final[1])))
    return {
        "final_rigid_angle_deg": float(np.rad2deg(upright)),
        "final_state_inf_norm": float(max(abs(final))),
        "peak_force_n": float(max(abs(run["force"]))),
        "peak_power_w": float(max(abs(run["power"]))),
        "peak_cart_travel_m": float(max(abs(state[:,0]))),
        "peak_cart_speed_m_s": float(max(abs(state[:,n]))),
        "peak_curvature_per_m": float(np.max(abs(run["curvature"]))),
        "peak_outer_fibre_strain": float(beam.radius*np.max(abs(run["curvature"]))),
        "peak_section_moment_nm": float(np.max(abs(run["moment"]))),
        "peak_hinge_force_n": float(np.linalg.norm(run["pin"],axis=1).max()),
        "peak_bending_j": float(max(run["energy"][:,2])),
        "bending_energy_released_j": float(np.maximum(0.,-np.diff(run["energy"][:,2])).sum()),
        "absolute_cart_work_j": float(run["work"][-1]),
        "energy_residual_j": float(max(abs(run["balance"]))),
    }


def within_budgets(record):
    return all(record[key] <= limit for key, limit in (
        ("peak_force_n", FORCE), ("peak_power_w", POWER), ("peak_cart_travel_m", TRAVEL),
        ("peak_cart_speed_m_s", SPEED), ("peak_curvature_per_m", CURVATURE),
        ("peak_section_moment_nm", MOMENT), ("peak_hinge_force_n", PIN_LOAD),
    ))


def run_case(name, *, seeds, kick=0., offset=0., feedback=True, method="DOP853",
             replay_modes=None, replay_quadrature=14, stiffness=None, step=.015, initial_bend=0.):
    modes, rigidity, objective = CASES[name]
    if stiffness is not None:
        rigidity = stiffness
    beam = Beam(modes=modes, stiffness=rigidity)
    tracker = Tracker(beam, seeds[name])
    plant = replace(beam, modes=modes if replay_modes is None else replay_modes,
                    quadrature=replay_quadrature)
    return plant, replay(plant, tracker, kick=kick, offset=offset, feedback=feedback,
                         duration=DURATION, step=step, method=method, kick_time=.82, initial_bend=initial_bend)


def display(beam, run):
    shape = run["shape"][:, ::2, :]
    curve = run["curvature"][:, ::2]
    state = run["state"]
    modes = state[:, 2:beam.dofs]
    columns = {"t": run["time"], "p": shape, "k": curve, "e": run["energy"],
               "f": run["force"], "a": state[:, 1], "b": modes, "w": run["work"]}
    indices = np.unique(np.r_[np.arange(0, len(state), 2), len(state)-1])
    record = {name: values[indices].round(5).tolist() for name, values in columns.items()}
    record["metrics"] = summarize(beam, run)
    record["radius"] = beam.radius
    record["stiffness"] = beam.stiffness
    return record

def bent_recovery(seeds, rigidity=.18, bend=.55, **kwargs):
    """Swing a pre-bent hanging beam upright under the original hardware limits."""
    name = "flexible" if rigidity == .18 else "softer"
    return run_case("flexible", seeds={**seeds, "flexible": seeds[name]},
                    stiffness=rigidity, initial_bend=bend, step=.0125, **kwargs)
