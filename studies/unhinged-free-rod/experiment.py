"""Verification and friction sensitivity for both manipulation tasks."""

import numpy as np

from control import rollout
from model import G, HALF_LENGTH, HEMISPHERE_RADIUS, ROD_INERTIA, ROD_MASS

CASES = {"deployment": ("deployment", .78, 0.),
         "toss": ("toss", .78, 0.),
         "disturbance": ("toss", .78, .007),
         "low-friction": ("toss", .42, .007)}


def simulate(name):
    case, mu, kick = CASES[name]
    return rollout(case, mu, kick)


def benchmark():
    reports = {name: simulate(name) for name in CASES}
    refined = rollout("toss", .78, .007, tolerance=3e-12, method="RK45")
    fine_energy = rollout("deployment", .78, 0., samples=6)[-1]
    original = reports["disturbance"]
    offset = np.max(abs(original[1]-refined[1]))
    radius = HALF_LENGTH+HEMISPHERE_RADIUS
    mass_about_tip = ROD_INERTIA+ROD_MASS*radius**2
    growth = np.sqrt(ROD_MASS*G/mass_about_tip)
    report = {
        "scenarios": {name: run[-1] for name, run in reports.items()},
        "integrator_comparison": {"maximum_state_difference": float(offset),
                                  "rk45_results": refined[-1],
                                  "fine_deployment_ledger_defect_J": fine_energy["energy_ledger_defect_J"]},
        "uprising_modal_comparison": {
            "fixed_hinge_growth_s-1": float(growth*np.sqrt(radius)),
            "rolling_growth_s-1": float(growth*np.sqrt(HALF_LENGTH)),
            "two_tip_flat_unloading_friction_lower_bound": HALF_LENGTH/HEMISPHERE_RADIUS,
            "full_stop_toss_impulse_friction_bound": (ROD_INERTIA*10.2/radius)/.35},
    }
    return reports, report
