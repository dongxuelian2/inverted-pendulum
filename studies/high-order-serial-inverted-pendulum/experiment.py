"""Matched four-second trials and normalized mechanical-design search."""

from pathlib import Path
import numpy as np

from control import rollout
from model import Chain

HERE = Path(__file__).resolve().parent
DESIGN_IMPULSE = .00025
SEED_CASES = {"nominal": (0., True), "positive": (DESIGN_IMPULSE, True),
              "negative": (-DESIGN_IMPULSE, True), "open-loop": (DESIGN_IMPULSE, False)}


def load_reference(count):
    with np.load(HERE/"references.npz", allow_pickle=False) as reference:
        return reference[f"x{count}"], reference[f"u{count}"]


def simulate(count, impulse=0., feedback=True, method="DOP853", tolerance=1e-9):
    state, torque = load_reference(count)
    return rollout(Chain(count), state, torque, 4., impulse, feedback,
                   method=method, tolerance=tolerance)


def design_search():
    """Search rod taper at fixed total length and mass."""
    plant = Chain(5)
    records = []
    for a in [.6, .8, 1., 1.2, 1.4]:
        for b in [.6, .8, 1., 1.2, 1.4]:
            length = plant.length**a
            length *= sum(plant.length)/sum(length)
            mass = plant.mass**b
            mass *= sum(plant.mass)/sum(mass)
            candidate = Chain(5, length, mass)
            stats = candidate.diagnostics()
            # A modal horizon is more interpretable than conditioning of the
            # raw, unit-dependent controllability matrix.
            stats.update({"length_taper_exponent": a, "mass_taper_exponent": b,
                          "length_m": length.tolist(), "mass_kg": mass.tolist(),
                          "modal_design_score": (max(stats["undamped_growth_rates"])
                                                 /stats["min_modal_torque"])})
            records.append(stats)
    return sorted(records, key=lambda row: row["modal_design_score"])


def benchmark():
    nominal = {n: simulate(n) for n in range(1, 6)}
    disturbances = {(n, key): simulate(n, impulse, feedback)
                    for n in (4, 5) for key, (impulse, feedback) in SEED_CASES.items()
                    if key != "nominal"}
    refined = simulate(5, DESIGN_IMPULSE, method="RK45", tolerance=3e-12)
    delta = refined[1] - disturbances[5, "positive"][1]
    design = design_search()
    best = design[0]
    with np.load(HERE/"references.npz", allow_pickle=False) as refs:
        design_run = rollout(Chain(5, best["length_m"], best["mass_kg"]),
                             refs["x_design"], refs["u_design"], 4., DESIGN_IMPULSE)

    return nominal, disturbances, {
        "nominal": {n: run[-1] for n, run in nominal.items()},
        "disturbances": {f"{n}-{key}": run[-1] for (n, key), run in disturbances.items()},
        "modal_scaling": {n: Chain(n).diagnostics() for n in range(1, 6)},
        "mechanical_design_sweep": design,
        "optimized_taper_disturbed_run": design_run[-1],
        "independent_rk45_max_angle_difference_rad": float(np.max(abs(delta[:, :5]))),
    }
