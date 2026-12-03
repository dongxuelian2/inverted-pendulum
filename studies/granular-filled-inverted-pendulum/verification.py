"""Independent contact integration and one-coordinate material sweep."""
from experiment import simulate, sweep


def diagnostics(cases):
    key = "Granular · 28 discs"
    fine = simulate(key, dt=.00055)["metrics"]
    independent = simulate(key, duration=2.2, dt=.0011, independent=True)["metrics"]
    standard = simulate(key, duration=2.2, dt=.0011)["metrics"]
    spatial = simulate(key, dt=.00074, settings=(72, .48, .48, .08, "granular", False),
                       radius_scale=(28/72)**.5)["metrics"]
    measures = ["absolute_work_j", "collision_heat_j", "final_abs_lean_rad"]
    return {"material_sweep": sweep(), "finer_step_metrics": fine,
            "matched_bulk_fill_finer_discs": spatial,
            "independent_integrator_differences": {p: abs(standard[p]-independent[p]) for p in measures},
            "full_horizon_step_refinement_differences":
            {p: abs(fine[p]-cases[key]["metrics"][p]) for p in measures}}
