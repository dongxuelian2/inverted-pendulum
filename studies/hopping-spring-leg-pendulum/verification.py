"""Return-map stability, stiffness scan, and integration refinement."""
from experiment import simulate, orbit, spring_sweep


def diagnostics(cases):
    key = "Forward · tiered platforms"
    report = cases[key]["metrics"]
    fine = simulate(key, dt=.006, method="RK45")["metrics"]
    alternate = simulate(key, dt=.009, hardening=.24)["metrics"]
    perturbed = simulate(key, disturbance=.6)["metrics"]
    return {"apex_return_map": orbit(), "spring_design_sweep": spring_sweep(),
            "independent_landing_count": fine["touchdowns"],
            "hardening_leg_landings": alternate["touchdowns"],
            "hardening_leg_distance_difference_m": abs(alternate["final_x_m"]-report["final_x_m"]),
            "hardening_leg_energy_defect_j": alternate["energy_defect_j"],
            "independent_distance_difference_m": abs(fine["final_x_m"]-report["final_x_m"]),
            "disturbed_landings": perturbed["touchdowns"],
            "disturbed_final_distance_m": perturbed["final_x_m"]}
