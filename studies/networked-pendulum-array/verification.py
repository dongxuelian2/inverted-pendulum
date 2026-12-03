"""Layout obstructions and sampled-integration validation."""
from experiment import simulate, layouts


def diagnostics(cases):
    key = "50 rods · ring impulse"
    a = cases[key]["metrics"]
    b = simulate(key, dt=.025)["metrics"]
    c = simulate(key, dt=.00625)["metrics"]
    return {"layout_scan": layouts(), "independent_inverse_replay_defect_j": b["energy_defect_j"],
            "independent_final_rms_difference_rad": abs(a["final_rms_rad"]-b["final_rms_rad"]),
            "half_step_final_rms_difference_rad": abs(a["final_rms_rad"]-c["final_rms_rad"])}
