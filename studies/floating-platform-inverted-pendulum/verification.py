"""Frequency response, radiation model cross-check and long-run verification."""
from experiment import simulate, frequency_response


def diagnostics(cases):
    name = "Random sea · predictive"
    standard = cases[name]["metrics"]
    fine = simulate(name, dt=.019, method="RK45")["metrics"]
    long = simulate("Same sea · radiation-memory verification", duration=48., dt=.05)["metrics"]
    return {"independent_roll_pitch_heave_rms_difference":
            [abs(a-b) for a, b in zip(standard["hull_motion_rms"], fine["hull_motion_rms"])],
            "closed_loop_frequency_sweep": frequency_response(), "long_memory_model_run_s": 48.,
            "long_memory_model_world_lean_rms_rad": long["world_lean_rms_rad"],
            "long_memory_model_energy_defect_j": long["energy_defect_j"]}
