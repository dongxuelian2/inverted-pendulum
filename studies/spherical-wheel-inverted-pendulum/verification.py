"""Independent tangent-contact law and trajectory duration search."""
from experiment import simulate, speed_search


def diagnostics(cases):
    key = "Curved terrain · feed-forward"
    base = cases[key]["metrics"]
    independent = simulate(key, contact_model="compliant", dt=.030)["metrics"]
    numeric = simulate(key, contact_model="kkt", dt=.013)["metrics"]
    return {"rolling_linear_solve_and_step_difference_m":
            abs(base["rms_tracking_m"]-numeric["rms_tracking_m"]),
            "regularized_contact_metrics": independent, "trajectory_duration_search": speed_search(),
            "regularized_contact_rms_tracking_difference_m":
            abs(base["rms_tracking_m"]-independent["rms_tracking_m"])}
