"""Independent integration and topology optimization metrics."""
from experiment import simulate, tangent_report, optimize_transfer


def diagnostics(cases):
    key = "Serial redocking"
    standard = cases[key]["metrics"]
    fine = simulate(key, dt=.006, method="DOP853")["metrics"]
    compliant = simulate(key, dt=.008, method="DOP853", collar=(18_000., 67.))["metrics"]
    capture = lambda result: next(event["time"] for event in result["events"]
                                  if event["kind"].endswith(" lock"))
    return {"projected_stabilizability": tangent_report(), "optimized_transfers": optimize_transfer(),
            "finite_stiffness_collar_metrics": compliant,
            "compliant_capture_time_difference_s": abs(capture(compliant)-capture(standard)),
            "independent_capture_time_difference_s": abs(capture(fine)-capture(standard)),
            "independent_work_difference_j": abs(fine["absolute_work_j"]-standard["absolute_work_j"])}
