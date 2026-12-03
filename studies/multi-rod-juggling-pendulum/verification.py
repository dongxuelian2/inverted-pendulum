"""Reproduce ballistic capture with an independent ODE integrator."""
from experiment import schedule_search, simulate


def diagnostics(cases):
    name = "Three-rod staggered rotation"
    analytic = simulate(name, duration=2.65, dt=.037)["metrics"]
    numeric = simulate(name, duration=2.65, dt=.037, independent=True)["metrics"]
    capture = lambda result: [e["impulse_ns"] for e in result["events"] if e["type"] == "capture"]
    pairs = list(zip(capture(analytic), capture(numeric), strict=True))
    return {"launch_schedule_search": schedule_search(),
            "maximum_independent_capture_impulse_difference_ns": max(abs(a-b) for a, b in pairs),
            "independently_verified_captures": len(pairs),
            "capture_velocity_residual":
            max(event["velocity_defect"] for event in cases[name]["metrics"]["events"]
                if event["type"] == "capture")}
