"""Reproduce the capture, winding validation, and actuator-layout comparisons."""

from dataclasses import replace
import numpy as np

from control import Scenario, UPRIGHT, WEIGHT, rollout, workspace
from model import CoilArray

SCENARIOS = {
    "tracking": Scenario(),
    "winding": replace(Scenario(), true_winding=True),
    "capture": replace(Scenario(), tilt_degrees=37., tracking=False, kick=0.),
}


def layout_comparison():
    from itertools import product
    positions = list(product((-.007, 0., .007), repeat=3))
    tilts = [0., 17., 32.]
    designs = {"three rings": CoilArray(),
               "two rings": CoilArray(heights=(-.055, .055), tilts=(.33, .33)),
               "closer three rings": CoilArray(ring_radius=.037),
               "wider three rings": CoilArray(ring_radius=.045)}
    result = {}
    for name, design in designs.items():
        rows = workspace(design, positions, tilts)
        feasible = [r for r in rows if r["trim_defect_N"] < 1e-6 and r["trim_power_W"] < 400.]
        result[name] = {
            "feasible_trim_count": len(feasible),
            "point_count": len(rows),
            "central_upright": rows[3*(len(positions)//2)],
            "lowest_weighted_rank_margin": min(r["min_weighted_wrench_singular_value"] for r in rows),
        }
    return result


def field_crosscheck():
    from scipy.spatial.transform import Rotation
    center_field = CoilArray().quadrature(20)
    fine_field = CoilArray().quadrature(80)
    winding_field = CoilArray().quadrature(48, winding=True)
    rows = []
    for position, degrees in [([0., 0., 0.], 0.), ([.007, -.005, .005], 18.),
                               ([-.007, 0., -.006], -28.)]:
        p = np.array(position)
        q = UPRIGHT if not degrees else np.roll(Rotation.from_euler("y", degrees,
                                                                    degrees=True).as_quat(), 1)
        low = center_field.wrench(p, q)
        fine = fine_field.wrench_from_energy(p, q)
        winding = winding_field.wrench_from_energy(p, q)
        relative_error = lambda a, b: float(np.linalg.norm(WEIGHT[:, None]*(a-b))
                                            /np.linalg.norm(WEIGHT[:, None]*b))
        rows.append({"position_m": position, "tilt_degrees": degrees,
                     "quadrature_gradient_error": relative_error(low, fine),
                     "winding_pack_error": relative_error(low, winding)})
    return rows


def benchmark():
    runs = {name: rollout(scene) for name, scene in SCENARIOS.items()}
    refined = rollout(SCENARIOS["tracking"], substeps=4)
    raw, reference = runs["tracking"][1], refined[1]
    convergence = {
        "max_position_difference_m": float(np.max(np.linalg.norm(raw[:, :3]-reference[:, :3], axis=1))),
        "bus_energy_difference_J": abs(runs["tracking"][-1]["signed_bus_energy_J"]
                                       -refined[-1]["signed_bus_energy_J"]),
    }
    return runs, {"scenarios": {key: value[-1] for key, value in runs.items()},
                  "layout_search": layout_comparison(), "field_validation": field_crosscheck(),
                  "integrator_refinement": convergence}
