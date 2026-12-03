"""Quantify spatial refinement and independent time integration."""
from experiment import simulate
from model import DENSITY


def diagnostics(cases):
    key = "Wave-aware traversal"
    coarse, fine = [cases[name]["metrics"] for name in (key, "Fine-mesh verification")]
    h = "final_material_coordinate_m"
    a = simulate(key, duration=1.8)["metrics"]
    b = simulate(key, duration=1.8, dt=.007, method="DOP853")["metrics"]
    return {"spatial_refinement_final_position_difference_m": abs(coarse[h]-fine[h]),
            "spatial_refinement_peak_load_difference_n": abs(
                coarse["peak_carriage_normal_load_n"]-fine["peak_carriage_normal_load_n"]),
            "independent_integration_difference_m": abs(a[h]-b[h]),
            "minimum_characteristic_transverse_wave_speed_mps":
            (fine["minimum_tension_n"]/DENSITY)**.5}
