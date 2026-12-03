"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Hopping spring-leg inverted pendulum",
    "preview": "Forward · tiered platforms",
    "camera": [
        -0.1,
        0.08
    ],
    "pairs": 6,
    "metrics": [
        "Mechanical energy (J)",
        "Actuator work (J)",
        "Leg compression (m)",
        "Torso pitch (rad)"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
