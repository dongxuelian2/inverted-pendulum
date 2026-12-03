"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Multi-rod robotic juggling",
    "preview": "Three-rod staggered rotation",
    "camera": [
        -0.65,
        0.26
    ],
    "pairs": 6,
    "metrics": [
        "Rod mechanical energy (J)",
        "Total actuator demand (W)",
        "Actuator work (J)",
        "Captures"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
