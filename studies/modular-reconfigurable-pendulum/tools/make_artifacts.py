"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Modular reconfigurable pendulum",
    "preview": "Switch to parallel port",
    "camera": [
        -0.38,
        0.17
    ],
    "pairs": 9,
    "metrics": [
        "Mechanical energy (J)",
        "Latch load (N)",
        "Actuator work (J)",
        "Latch state"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
