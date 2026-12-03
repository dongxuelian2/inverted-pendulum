"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Inverted pendulum on a flexible tightrope",
    "preview": "Wave-aware traversal",
    "camera": [
        -0.29,
        0.23
    ],
    "pairs": 23,
    "metrics": [
        "Mechanical energy (J)",
        "Minimum cable tension (N)",
        "Actuator work (J)",
        "Lean (rad)"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
