"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Spherical-wheel inverted pendulum on curved terrain",
    "preview": "Curved terrain · feed-forward",
    "camera": [
        -0.49,
        0.53
    ],
    "pairs": 2,
    "metrics": [
        "Mechanical energy (J)",
        "Tracking error (m)",
        "Actuator work (J)",
        "World lean (rad)"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
