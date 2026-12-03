"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Wave-driven floating-platform inverted pendulum",
    "preview": "Random sea · joint feedback",
    "camera": [
        -0.61,
        0.53
    ],
    "pairs": 5,
    "metrics": [
        "Mechanical energy (J)",
        "Generalized wave load (norm)",
        "Electrical energy proxy (J)",
        "World lean (rad)"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
