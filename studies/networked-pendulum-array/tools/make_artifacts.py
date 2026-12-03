"""Rebuild experiment metrics and numerical playback from the study model."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(STUDY), str(STUDY.parents[1] / "shared" / "study_visualization")]
from artifacts import export
from experiment import SCENARIOS, simulate
from verification import diagnostics

METADATA = {
    "title": "Large-scale networked inverted pendulum array",
    "preview": "50 rods · ring impulse",
    "camera": [
        -0.5,
        0.56
    ],
    "pairs": 50,
    "metrics": [
        "Mechanical energy (J)",
        "Array RMS angle (rad)",
        "Actuator work (J)",
        "Failure flag"
    ]
}


if __name__ == "__main__":
    cases = {}
    for scenario in SCENARIOS:
        print(scenario, flush=True)
        cases[scenario] = simulate(scenario)
    export(STUDY, METADATA, cases, diagnostics(cases))
