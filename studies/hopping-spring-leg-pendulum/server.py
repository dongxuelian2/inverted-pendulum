"""Run the study's local simulation and visualization server."""
from pathlib import Path
import sys

STUDY = Path(__file__).resolve().parent
sys.path.insert(0, str(STUDY.parents[1] / "shared" / "study_visualization"))
from lab_server import serve

from experiment import SCENARIOS, simulate


if __name__ == "__main__":
    serve(STUDY, SCENARIOS, simulate)
