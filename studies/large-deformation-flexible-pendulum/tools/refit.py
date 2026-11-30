"""Refine the saved common-deadline trajectories and report solver certificates."""

import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from experiment import CASES, DEADLINE, ROOT, load_seeds
from model import Beam
from optimize import plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--intervals", type=int, default=64)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("case", choices=[*CASES, "softer", "two_modes"])
    args = parser.parse_args()
    cases = {**CASES, "softer": (3, .11, "work"), "two_modes": (2, .18, "work")}
    n, rigidity, objective = cases[args.case]
    reference = plan(Beam(modes=n, stiffness=rigidity, quadrature=10), DEADLINE,
                     args.intervals, load_seeds()[args.case], objective=objective)
    args.output.write_text(json.dumps(reference, separators=(",", ":")) + "\n")
    print(f"{args.case}: {reference['status']}, residual {reference['constraint_residual']:.2e}, "
          f"objective {reference['objective']:.6f}")


if __name__ == "__main__":
    main()
