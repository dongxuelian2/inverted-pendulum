"""Command-line entry point. Run from the study directory."""

import argparse
import json
import os
from pathlib import Path

# Small dense SQP subproblems benefit from avoiding threaded BLAS overhead.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

from .experiment import PRESETS, Request, SearchExhausted, payload, solve_experiment
from .server import serve


def main():
    parser = argparse.ArgumentParser(description="Single-input triple pendulum laboratory")
    commands = parser.add_subparsers(dest="command", required=True)
    web = commands.add_parser("serve", help="Run the local SVG experiment server")
    web.add_argument("--port", type=int, default=8765)
    solve = commands.add_parser("solve", help="Plan, simulate and audit a trajectory")
    solve.add_argument("--scene", choices=(*PRESETS, "open"), default="slalom")
    solve.add_argument("--duration", type=float)
    solve.add_argument("--torque", type=float)
    solve.add_argument("--obstacles", type=float, default=1.)
    solve.add_argument("--width", type=float, default=1.)
    solve.add_argument("--kick", type=float, default=.003)
    solve.add_argument("--kick-phase", choices=("swing", "balance"), default="balance")
    solve.add_argument("--method", choices=("hybrid", "shooting", "collocation"), default="hybrid")
    solve.add_argument("--controller", choices=("nonlinear", "tvlqr", "feedforward"),
                       default="nonlinear")
    solve.add_argument("--direction", choices=("auto", "positive", "negative"), default="auto")
    solve.add_argument("--cold", action="store_true")
    solve.add_argument("--output", type=Path)
    args = vars(parser.parse_args())
    if args.pop("command") == "serve":
        serve(args["port"])
        return 0
    output = args.pop("output")
    try:
        request = Request(**args)
        result = payload(request, solve_experiment(request))
    except (SearchExhausted, ValueError, RuntimeError) as error:
        parser.exit(2, f"{error}\n")
    if output is not None:
        output.write_text(json.dumps(result, allow_nan=False, separators=(",", ":")), encoding="utf-8")
    fields = ("status", "method", "lower", "terminal_error", "local_replay_error",
              "scaled_defect", "effort", "spectral_radius", "solve_seconds")
    print(json.dumps({key: result[key] for key in fields}, indent=2, allow_nan=False))
    return 0 if result["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
