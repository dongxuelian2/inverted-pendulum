"""Solve, independently verify and export a browser replay."""
import argparse
import json
from pathlib import Path
from .model import Plant
from .control import plan, rollout
from .render import replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--order", type=int, choices=[1, 2, 3], required=True)
    parser.add_argument("--base", choices=["fixed", "cart", "both"], default="both")
    parser.add_argument("--duration", type=float, default=4.)
    parser.add_argument("--intervals", type=int)
    parser.add_argument("--kick", type=float, default=0.)
    parser.add_argument("--open-loop", action="store_true")
    parser.add_argument("--rtol", type=float, default=1e-9)
    parser.add_argument("--output", type=Path, help="write interactive HTML replay")
    parser.add_argument("--json", type=Path, help="write numerical trajectories and audit")
    a = parser.parse_args()
    cases = []
    passed = True
    for base in (["fixed", "cart"] if a.base == "both" else [a.base]):
        p = Plant(a.order, base == "cart")
        try:
            X, U = plan(p, a.duration, a.intervals)
            t, z, u, metrics = rollout(p, X, U, a.duration, a.kick,
                                       not a.open_loop, a.rtol)
        except (RuntimeError, ValueError) as e:
            print(f"{base}: {e}")
            passed = False
            continue
        print(json.dumps({"base": base, **metrics}, indent=2))
        cases.append({"base": base, "length": p.length.tolist(),
                      "t": t.tolist(), "z": z.tolist(), "u": u.tolist(),
                      "metrics": metrics, "duration": a.duration})
        passed &= metrics["passed"]
    if a.output and cases:
        a.output.write_text(replay(cases), encoding="utf-8")
    if a.json and cases:
        a.json.write_text(json.dumps(cases), encoding="utf-8")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
