"""Shared CLI and web entry points for planning and auditing a run."""

from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from .control import Nominal, rollout
from .geometry import SCENES
from .model import Plant
from .optimize import Plan, optimize

ROOT = Path(__file__).resolve().parent.parent
DIRECTIONS = {"open": 1, "slalom": 1, "gates": -1, "keyhole": -1}
PRESETS = tuple(key for key in SCENES if key != "open")


class SearchExhausted(RuntimeError):
    pass


@dataclass(frozen=True)
class Request:
    scene: str = "slalom"
    duration: float | None = None
    torque: float | None = None
    obstacles: float = 1.
    width: float = 1.
    kick: float = .003
    kick_phase: str = "balance"
    method: str = "hybrid"
    controller: str = "nonlinear"
    direction: str = "auto"
    cold: bool = False

    def __post_init__(self):
        for value, options in (
            (self.scene, SCENES), (self.method, ("hybrid", "shooting", "collocation")),
            (self.controller, ("nonlinear", "tvlqr", "feedforward")),
            (self.kick_phase, ("swing", "balance")),
            (self.direction, ("auto", "positive", "negative")),
        ):
            if not isinstance(value, str) or value not in options:
                raise ValueError("Unknown scene, method, controller, phase, or direction")
        for value, limits in (
            (self.duration if self.duration is not None else SCENES[self.scene].duration, (1.2, 4.5)),
            (self.torque if self.torque is not None else SCENES[self.scene].torque_max, (3., 24.)),
            (self.obstacles, (.55, 1.35)), (self.width, (.85, 1.20)), (self.kick, (0., .012)),
        ):
            if type(value) not in (float, int) or not limits[0] <= value <= limits[1]:
                raise ValueError(f"Numeric parameter must be in [{limits[0]}, {limits[1]}]")
        if type(self.cold) is not bool:
            raise ValueError("cold must be a boolean")

    def setup(self):
        base = SCENES[self.scene]
        return replace(
            base, duration=base.duration if self.duration is None else self.duration,
            torque_max=base.torque_max if self.torque is None else self.torque,
            walls=(tuple(x * self.width for x in base.walls[0]), base.walls[1]),
            disks=tuple((x, y, r * self.obstacles) for x, y, r in base.disks),
        )

    def directions(self):
        first = DIRECTIONS[self.scene]
        return {"auto": (first, -first), "positive": (1,), "negative": (-1,)}[self.direction]


def load_seed(name, direction):
    path = ROOT / "seeds" / f"{name}.json"
    if not path.is_file():
        return None
    seed = json.loads(path.read_text(encoding="utf-8"))
    factor = direction * seed["direction"]
    return Plan(np.asarray(seed["time"]), factor * np.asarray(seed["state"]),
                factor * np.asarray(seed["torque"]), "seed", 0, 0., 0., False, "Seed")


def feasible(plan):
    return plan.defect < 2e-6 and plan.slack > -2e-6


def design(plant, scene, direction, method, warm):
    iterations = 0
    continued = warm is None

    def solve(seed, algorithm="collocation", mesh=32, iterations_max=110, restore=True, route=0,
              environment=scene, coarse_path=False):
        nonlocal iterations
        plan = optimize(plant, environment, intervals=mesh, direction=direction, method=algorithm,
                        warm=seed, seed=route, restore=restore, max_iterations=iterations_max,
                        substeps=10, coarse_path=coarse_path)
        iterations += plan.iterations
        return plan

    if continued:
        reach = max(1., sum(plant.lengths) + plant.radius + .02)
        open_scene = replace(scene, walls=((-reach, reach), (-reach, reach)), disks=())
        warm = solve(None, restore=False, environment=open_scene, coarse_path=True)
        configurations = [
            replace(scene, disks=()),
            *(replace(scene, disks=tuple((x, y, f * r) for x, y, r in scene.disks))
              for f in (.65, .85, 1.) if scene.disks),
        ]
        for environment in configurations:
            # Keep this continuation on a small stencil. The final solve always
            # uses the full path stencil and an independent continuous audit.
            warm = solve(warm, environment=environment, iterations_max=170, coarse_path=True)
            if not feasible(warm):
                warm = solve(warm, environment=environment, iterations_max=170, coarse_path=True)
            if warm.defect > .06 or warm.slack < -.03:
                break

    if method == "hybrid":
        algorithm, mesh = "shooting", max(46, len(warm.time) - 1)
        if not continued:
            coarse = solve(warm, mesh=36, iterations_max=65)
            if feasible(coarse) or (coarse.defect < .005 and coarse.slack > -.004):
                warm = coarse
    elif method == "collocation":
        algorithm, mesh = "collocation", 68
    else:
        algorithm, mesh = "shooting", max(46, len(warm.time) - 1)

    baseline = solve(warm, algorithm, mesh, 115)
    if not feasible(baseline):
        baseline = solve(baseline, algorithm, mesh, 85)
    if not feasible(baseline):
        return baseline, None, iterations

    # Keep an independently checkable feasible plan if effort polishing stalls.
    polished = solve(baseline, algorithm, mesh, 14 if method == "collocation" else 32, restore=False)
    if not feasible(polished):
        polished = solve(polished, algorithm, mesh, 18)
    if not feasible(polished) or effort(polished) >= effort(baseline):
        polished = None
    return baseline, polished, iterations


def effort(plan):
    a, b = plan.torque[:-1], plan.torque[1:]
    return float(np.sum(np.diff(plan.time) * (a*a + a*b + b*b) / 3))


def solve_experiment(request, *, tolerance=2e-9, plant=None):
    plant = Plant() if plant is None else plant
    scene = request.setup()
    start = perf_counter()
    attempts = []
    fallback = None
    for direction in request.directions():
        if not scene.endpoints_fit(plant, direction):
            continue
        seed = None if request.cold else load_seed(request.scene, direction)
        base, improved, iterations = design(plant, scene, direction, request.method, seed)
        attempts.append({"direction": direction, "defect": base.defect, "slack": base.slack,
                         "iterations": iterations})
        if not feasible(base):
            continue

        for plan in (improved, base):
            if plan is None:
                continue
            nominal = Nominal(plant, plan)
            defect = nominal.error
            if max(defect[:3]) > .006 or max(defect[3:]) > .09:
                continue
            run = rollout(plant, scene, plan, kick=request.kick,
                          kick_phase=request.kick_phase, mode=request.controller,
                          tolerance=tolerance, nominal=nominal)
            outcome = (plant, scene, plan, run, defect, attempts, perf_counter() - start)
            if (run.certified and run.settled) or request.controller == "feedforward":
                return outcome
            if fallback is None:
                fallback = outcome
        # A verified nominal plan with a failing disturbed rollout remains useful
        # for diagnosis. Try the other direction only after exhausting nominal plans.
        if fallback is not None:
            return fallback
    if not attempts:
        raise ValueError("A prescribed endpoint violates geometry or a joint limit")
    best = min(attempts, key=lambda a: a["defect"] + max(0., -a["slack"]))
    raise SearchExhausted(f"No validated trajectory found (scaled defect {best['defect']:.2g}, "
                          f"sampled slack {best['slack']:.2g})")


def payload(request, result):
    plant, scene, plan, run, defect, attempts, elapsed = result
    return {
        "request": asdict(request), "scene": asdict(scene), "plant": asdict(plant),
        "status": "passed" if run.certified and run.settled else "rollout_failed",
        "continuous_pass": run.certified, "settled": run.settled, "method": plan.method,
        "reference": {"time": plan.time.tolist(), "state": plan.state.tolist(),
                      "torque": plan.torque.tolist(), "scaled_slack": plan.slack},
        "switch_time": run.switch_time, "kick_time": run.kick_time,
        "time": run.time.tolist(), "state": run.state.tolist(),
        "joints": plant.joints(run.state[:, :3]).tolist(),
        "torque": run.torque.tolist(), "energy": run.energy.tolist(),
        "margins": run.margins.tolist(), "lower": run.lower.tolist(),
        "terminal_error": run.terminal_error.tolist(), "spectral_radius": run.spectral_radius,
        "local_replay_error": defect.tolist(), "scaled_defect": plan.defect,
        "effort": effort(plan), "solve_seconds": elapsed, "attempts": attempts,
    }
