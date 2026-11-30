"""Replay controls, quantify actuator work and verify sampled constraints."""

from dataclasses import dataclass, field
import json
import math
from pathlib import Path

import numpy as np

from control import Controller, height_profile
from model import (DOWN, LIMITS, MODES, NO_SPRING, PARAMS, UP, actuator_command,
                   cart_impulse, energies, powers, rk4)

ROOT = Path(__file__).resolve().parent
BALANCE_STEP = 0.02
SCENARIOS = ("fast", "work", "disturbed", "height")
CAPTURE = np.array([0.025, np.deg2rad(2), 0.008, 0.08, 0.18, 0.065])


@dataclass
class Rollout:
    time: list = field(default_factory=list)
    states: list = field(default_factory=list)
    command: list = field(default_factory=list)
    work: list = field(default_factory=list)
    energy: list = field(default_factory=list)
    events: list = field(default_factory=list)
    impulse_work: list = field(default_factory=list)
    arrival: float = 0.
    arrival_index: int = 0


def references():
    return json.loads((ROOT / "seeds" / "references.json").read_text())


def power_integrands(state, force, p):
    power = powers(state, force, p)
    _, _, s, _, omega, speed = state
    coupling = p.slider_mass * (p.length + 2 * s) * omega**2 * speed
    release = max(0., -p.stiffness * s * speed)
    return np.r_[power, np.abs(power[:2]), np.maximum(power[:2], 0), coupling, release]


def simulate(mode, reference, scenario, subdivisions=10, feedback=True, initial=DOWN, p=PARAMS):
    controller = Controller(mode, reference["duration"], reference["forces"], p, BALANCE_STEP)
    result = Rollout()
    state = initial.copy()
    time = 0.
    integral = np.zeros(9)
    external_work = 0.

    def record(force):
        result.time.append(time)
        result.states.append(state)
        result.command.append(force)
        result.work.append(integral)
        result.energy.append(energies(state, p))
        result.impulse_work.append(external_work)

    def hold(command, duration):
        nonlocal state, time, integral
        # Record both sides of a command change. The midpoint enters Simpson
        # quadrature, which never straddles a command change or impulse.
        force = actuator_command(state, command, mode)
        left_power = power_integrands(state, force, p)
        record(force)
        step = duration / subdivisions
        for _ in range(subdivisions):
            middle = rk4(state, command, mode, step / 2, p, bounded=True)
            middle_force = actuator_command(middle, command, mode)
            middle_power = power_integrands(middle, middle_force, p)
            state = rk4(middle, command, mode, step / 2, p, bounded=True)
            force = actuator_command(state, command, mode)
            right_power = power_integrands(state, force, p)
            integral = integral + step / 6 * (left_power + 4 * middle_power + right_power)
            left_power = right_power
            time += step
            record(force)

    def impulse(strength):
        nonlocal state, external_work
        before = energies(state, p).sum()
        state = cart_impulse(state, strength, p)
        external_work += energies(state, p).sum() - before
        result.events.append((time, strength))

    for index, nominal in enumerate(controller.commands):
        if scenario == "disturbed" and index == round(len(controller.commands) * 0.42):
            impulse(0.22)
        hold(controller.track(state, index) if feedback else nominal, controller.step)
    result.arrival_index = len(result.time) - 1
    result.arrival = time

    tail = 4.8 if scenario == "height" else 1.4
    for index in range(round(tail / BALANCE_STEP)):
        elapsed = index * BALANCE_STEP
        if scenario == "height" and index == 59:
            impulse(0.34)
        target = height_profile(elapsed) if scenario == "height" else (0., 0., 0.)
        hold(controller.stabilize(state, target), BALANCE_STEP)
    return result


def balance_time(run):
    """First entry followed by 0.30 s continuously inside the sampled band."""
    times = np.array(run.time)
    states = np.array(run.states)
    inside = np.all(np.abs(states) <= CAPTURE, axis=1)
    entered = math.inf
    for time, valid in zip(times, inside):
        if not valid:
            entered = math.inf
        elif math.isinf(entered):
            entered = time
        elif time - entered >= 0.30 - 1e-10:
            return entered
    return None


def constraint_peaks(run):
    state = np.array(run.states)
    force = np.array(run.command)
    maxima = np.max(np.abs(state[:, [0, 3, 2, 5]]), axis=0)
    force_max = np.max(np.abs(force), axis=0)
    power_max = np.max(np.abs(force * state[:, [3, 5]]), axis=0)
    return np.r_[maxima, force_max, power_max]


def limit_values():
    return np.array([LIMITS.travel, LIMITS.speed, LIMITS.radial_travel, LIMITS.radial_speed,
                     LIMITS.cart_force, LIMITS.radial_force, LIMITS.cart_power, LIMITS.radial_power])


def energy_residual(run):
    energy = np.sum(run.energy, axis=1)
    work = np.array(run.work)
    return float(np.max(np.abs(energy - energy[0] - work[:, 0] - work[:, 1]
                               + work[:, 2] - run.impulse_work)))


def metrics(run):
    stop = run.arrival_index
    work = run.work[stop]
    states = np.array(run.states)
    swing = states[:stop + 1]
    tail = states[stop:]
    return {
        "time": run.arrival,
        "capture": balance_time(run),
        "peak_force": np.max(np.abs(np.array(run.command[:stop + 1])), axis=0).tolist(),
        "work": work[3:5].tolist(),
        "positive_work": work[5:7].tolist(),
        "work_after_swing": (run.work[-1][3:5] - work[3:5]).tolist(),
        "terminal_error": float(np.max(np.abs(run.states[stop]))),
        "radius_range": [float(tail[:, 2].min()), float(tail[:, 2].max())],
        "swing_radius_range": [float(swing[:, 2].min()), float(swing[:, 2].max())],
        "tail_angle_deg": float(np.rad2deg(np.max(np.abs(tail[:, 1])))),
        "spring_peak": float(np.max(np.array(run.energy[:stop + 1])[:, 2])),
        "spring_release": float(work[8]),
        "radial_coupling_work": float(work[7]),
        "final_error": float(np.max(np.abs(run.states[-1]))),
        "constraint_ratio": float(np.max(constraint_peaks(run) / limit_values())),
        "energy_residual": energy_residual(run),
    }


def radial_release(p=PARAMS):
    """Sample unpowered slider motion after release at upright and s = 0.10 m."""
    time = np.linspace(0., 12., 6001)
    state = UP.copy()
    state[2] = 0.10
    trajectory = [state]
    for step in np.diff(time):
        state = rk4(state, np.zeros(2), "passive", step, p)
        trajectory.append(state)
    radial_state = np.array(trajectory)[:, [2, 5]]
    outside = np.flatnonzero(np.any(np.abs(radial_state) > [0.005, 0.03], axis=1))
    settles = None if outside[-1] == len(time) - 1 else float(time[outside[-1] + 1])
    return {"settles": settles, "radial_state_at_12s": radial_state[-1].tolist(),
            "peak_radial_speed": float(np.abs(radial_state[:, 1]).max())}


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--references", type=Path)
    parser.add_argument("--subdivisions", type=int, default=10)
    args = parser.parse_args()
    stored = references() if args.references is None else json.loads(args.references.read_text())

    def replay(mode, reference, scenario, **kwargs):
        return metrics(simulate(mode, reference, scenario, args.subdivisions, **kwargs))

    results = {}
    for scenario in SCENARIOS:
        group = "work" if scenario == "work" else "fast"
        results[scenario] = {
            mode: replay(mode, stored[group][mode], scenario) for mode in MODES
        }
    results["ablation"] = {
        group: replay("active", reference, group, p=NO_SPRING)
        for group, reference in stored["ablation"].items()
    }
    results["open_loop_swing"] = {
        mode: replay(mode, stored["fast"][mode], "disturbed", feedback=False) for mode in MODES
    }
    results["radial_release"] = {"spring": radial_release(), "no_spring": radial_release(NO_SPRING)}
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
