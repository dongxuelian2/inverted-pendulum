"""Compute common-endpoint references with constrained multiple shooting."""

import argparse
import json
from pathlib import Path
import sys

import casadi as ca
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from model import DOWN, LIMITS, MODES, NO_SPRING, PARAMS, UP, dynamics

ROOT = Path(__file__).resolve().parents[1]


def optimize(mode, intervals, guess, deadline=None, p=PARAMS):
    varying = mode != "fixed"
    active = mode == "active"
    indices = [0, 1, 2, 3, 4, 5] if varying else [0, 1, 3, 4]
    opt = ca.Opti()
    states = opt.variable(len(indices), intervals + 1)
    forces = opt.variable(2 if active else 1, intervals)
    duration = opt.variable() if deadline is None else deadline
    step = duration / intervals

    z = ca.MX.sym("state", len(indices))
    u = ca.MX.sym("force", forces.shape[0])
    dt = ca.MX.sym("dt")
    full = list(z.nz) if varying else [z[0], z[1], 0, z[2], z[3], 0]
    command = (u[0], u[1] if active else 0)
    derivative = dynamics(full, command, mode, p, sin=ca.sin, cos=ca.cos)
    flow = ca.Function("flow", [z, u], [ca.vertcat(*(derivative[i] for i in indices))])

    def advance(z, dt):
        k1 = flow(z, u)
        k2 = flow(z + dt / 2 * k1, u)
        k3 = flow(z + dt / 2 * k2, u)
        k4 = flow(z + dt * k3, u)
        return z + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    midpoint = advance(z, dt / 2)
    endpoint = advance(midpoint, dt / 2)
    segment = ca.Function("segment", [z, u, dt], [midpoint, endpoint])
    mids, ends = segment.map(intervals)(states[:, :-1], forces, step)
    opt.subject_to(states[:, 0] == DOWN[indices])
    opt.subject_to(states[:, -1] == UP[indices])
    opt.subject_to(states[:, 1:] == ends)
    all_states = ca.horzcat(states, mids)
    for index, bound in ((0, LIMITS.travel), (3, LIMITS.speed)):
        opt.subject_to(opt.bounded(-0.96 * bound, all_states[indices.index(index), :], 0.96 * bound))
    if varying:
        for index, bound in ((2, LIMITS.radial_travel), (5, LIMITS.radial_speed)):
            opt.subject_to(opt.bounded(-0.96 * bound, all_states[index, :], 0.96 * bound))

    def channel(index, speed_index, max_force, max_power):
        force = forces[index, :]
        velocity = indices.index(speed_index)
        powers = tuple(force * state[velocity, :] for state in
                       (states[:, :-1], mids, states[:, 1:]))
        opt.subject_to(opt.bounded(-0.92 * max_force, force, 0.92 * max_force))
        for power in powers:
            opt.subject_to(opt.bounded(-0.92 * max_power, power, 0.92 * max_power))
        # Smooth absolute mechanical work, using Simpson quadrature.
        integrands = [ca.sqrt(power**2 + 0.03**2) for power in powers]
        work = step / 6 * ca.sum2(integrands[0] + 4 * integrands[1] + integrands[2])
        return work

    work = channel(0, 3, LIMITS.cart_force, LIMITS.cart_power)
    if active:
        work += channel(1, 5, LIMITS.radial_force, LIMITS.radial_power)
    slew = ca.sumsqr(forces[:, 1:] - forces[:, :-1])
    if deadline is None:
        opt.subject_to(opt.bounded(0.6, duration, 5.0))
        opt.minimize(duration + 0.0005 * work + 0.000015 * slew)
        opt.set_initial(duration, guess["duration"])
    else:
        opt.minimize(work + 0.0001 * slew)

    mesh = np.linspace(0, 1, intervals + 1)
    if "states" in guess:
        old_states = np.array(guess["states"]).T
        old_mesh = np.linspace(0, 1, old_states.shape[1])
        state_guess = np.array([np.interp(mesh, old_mesh, old_states[i]) for i in indices])
        old_forces = np.array(guess["forces"]).T
        control_mesh = (mesh[1:] + mesh[:-1]) / 2
        old_force_mesh = (old_mesh[1:] + old_mesh[:-1]) / 2
        force_guess = np.array([np.interp(control_mesh, old_force_mesh, row) for row in old_forces])
    else:
        theta = DOWN[1] * (1 - (3 * mesh**2 - 2 * mesh**3))
        omega = DOWN[1] * (6 * mesh**2 - 6 * mesh) / guess["duration"]
        x = guess["amplitude"] * (np.cos(2 * np.pi * mesh) - 1)
        speed = -guess["amplitude"] * 2 * np.pi * np.sin(2 * np.pi * mesh) / guess["duration"]
        state_guess = np.array([x, theta, 0 * x, speed, omega, 0 * x])[indices, :]
        force_guess = np.zeros((2, intervals))
    opt.set_initial(states, state_guess)
    opt.set_initial(forces, force_guess[:forces.shape[0]])
    opt.solver("ipopt", {"expand": True, "print_time": False},
               {"print_level": 0, "sb": "yes", "max_iter": 600, "tol": 2e-8})
    sol = opt.solve()
    full_states = np.zeros((6, intervals + 1))
    full_states[indices, :] = sol.value(states)
    full_forces = np.zeros((2, intervals))
    full_forces[:forces.shape[0], :] = np.array(sol.value(forces)).reshape(forces.shape)
    return {"duration": float(sol.value(duration)) if deadline is None else deadline,
            "objective": float(sol.value(opt.f)),
            "states": full_states.T.tolist(), "forces": full_forces.T.tolist()}


def best_solution(mode, intervals, candidates, deadline=None, p=PARAMS):
    outcomes = []
    for index, guess in enumerate(candidates):
        try:
            solution = optimize(mode, intervals, guess, deadline, p)
        except RuntimeError as error:
            print(mode, index, str(error).splitlines()[-1], flush=True)
        else:
            outcomes.append(solution)
            print(mode, index, round(solution["duration"], 6),
                  round(solution["objective"], 6), flush=True)
    if not outcomes:
        raise RuntimeError(f"No feasible solution for {mode}")
    return min(outcomes, key=lambda solution: solution["objective"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--intervals", type=int, default=128)
    parser.add_argument("--output", type=Path, default=ROOT / "seeds" / "references.json")
    args = parser.parse_args()
    references = {"fast": {}, "work": {}, "ablation": {}}
    templates = [{"duration": time, "amplitude": amplitude}
                 for time, amplitude in ((1.8, 0.18), (2.5, -0.25), (3.2, 0.27))]
    for mode in MODES:
        candidates = list(references["fast"].values()) + templates
        references["fast"][mode] = best_solution(mode, args.intervals, candidates)

    deadline = 2.5
    for mode in MODES:
        candidates = [references["fast"][mode], *references["work"].values(), templates[1]]
        references["work"][mode] = best_solution(mode, args.intervals, candidates, deadline)
    for group, horizon in (("fast", None), ("work", deadline)):
        candidates = list(references[group].values()) + templates[:2]
        references["ablation"][group] = best_solution(
            "active", args.intervals, candidates, horizon, p=NO_SPRING)

    # Feedback reconstructs nominal states by integrating the stored force sequences.
    for group in references.values():
        for solution in group.values():
            del solution["states"]
            del solution["objective"]
            solution["forces"] = np.round(solution["forces"], 10).tolist()
    args.output.write_text(json.dumps(references, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    main()
