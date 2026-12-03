"""Sparse trajectory optimization with bounded base torque and power."""

import argparse
from pathlib import Path

import casadi as ca
import numpy as np

from model import Chain, CLEARANCE, POWER_LIMIT, SPEED_LIMIT, segment_clearance


def optimize(plant, duration, intervals, guess=None, constrain_clearance=True):
    n = plant.n
    step = duration / intervals
    opt = ca.Opti()
    x = opt.variable(2*n, intervals + 1)
    u = opt.variable(1, intervals + 1)
    opt.subject_to(x[:, 0] == 0)
    opt.subject_to(x[:, -1] == plant.goal)
    opt.subject_to(u[0] == 0)
    opt.subject_to(u[-1] == 0)

    def limits(states, torques):
        opt.subject_to(opt.bounded(-plant.limit, torques, plant.limit))
        opt.subject_to(opt.bounded(-POWER_LIMIT, torques * states[n, :], POWER_LIMIT))
        opt.subject_to(opt.bounded(-.90*SPEED_LIMIT, states[n:, :], .90*SPEED_LIMIT))
        # An angular envelope preserves adjacent links' order at the bearings.
        relative = ca.DM(plant.relation) @ states[:n, :]
        opt.subject_to(opt.bounded(-4*np.pi, relative[0, :], 4*np.pi))
        if n >= 2:
            opt.subject_to(opt.bounded(-2.98, relative[1:, :], 2.98))

    f = plant.f.map(intervals + 1)(x, u)
    a, b = x[:, :-1], x[:, 1:]
    mid = (a + b)/2 + step*(f[:, :-1] - f[:, 1:])/8
    umid = (u[:, :-1] + u[:, 1:])/2
    opt.subject_to(b - a == step * (f[:, :-1] + 4*plant.f.map(intervals)(mid, umid)
                                     + f[:, 1:])/6)
    limits(x, u)
    limits(mid, umid)
    s = np.linspace(0., 1., intervals+1)
    if guess is None:
        position = np.tile(np.pi*s*s*(3-2*s), (n, 1))
        velocity = np.tile(6*np.pi*s*(1-s)/duration, (n, 1))
        x_guess, u_guess = np.vstack([position, velocity]), np.zeros_like(s)
    else:
        x_old, u_old = guess
        s_old = np.linspace(0., 1., x_old.shape[1])
        x_guess = np.array([np.interp(s, s_old, row) for row in x_old])
        u_guess = np.interp(s, s_old, u_old)

    if n >= 3 and constrain_clearance:
        # A warm-started certificate fixes one separating normal per pair and sample.
        states = ca.horzcat(x, mid)
        approximate = np.hstack([x_guess, (x_guess[:, :-1] + x_guess[:, 1:])/2])
        nodes = [ca.MX.zeros(2, states.shape[1])]
        for j, length in enumerate(plant.length):
            direction = ca.vertcat(ca.sin(states[j, :]), -ca.cos(states[j, :]))
            nodes.append(nodes[-1] + length*direction)
        points = np.array([plant.points(q).T for q in approximate[:n].T])
        for i in range(n - 2):
            for j in range(i + 2, n):
                possible = np.linspace(-np.pi, np.pi, 64, endpoint=False)
                direction = np.c_[np.cos(possible), np.sin(possible)]
                differences = np.stack([points[:, :, t] - points[:, :, s]
                                        for s in (i, i+1) for t in (j, j+1)], axis=1)
                margins = np.min(differences @ direction.T, axis=1)
                normal = ca.DM(direction[np.argmax(margins, axis=1)].T)
                for source in (i, i + 1):
                    for target in (j, j + 1):
                        opt.subject_to(ca.sum1(normal * (nodes[target] - nodes[source]))
                                       >= CLEARANCE + .10)

    power = u * x[n, :]
    opt.minimize(step * (ca.sumsqr(u/plant.limit) + .15*ca.sumsqr(power/POWER_LIMIT))
                 + .002*ca.sumsqr((u[:, 1:] - u[:, :-1])/plant.limit))
    opt.set_initial(x, x_guess)
    opt.set_initial(u, u_guess)
    opt.solver("ipopt", {"expand": True, "print_time": False},
               {"print_level": 0, "max_iter": 1400, "tol": 1e-8,
                "acceptable_tol": 1e-7, "acceptable_iter": 7})
    solution = opt.solve()
    return solution.value(x), solution.value(u)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("links", type=int)
    parser.add_argument("duration", type=float)
    parser.add_argument("intervals", type=int)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=Path)
    parser.add_argument("--ignore-clearance", action="store_true")
    args = parser.parse_args()
    plant = Chain(args.links)
    seed = np.load(args.seed) if args.seed else None
    guess = (seed["x"], seed["u"]) if seed is not None else None
    states, torques = optimize(plant, args.duration, args.intervals, guess,
                               not args.ignore_clearance)
    np.savez(args.output, x=states, u=torques, duration=args.duration)
    print(args.links, args.duration, args.intervals,
          min(segment_clearance(plant.points(q)) for q in states[:plant.n].T),
          np.max(np.abs(torques)), flush=True)


if __name__ == "__main__":
    main()
