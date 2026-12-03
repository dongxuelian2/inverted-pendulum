"""Bounded planar and spatial swing-up at matched deadlines."""

import argparse
from pathlib import Path

import casadi as ca
import numpy as np

from model import FORCE_LIMIT, Plant, chart_model


def optimize(plant, duration, count, area, planar=False, seed=None, target=None):
    # The planar subproblem eliminates the identically zero transverse variables.
    indices = [0, 2, 4, 6, 8, 10] if planar else list(range(12))
    controls = 1 if planar else 2
    embed = ca.DM(np.eye(12)[:, indices])
    step = duration/count
    opt = ca.Opti()
    states = opt.variable(len(indices), count+1)
    force = opt.variable(controls, count+1)
    x = embed@states
    u = ca.vertcat(force, ca.MX.zeros(1, count+1)) if planar else force
    start, end = np.zeros(12), np.zeros(12)
    if target is None:
        start[[2, 4]] = np.pi
    opt.subject_to(states[:, 0] == start[indices])
    opt.subject_to(states[:, -1] == end[indices])
    opt.subject_to(force[:, 0] == 0)
    opt.subject_to(force[:, -1] == 0)
    rhs, _ = chart_model(plant)
    f = rhs.map(count+1)(x, u)[indices, :]
    mid = (states[:, 1:] + states[:, :-1])/2 + step*(f[:, :-1]-f[:, 1:])/8
    umid = (u[:, 1:] + u[:, :-1])/2
    opt.subject_to(states[:, 1:] - states[:, :-1] ==
                   step*(f[:, :-1] + 4*rhs.map(count)(embed@mid, umid)[indices, :] + f[:, 1:])/6)
    for q, drive in ((x, u), (embed@mid, umid)):
        opt.subject_to(ca.sum1(drive**2) <= FORCE_LIMIT**2)
        opt.subject_to(ca.sum1((ca.diag(ca.DM(1/np.array(area)))@q[:2])**2) <= 1)
        opt.subject_to(opt.bounded(-25., q[[6, 8, 10], :], 25.))
        if not planar:
            opt.subject_to(opt.bounded(-1.30, q[[3, 5], :], 1.30))
            opt.subject_to(opt.bounded(-25., q[[7, 9, 11], :], 25.))
    power = ca.sum1(u*x[6:8, :])
    cost = (ca.sum2(ca.sqrt(power**2+.04))+.0015*ca.sumsqr(u))
    if target is not None:
        cost += 2800*ca.sumsqr(x[:2, :]-target)+.2*ca.sumsqr(x[2:6, :])
    opt.minimize(step*cost + .0003*ca.sumsqr(u[:, 1:]-u[:, :-1]))
    s = np.linspace(0, 1, count+1)
    g = np.outer(start, 1-s*s*(3-2*s))
    g[6:] = np.outer(start[:6], -6*s*(1-s)/duration)
    force_guess = np.zeros((2, count+1))
    if target is not None:
        g[:2] = target
    if seed is not None:
        old = np.linspace(0, 1, seed[0].shape[1])
        g = np.array([np.interp(s, old, row) for row in seed[0]])
        force_guess = np.array([np.interp(s, old, row) for row in seed[1]])
    elif target is None:
        g[0] = .25*np.sin(2*np.pi*s)**3
    if not planar and target is None:
        g[1] += .28*area[1]*np.sin(2*np.pi*s)**3
        g[3] += .24*np.sin(2*np.pi*s)**3
        g[5] -= .32*np.sin(2*np.pi*s)**3
    opt.set_initial(states, g[indices])
    opt.set_initial(force, force_guess[:controls])
    opt.solver("ipopt", {"expand": True, "print_time": False},
               {"print_level": 0, "max_iter": 1800, "tol": 1e-8,
                "acceptable_tol": 5e-7, "acceptable_iter": 6})
    result = opt.solve()
    return np.asarray(result.value(x)), np.asarray(result.value(u))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("duration", type=float)
    parser.add_argument("intervals", type=int)
    parser.add_argument("output", type=Path)
    parser.add_argument("--area", nargs=2, type=float, default=[1.10, .85])
    parser.add_argument("--planar", action="store_true")
    parser.add_argument("--seed", type=Path)
    args = parser.parse_args()
    seed = np.load(args.seed) if args.seed else None
    state, force = optimize(Plant(), args.duration, args.intervals, args.area, args.planar,
                            (seed["x"], seed["u"]) if seed is not None else None)
    np.savez(args.output, x=state, u=force, duration=args.duration, area=args.area)
    print(args.duration, args.planar, np.max(abs(state[1])), np.max(abs(state[[3, 5]])),
          flush=True)


if __name__ == "__main__":
    main()
