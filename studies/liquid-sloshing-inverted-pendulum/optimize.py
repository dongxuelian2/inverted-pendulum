"""Cart-only torque generation through rigid, inhibited and mobile payloads."""

import argparse
import os
from pathlib import Path

import casadi as ca
import numpy as np

from model import FORCE_LIMIT, POWER_LIMIT, G, Hardware, ModalTank


def optimize(plant, duration, intervals, clearance=.004, suppression=0., seed=None,
             assist=0.):
    n, hw = plant.n, plant.hw
    opt = ca.Opti()
    x = opt.variable(2*n, intervals+1)
    u = opt.variable(1, intervals+1)
    scales = np.r_[1., 2., np.full(n-2, .035), 1.5, 4., np.full(n-2,.3)]
    opt.set_linear_scale(x, ca.repmat(ca.DM(scales), 1, intervals+1))
    opt.set_linear_scale(u, 12.)

    step = duration/intervals
    opt.subject_to(x[:, 0] == plant.start)
    opt.subject_to(x[:2, -1] == 0.)
    opt.subject_to(x[n:n+2, -1] == 0.)
    if plant.modes:
        opt.subject_to(opt.bounded(-.16, x[n+2:, -1], .16))
    opt.subject_to(u[0] == 0.)
    opt.subject_to(u[-1] == 0.)
    df = plant.f.map(intervals+1)(x, u)
    xm = (x[:, 1:]+x[:, :-1])/2+step*(df[:, :-1]-df[:, 1:])/8
    um = (u[:, 1:]+u[:, :-1])/2
    dm = plant.f.map(intervals)(xm, um)
    opt.subject_to(x[:, 1:]-x[:, :-1] == step*(df[:, :-1]+4*dm+df[:, 1:])/6)
    power = u*x[n, :]
    opt.subject_to(opt.bounded(-FORCE_LIMIT, u, FORCE_LIMIT))
    for z, force, derivative in [(x, u, df), (xm, um, dm)]:
        opt.subject_to(opt.bounded(-2.0, z[0, :], 2.0))
        opt.subject_to(opt.bounded(-POWER_LIMIT, force*z[n, :], POWER_LIMIT))
        opt.subject_to(opt.bounded(-5.8, z[n+1, :], 5.8))
        normal = G - hw.length*(ca.cos(z[1, :])*z[n+1, :]**2
                                + ca.sin(z[1, :])*derivative[n+1, :])
        opt.subject_to(opt.bounded(.45, normal, 31.))
        if plant.modes:
            _, basis = plant.basis(np.linspace(0., 1., max(7, 2*plant.modes+3)))
            jac = 1+ca.DM(basis)@z[2:n, :]
            opt.subject_to(opt.bounded(hw.depth/(hw.height-clearance), jac, 3.1))
    objective = ca.sum2(ca.sqrt(power**2+.06))+.002*ca.sumsqr(u)
    if plant.modes:
        objective += suppression*ca.sumsqr(x[2:n, :]/hw.width)
        width = hw.width
        sine, shape = plant.basis([0., 1.])
        wall_depth = hw.depth/(1+ca.DM(shape)@x[2:n,:])
        ge = G-hw.length*(ca.cos(x[1,:])*x[n+1,:]**2+ca.sin(x[1,:])*df[n+1,:])
        opt.subject_to(ca.vec(ca.times(wall_depth, ca.repmat(hw.density*ge, 2, 1))) <= 3450.)
        # Favor phase-aligned horizontal relative-fluid work on the arm.
        coupling, _ = plant.basis((plant.nodes/width)+.5)
        transfer = -(hw.fluid_mass*hw.length)*(ca.DM(plant.weights@coupling).T@df[n+2:,:])
        transfer *= ca.cos(x[1,:])*x[n+1,:]
        window = np.sin(np.pi*np.linspace(0.,1.,intervals+1))**2
        objective -= assist*ca.dot(ca.DM(window), transfer.T)
    terminal_cost = (800.*ca.sumsqr(x[2:n, -1])+2.*ca.sumsqr(x[n+2:, -1])
                     if plant.modes else 0.)
    opt.minimize(step*objective+terminal_cost+.0006*ca.sumsqr(u[:, 1:]-u[:, :-1]))
    s = np.linspace(0., 1., intervals+1)
    guess = np.outer(plant.start, 1-s*s*(3-2*s))
    guess[n+1] = -6*np.pi*s*(1-s)/duration
    f_guess = np.zeros_like(s)
    if seed is not None:
        x0, u0 = seed
        old = np.linspace(0., 1., len(u0))
        for i in range(min(n, len(x0)//2)):
            guess[i] = np.interp(s, old, x0[i])
            guess[n+i] = np.interp(s, old, x0[len(x0)//2+i])

        f_guess = np.interp(s, old, u0)
    else:
        guess[0] = -hw.length*np.sin(guess[1])
        guess[n] = -hw.length*np.cos(guess[1])*guess[n+1]
    opt.set_initial(x, guess)
    opt.set_initial(u, f_guess)
    opt.solver("ipopt", {"expand": False, "print_time": False},
               {"print_level": int(os.environ.get("PENDULUM_IPOPT_LEVEL", "0")), "max_iter": 1000, "tol": 1e-8,
                "acceptable_tol": 1e-6, "acceptable_iter": 6, "sb": "yes"})
    sol = opt.solve()
    return sol.value(x), sol.value(u)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("modes", type=int)
    parser.add_argument("duration", type=float)
    parser.add_argument("intervals", type=int)
    parser.add_argument("output", type=Path)
    parser.add_argument("--suppression", type=float, default=0.)
    parser.add_argument("--assist", type=float, default=0.)
    parser.add_argument("--depth", type=float, default=.044)
    parser.add_argument("--width", type=float, default=.40)
    parser.add_argument("--height", type=float, default=.088)
    parser.add_argument("--breadth", type=float, default=.020)
    parser.add_argument("--dispersive", action="store_true")
    parser.add_argument("--linear-seed", action="store_true")
    parser.add_argument("--ballast", type=float, default=.102)
    parser.add_argument("--clearance", type=float, default=.004)
    parser.add_argument("--seed", type=Path)
    args = parser.parse_args()
    plant = ModalTank(Hardware(depth=args.depth,width=args.width,height=args.height,
                              breadth=args.breadth,ballast_inertia=args.ballast), args.modes, args.dispersive, args.linear_seed)
    seed = np.load(args.seed) if args.seed else None
    x, u = optimize(plant, args.duration, args.intervals, clearance=args.clearance, suppression=args.suppression, assist=args.assist,
                    seed=(seed["x"], seed["u"]) if seed is not None else None)
    np.savez(args.output, x=x, u=u, duration=args.duration, depth=args.depth)
    print(args.output, np.max(abs(u)), np.max(abs(x[2:plant.n])) if plant.modes else 0.,
          flush=True)


if __name__ == "__main__":
    main()
