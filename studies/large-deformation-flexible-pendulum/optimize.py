"""Hermite–Simpson transcription on the exact-angle Ritz beam."""

import casadi as ca
import numpy as np

FORCE = 24.
TRAVEL = 1.2
SPEED = 3.2
POWER = 70.
CURVATURE = 5.0
MOMENT = 3.3
PIN_LOAD = 20.


def symbolic(beam):
    n = beam.dofs
    z = ca.SX.sym("z", 2*n)
    u = ca.SX.sym("u")
    q, v = z[:n], z[n:]
    _, weights, (basis, local) = beam.mass_grid
    mass = ca.DM(np.diag(np.r_[beam.cart_mass, np.zeros(n-1)]))
    bias = ca.DM(beam.elastic) @ q + ca.DM(beam.damping) @ v
    maps = []
    for b, w, length_weights in zip(basis, weights, local):
        matrix = ca.DM(b)
        theta = matrix @ q[1:]
        omega = matrix @ v[1:]
        wx = ca.DM(length_weights).T * ca.cos(theta).T
        wy = -ca.DM(length_weights).T * ca.sin(theta).T
        jac = ca.vertcat(ca.horzcat(1, wx @ matrix), ca.horzcat(0, wy @ matrix))
        convection = ca.vertcat(wy @ omega**2, -wx @ omega**2 + beam.gravity)
        mass += w * jac.T @ jac
        bias += w * jac.T @ convection
        maps.append((w, jac, convection))
    generalized = ca.vertcat(u, ca.SX.zeros(n-1))
    accel = ca.solve(mass, generalized-bias)
    rhs = ca.vertcat(v, accel)
    pin = sum(w * (j@accel + c) for w, j, c in maps)
    dphi = ca.DM(-beam.wave_numbers * np.sin(np.outer(np.linspace(0, beam.length, 15), beam.wave_numbers)))
    curvature = dphi @ q[1:]
    moment = beam.stiffness * (curvature + beam.damping_time * dphi @ v[1:])
    engineering = ca.vertcat(pin, curvature, moment)
    return (ca.Function("flow", [z, u], [rhs]),
            ca.Function("load", [z, u], [engineering]),
            ca.Function("linearize", [z, u], [ca.jacobian(rhs,z), ca.jacobian(rhs,u)]))


def resample_seed(seed, beam, t, duration):
    if seed is None:
        s = t/duration
        state = np.zeros((2*beam.dofs, len(t)))
        state[0] = .21 * (np.cos(2*np.pi*s)-1)
        state[beam.dofs] = -.21 * (2*np.pi/duration)*np.sin(2*np.pi*s)
        state[1] = np.pi*(1-3*s**2+2*s**3)
        state[beam.dofs+1] = 6*np.pi*s*(s-1)/duration
        return state, np.zeros(len(t))
    old = np.array(seed["states"]).T
    old_mesh = np.linspace(0, 1, old.shape[1])
    size = min(old.shape[0]//2, beam.dofs)
    state = np.zeros((2*beam.dofs, len(t)))
    for old_start, new_start in [(0, 0), (old.shape[0]//2, beam.dofs)]:
        for i in range(size):
            state[new_start+i] = np.interp(t/duration, old_mesh, old[old_start+i])
    return state, np.interp(t/duration, np.linspace(0, 1, len(seed["forces"])), seed["forces"])


def plan(beam, duration=2.3, intervals=58, seed=None, objective="work"):
    n = beam.dofs
    flow, loads, _ = symbolic(beam)
    dt = duration/intervals
    opt = ca.Opti()
    z = opt.variable(2*n, intervals+1)
    u = opt.variable(1, intervals+1)
    derivatives = flow.map(intervals+1)(z, u)
    left, right = z[:, :-1], z[:, 1:]
    f0, f1 = derivatives[:, :-1], derivatives[:, 1:]
    midpoint = (left+right)/2+dt*(f0-f1)/8
    middle_u = (u[:, :-1]+u[:, 1:])/2
    fm = flow.map(intervals)(midpoint, middle_u)
    opt.subject_to(right-left == dt*(f0+4*fm+f1)/6)
    opt.subject_to(z[:, 0] == beam.endpoint(False))
    opt.subject_to(z[:, -1] == beam.endpoint(True))
    power = ca.times(u, z[n, :])
    middle_power = ca.times(middle_u, midpoint[n, :])
    opt.subject_to(opt.bounded(-.92*FORCE, u, .92*FORCE))
    opt.subject_to(opt.bounded(-.91*POWER, ca.horzcat(power, middle_power), .91*POWER))
    opt.subject_to(opt.bounded(-.94*TRAVEL, ca.horzcat(z[0, :], midpoint[0, :]), .94*TRAVEL))
    opt.subject_to(opt.bounded(-.94*SPEED, ca.horzcat(z[n, :], midpoint[n, :]), .94*SPEED))
    physical = loads.map(2*intervals+1)(ca.horzcat(z, midpoint), ca.horzcat(u, middle_u))
    opt.subject_to(ca.sum1(physical[:2, :]**2) <= (.93*PIN_LOAD)**2)
    if beam.modes:
        opt.subject_to(opt.bounded(-.93*CURVATURE, physical[2:17, :], .93*CURVATURE))
        opt.subject_to(opt.bounded(-.93*MOMENT, physical[17:, :], .93*MOMENT))
    mechanical = ca.sqrt(power**2+.20**2)
    work = dt/6*ca.sum2(mechanical[:, :-1]+4*ca.sqrt(middle_power**2+.20**2)+mechanical[:, 1:])
    regularization = .008 * ca.sumsqr(u[:, 1:]-u[:, :-1])
    if objective == "suppress" and beam.modes:
        regularization += 3*dt*ca.sum2(ca.sum1((ca.DM(beam.wave_numbers[1:])*z[2:n,:])**2))
    opt.minimize(work+regularization)
    x0, u0 = resample_seed(seed, beam, np.linspace(0, duration, intervals+1), duration)
    opt.set_initial(z, x0)
    opt.set_initial(u, u0)
    opt.solver("ipopt", {"print_time": False, "expand": False},
               {"print_level": 0, "sb": "yes", "max_iter": 160, "tol": 2e-7,
                "acceptable_tol": 2e-6})
    solution = opt.solve_limited()
    actual, lower, upper = [np.asarray(solution.value(c)) for c in (opt.g, opt.lbg, opt.ubg)]
    violation = float(max(np.max(lower-actual), np.max(actual-upper), 0.))
    if not np.isfinite(actual).all() or violation > 3e-6:
        raise RuntimeError(f"Collocation constraint violation: {violation:.3g}")
    status = solution.stats()["return_status"]
    return {"duration": duration, "states": solution.value(z).T.tolist(),
            "forces": solution.value(u).tolist(), "objective": float(solution.value(opt.f)),
            "status": status, "constraint_residual": violation}
