"""Constrained Hermite–Simpson planning and independently integrated TVLQR."""
import numpy as np
import casadi as ca
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are


def defaults(p):
    return (200, .3) if p.n == 3 and p.cart else (100, .02)


def plan(p, duration=4., N=None):
    if N is None:
        N = defaults(p)[0]
    if duration <= 0 or N < 10:
        raise ValueError("positive duration and at least ten intervals required")
    d = p.d
    dt = duration / N
    opt = ca.Opti()
    X = opt.variable(2*d, N+1)
    U = opt.variable(1, N+1)
    opt.subject_to(X[:, 0] == 0)
    opt.subject_to(X[:, -1] == p.goal)
    opt.subject_to(opt.bounded(-p.limit, U, p.limit))
    opt.subject_to(opt.bounded(-30, X[d:, :], 30))
    opt.subject_to(opt.bounded(-4*np.pi, X[int(p.cart):d, :], 4*np.pi))
    if p.cart:
        opt.subject_to(opt.bounded(-p.rail, X[0, :], p.rail))
    for k in range(N):
        a, b = X[:, k], X[:, k+1]
        fa, fb = p.f(a, U[k]), p.f(b, U[k+1])
        mid = (a+b)/2 + dt*(fa-fb)/8
        opt.subject_to(b-a == dt*(fa+4*p.f(mid,(U[k]+U[k+1])/2)+fb)/6)
        if p.cart:
            opt.subject_to(opt.bounded(-p.rail, mid[0], p.rail))
    opt.minimize(dt*ca.sumsqr(U/p.limit)+.002*ca.sumsqr((U[:,1:]-U[:,:-1])/p.limit))
    t = np.linspace(0, 1, N+1)
    s = t*t*(3-2*t)
    sd = 6*t*(1-t)/duration
    guess = np.outer(p.goal[:d], s)
    vel = np.outer(p.goal[:d], sd)
    if p.cart:
        guess[0] = .7*np.sin(2*np.pi*t)**3
        vel[0] = .7*6*np.pi/duration*np.sin(2*np.pi*t)**2*np.cos(2*np.pi*t)
    opt.set_initial(X, np.vstack([guess, vel]))
    opt.solver("ipopt", {"expand": True, "print_time": False},
               {"print_level": 0, "max_iter": 1500, "tol": 1e-8})
    sol = opt.solve()
    return sol.value(X), sol.value(U)


def rollout(p, X, U, T, kick=0., feedback=True, rtol=1e-9, r_weight=None):
    if r_weight is None:
        r_weight = defaults(p)[1]
    U = np.ravel(U)
    N = len(U)-1
    dt = T/N
    d = p.d
    z = p.goal*0
    Q = np.diag([8.]*d+[1.]*d)*dt
    R = np.array([[r_weight*dt]])

    def discrete(z, u):
        A, B = map(np.asarray, p.jac(z, u))
        aug = np.zeros((2*d+1, 2*d+1))
        aug[:2*d, :2*d] = A
        aug[:2*d, -1:] = B
        D = expm(aug*dt)
        return D[:-1, :-1], D[:-1, -1:]

    A, B = discrete(p.goal, 0.)
    P = solve_discrete_are(A, B, Q, R)
    K0 = np.linalg.solve(R+B.T@P@B, B.T@P@A).ravel()
    K = []
    for i in reversed(range(N)):
        A, B = discrete(X[:, i], U[i])
        k = np.linalg.solve(R+B.T@P@B, B.T@P@A)
        P = Q+A.T@P@(A-B@k)
        P = (P+P.T)/2
        K.append(k.ravel())
    K = K[::-1]
    times, states, inputs = [0.], [z.copy()], [0.]
    work = signed = losses = 0.
    impulse_work = 0.
    peak_command = 0.
    for i in range(N+int(np.ceil(3/dt))):
        if i == N//2 and kick:
            before = float(p.energy(z))
            z[d:] += np.linalg.solve(np.asarray(p.matrix(z)), np.eye(d)[-1]*kick)
            impulse_work = float(p.energy(z))-before
        target = X[:, i] if i < N else p.goal
        nominal = U[i] if i < N else 0.
        nextu = U[i+1] if i < N else 0.
        correction = (-(K[i] if i < N else K0)@(z-target)
                      if feedback or i >= N else 0.)
        def u_at(t):
            return float(np.clip(nominal+(nextu-nominal)*t/dt+correction,
                                 -p.limit, p.limit))
        peak_command = max(peak_command, abs(u_at(0)), abs(u_at(dt)))

        def extended(t, y):
            u = u_at(t)
            power = u*y[d]
            return np.r_[p.rhs(y[:2*d], u), abs(power), power, float(p.loss(y[:2*d]))]

        sol = solve_ivp(extended, (0, dt), np.r_[z, work, signed, losses],
                        method="DOP853", rtol=rtol, atol=rtol*.01,
                        t_eval=np.linspace(dt/5, dt, 5))
        if not sol.success:
            raise RuntimeError(sol.message)
        z = sol.y[:2*d, -1]
        work, signed, losses = sol.y[-3:, -1]
        times.extend(i*dt+sol.t)
        states.extend(sol.y[:2*d].T)
        inputs.extend(u_at(t) for t in sol.t)
    S = np.asarray(states)
    t = np.array(times)
    err = np.max(abs(S[t >= t[-1]-.5]-p.goal), axis=0)
    out = {
        "terminal_position_error": float(max(err[:d])),
        "terminal_speed_error": float(max(err[d:])),
        "peak_input": float(peak_command),
        "peak_speed": float(np.max(abs(S[:, d:]))),
        "peak_travel": float(max(abs(S[:, 0]))) if p.cart else None,
        "absolute_work": float(work),
        "signed_work": float(signed),
        "dissipation": float(losses),
        "impulse_work": impulse_work,
        "energy_residual": float(p.energy(z))-signed+losses-impulse_work,
    }
    out["passed"] = bool(out["terminal_position_error"] < .02
                         and out["terminal_speed_error"] < .05
                         and out["peak_speed"] < 30
                         and abs(out["energy_residual"]) < 1e-5
                         and (not p.cart or out["peak_travel"] <= p.rail))
    return t, S, np.array(inputs), out
