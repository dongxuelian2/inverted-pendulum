"""Independent closed-loop replay, disturbance injection, and clearance bounds."""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are

from model import CLEARANCE, POWER_LIMIT, SPEED_LIMIT, segment_clearance


def gains(plant, state, torque, step):
    n = plant.n
    q = np.diag(np.r_[np.full(n, 8.), np.full(n, .8)])*step
    r = .045*step

    def discrete(z, u):
        a, b = map(np.asarray, plant.jac(z, u))
        aug = np.zeros((2*n + 1, 2*n + 1))
        aug[:2*n, :2*n], aug[:2*n, -1:] = a, b
        transition = expm(step*aug)
        return transition[:-1, :-1], transition[:-1, -1:]

    a, b = discrete(plant.goal, 0.)
    p = solve_discrete_are(a, b, q, np.array([[r]]))
    terminal = (b.T@p@a / (r + (b.T@p@b).item())).ravel()
    tracking = []
    for index in reversed(range(len(torque)-1)):
        a, b = discrete((state[:, index]+state[:, index+1])/2,
                        (torque[index]+torque[index+1])/2)
        k = b.T@p@a / (r + (b.T@p@b).item())
        p = q + a.T@p@(a-b@k)
        p = (p+p.T)/2
        tracking.append(k.ravel())
    return np.array(tracking[::-1]), terminal


def rollout(plant, state, torque, duration, impulse=0., feedback=True,
            method="DOP853", tolerance=1e-9, samples=18):
    n = plant.n
    step = duration/(len(torque)-1)
    track, terminal = gains(plant, state, torque, step)
    drive = np.r_[np.zeros(n), plant.drive]
    z = np.zeros(2*n)
    work = np.zeros(3)
    impulse_work = 0.
    time, states, inputs = [0.], [z.copy()], [0.]
    for i in range(len(track)+int(np.ceil(2./step))):
        if i == len(track)//2 and impulse:
            before = plant.energy(z)
            z[n:] += np.linalg.solve(plant.matrix(z), np.eye(n)[-1]*impulse)
            impulse_work = plant.energy(z)-before
        swing = i < len(track)
        if swing:
            command = torque[i]
            slope = (torque[i+1]-command)/step
            correction = -track[i]@(z-state[:, i]) if feedback else 0.
        else:
            command, slope = 0., 0.
            correction = -terminal@(z-plant.goal)

        def actual(t, position):
            vmax = max(abs(drive@position), 1e-9)
            bound = min(plant.limit, POWER_LIMIT/vmax)
            return float(np.clip(command+slope*t+correction, -bound, bound))

        def rhs(t, y):
            u = actual(t, y[:2*n])
            power = u*y[n]
            return np.r_[plant.rhs(y[:2*n], u), abs(power), power, plant.loss(y[:2*n])]

        sol = solve_ivp(rhs, (0., step), np.r_[z, work],
                        t_eval=np.linspace(step/samples, step, samples),
                        method=method, rtol=tolerance, atol=tolerance*.03)
        if not sol.success:
            raise RuntimeError(sol.message)
        z, work = sol.y[:2*n, -1], sol.y[2*n:, -1]
        time.extend(i*step+sol.t)
        states.extend(sol.y[:2*n, :].T)
        inputs.extend(actual(t, x) for t, x in zip(sol.t, sol.y[:2*n, :].T))

    t, x, u = np.asarray(time), np.asarray(states), np.asarray(inputs)
    final = x[t >= t[-1]-.5]
    speed = float(np.max(abs(x[:, n:])))
    points = np.array([plant.points(q) for q in x[:, :n]])
    clearance = min(map(segment_clearance, points))
    # Each segment is a convex interpolation of its endpoints; upstream angular
    # speeds bound all its point speeds. Factor two covers two moving segments.
    buffer = SPEED_LIMIT * sum(plant.length) * step/samples
    relative = x[:, :n]@plant.relation.T
    metrics = {
        "end_angle_rad": float(np.max(abs(final[:, :n]-np.pi))),
        "end_rate_rad_s": float(np.max(abs(final[:, n:]))),
        "peak_speed_rad_s": speed,
        "peak_relative_joint_rad": float(np.max(abs(relative[:, 1:]))) if n > 1 else 0.,
        "peak_base_angle_rad": float(np.max(abs(relative[:, 0]))),
        "peak_torque_Nm": float(max(abs(u))),
        "peak_power_W": float(max(abs(u*x[:, n]))),
        "sampled_clearance_m": float(clearance) if np.isfinite(clearance) else None,
        "clearance_bound_m": float(clearance-buffer) if np.isfinite(clearance) else None,
        "abs_work_J": float(work[0]),
        "signed_work_J": float(work[1]),
        "joint_loss_J": float(work[2]),
        "impulse_work_J": float(impulse_work),
        "energy_defect_J": float(plant.energy(x[-1])-work[1]+work[2]-impulse_work),
    }
    metrics["passed"] = bool(metrics["end_angle_rad"] < .02
                             and metrics["end_rate_rad_s"] < .05
                             and metrics["peak_relative_joint_rad"] < 2.98
                             and metrics["peak_base_angle_rad"] < 4*np.pi
                             and speed < SPEED_LIMIT and clearance-buffer >= CLEARANCE
                             and abs(metrics["energy_defect_J"]) < 1e-5)
    return t, x, u, points, metrics
