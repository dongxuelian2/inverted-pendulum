"""Chart feedback replayed on the independent constrained Cartesian plant."""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are, svdvals

from model import FORCE_LIMIT, cartesian_to_chart, chart_model, chart_to_cartesian


def drive(force):
    return force * min(1., FORCE_LIMIT/max(np.linalg.norm(force), 1e-12))


def gains(plant, states, forces, step):
    _, linearize = chart_model(plant)
    q = step*np.diag([26., 26., 18., 18., 18., 18., 3., 3., 1., 1., 1., 1.])
    r = step*np.eye(2)*.15

    def discrete(state, force):
        a, b = map(np.asarray, linearize(state, force))
        augmented = np.zeros((14, 14))
        augmented[:12, :12], augmented[:12, 12:] = a, b
        transition = expm(augmented*step)
        return transition[:12, :12], transition[:12, 12:]

    a, b = discrete(np.zeros(12), np.zeros(2))
    p = solve_discrete_are(a, b, q, r)
    terminal = np.linalg.solve(r+b.T@p@b, b.T@p@a)
    stable_radius = float(np.max(abs(np.linalg.eigvals(a-b@terminal))))
    tracking = []
    for i in reversed(range(forces.shape[1]-1)):
        a, b = discrete((states[:, i]+states[:, i+1])/2, (forces[:, i]+forces[:, i+1])/2)
        k = np.linalg.solve(r+b.T@p@b, b.T@p@a)
        p = q+a.T@p@(a-b@k)
        p = (p+p.T)/2
        tracking.append(k)
    return np.array(tracking[::-1]), terminal, stable_radius


def path(t):
    """A smooth finite two-axis maneuver beginning and ending at rest."""
    period = 3.65
    if t <= 0. or t >= period:
        return np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2)
    omega = 2*np.pi/period
    a, b = .054, .024
    return (np.array([a*(1-np.cos(omega*t))**2, b*(1-np.cos(omega*t))*np.sin(omega*t)]),
            np.array([a*omega*(2*np.sin(omega*t)-np.sin(2*omega*t)),
                      b*omega*(np.cos(omega*t)-np.cos(2*omega*t))]),
            np.array([a*omega**2*(2*np.cos(omega*t)-2*np.cos(2*omega*t)),
                      b*omega**2*(-np.sin(omega*t)+2*np.sin(2*omega*t))]),
            np.array([a*omega**3*(-2*np.sin(omega*t)+4*np.sin(2*omega*t)),
                      b*omega**3*(-np.cos(omega*t)+4*np.cos(2*omega*t))]))


def rollout(plant, reference, force, duration, area, impulse=(0., 0., 0.),
            feedback=True, tracking_plan=None, method="DOP853", tolerance=3e-10, samples=4):
    step = duration/(force.shape[1]-1)
    launch_intervals = force.shape[1]-1
    if tracking_plan is not None:
        reference = np.column_stack([reference, tracking_plan[0][:, 1:]])
        force = np.column_stack([force, tracking_plan[1][:, 1:]])
    tracking, terminal, stable_radius = gains(plant, reference, force, step)
    dynamic = plant.prepare()
    z = chart_to_cartesian(reference[:, 0])
    timeline, states, forces, goal = [0.], [z.copy()], [np.zeros(2)], [np.zeros(2)]
    integrated = np.zeros(5)
    impulse_energy = 0.
    kick = np.asarray(impulse)
    extra = 2.0
    for i in range(len(tracking)+int(np.ceil(extra/step))):
        if i == launch_intervals//2 and np.any(kick):
            before = dynamic.energy(z).sum()
            z = dynamic.impulse(z, np.r_[kick[:2], plant.length[0]*kick, plant.length[1]*kick])
            impulse_energy = dynamic.energy(z).sum()-before
        if i < len(tracking):
            target = reference[:, i]
            command, slope = force[:, i], (force[:, i+1]-force[:, i])/step
            correction = -tracking[i]@(cartesian_to_chart(z, target)-target) if feedback else np.zeros(2)
            target_pos = (path((i-launch_intervals)*step-.45)[0]
                          if i >= launch_intervals else target[:2])
        else:
            target = np.zeros(12)
            command, slope = np.zeros(2), np.zeros(2)
            correction = -terminal@cartesian_to_chart(z, target)
            target_pos = np.zeros(2)

        def actual(t):
            return drive(command+slope*t+correction)

        def extended(t, y):
            u, v = actual(t), y[8:16]
            power = u@v[:2]
            flux = u-plant.cart_drag*v[:2]
            return np.r_[dynamic.rhs(y[:16], u), abs(power), power, v@dynamic.damping@v, flux]

        solution = solve_ivp(extended, (0, step), np.r_[z, integrated],
                             t_eval=np.linspace(step/samples, step, samples), method=method,
                             rtol=tolerance, atol=tolerance/25)
        if not solution.success:
            raise RuntimeError(solution.message)
        z = solution.y[:16, -1]
        integrated = solution.y[16:, -1]
        timeline.extend(i*step+solution.t)
        states.extend(solution.y[:16].T)
        forces.extend(actual(t) for t in solution.t)
        goal.extend([target_pos]*samples)

    t, x, u, target = map(np.asarray, (timeline, states, forces, goal))
    energies = np.array([dynamic.energy(z) for z in x])
    points = np.array([plant.points(z) for z in x])
    final = x[t >= t[-1]-.35]
    normals = x[:, 2:8].reshape(-1, 2, 3)
    rates = x[:, 10:16].reshape(-1, 2, 3)
    # Both intrinsic spin and orbital momentum of each rod about the
    # moving base, with relative center-of-mass velocities.
    a, b = plant.length
    m, n = plant.mass
    arm_1, arm_2 = a/2*normals[:, 0], a*normals[:, 0]+b/2*normals[:, 1]
    speed_1, speed_2 = a/2*rates[:, 0], a*rates[:, 0]+b/2*rates[:, 1]
    h1 = m*np.cross(arm_1, speed_1) + (m*a*a/12*plant.inertia_scale[0])*np.cross(
        normals[:, 0], rates[:, 0])
    h2 = n*np.cross(arm_2, speed_2) + (n*b*b/12*plant.inertia_scale[1])*np.cross(
        normals[:, 1], rates[:, 1])
    during = t <= duration
    after = t >= duration+.45
    metrics = {
        "swing_work_J": float(np.trapezoid(np.abs(np.sum(u[during]*x[during, 8:10], axis=1)), t[during])),
        "total_work_J": float(integrated[0]),
        "peak_force_N": float(np.max(np.linalg.norm(u, axis=1))),
        "peak_elliptical_workspace": float(np.max(np.linalg.norm(x[during, :2]/area, axis=1))),
        "tracking_error_m": float(np.max(np.linalg.norm(x[after, :2]-target[after], axis=1))),
        "terminal_state_error": float(np.max(abs(final-chart_to_cartesian(np.zeros(12))))),
        "maximum_norm_error": float(np.max(abs(np.sum(normals**2, axis=2)-1))),
        "maximum_tangent_error": float(np.max(abs(np.sum(normals*rates, axis=2)))),
        "energy_defect_J": float(energies[-1].sum()-energies[0].sum()-integrated[1]+integrated[2]-impulse_energy),
        "momentum_defect_Ns": float(np.linalg.norm(dynamic.momentum(x[-1])-integrated[3:]-kick[:2])),
        "transverse_peak_m": float(np.max(abs(points[during, :, 1]))),
        "noncoplanarity_peak": float(np.max(abs(np.cross(normals[during, 0], normals[during, 1])[:, 2]))),
        "peak_vertical_angular_momentum_each_link_kg_m2_s": [
            float(np.max(abs(h[during, 2]))) for h in (h1, h2)],
        "terminal_sampled_radius": stable_radius,
    }
    return t, x, u, points, energies, target, metrics


def sensitivity(plant):
    """Energy-scaled modal tests for the two doubly repeated gravity modes."""
    g = plant.coefficients[0]
    moment = plant.coefficients[1]
    mass = plant.mass_matrix[np.ix_([0, 2, 5], [0, 2, 5])]
    # At upright, frozen translations produce a two-link Schur complement.
    angular = g - np.outer(moment, moment)/mass[0, 0]
    from scipy.linalg import eigh
    rates_squared, modes = eigh(plant.gravity*np.diag(moment), angular)
    projection = modes.T @ moment / mass[0, 0]
    # PBH rank checks for both vector channels at each eigenvalue.
    r = svdvals(angular)
    return {
        "angular_mass_condition": float(r[0]/r[-1]),
        "growth_rate_rad_s": np.sqrt(rates_squared).tolist(),
        "modal_force_coupling": projection.tolist(),
    }
