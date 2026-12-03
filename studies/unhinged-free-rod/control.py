"""Measured rolling contact and event-driven flight and capture."""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_are
from scipy.optimize import brentq

from model import (FREE, G, HALF_LENGTH, HEMISPHERE_RADIUS, PLATE_HALF_WIDTH, PLATE_INERTIA,
                   PLATE_MASS, ROD_INV_MASS, ROD_MASS, Plate, actuator_load, contact_force,
                   energy, geometry, impact, rotation)
from plan import ballistic, flat_launch, flat_transfer, toss_launch, toss_transfer

FRICTION = .78
BUS_POWER_LIMIT = 620.
X_FORCE_LIMIT = 115.
Z_FORCE_LIMIT = 125.
PITCH_LIMIT = 54.


def components(y, u):
    return Plate(np.r_[y[:2], 0.], np.r_[y[2:], 0.], np.r_[u, 0.])


def gain(theta, end, friction):
    def model(x, u):
        xplate, angle, speed, spin = x
        rod = np.array([0., HALF_LENGTH+HEMISPHERE_RADIUS, theta+angle, speed, 0., spin])
        platform = components([xplate, 0., speed, 0.], [u, 0.])
        a, _, _, _ = contact_force(rod, platform, (end,), friction)
        return np.array([speed, spin, u, a[2]])
    step = 1e-6
    a = np.column_stack([(model(h*step, 0.)-model(-h*step, 0.))/(2*step)
                         for h in np.eye(4)])
    b = ((model(np.zeros(4), step)-model(np.zeros(4), -step))/(2*step))[:, None]
    r = .40
    q = np.diag([6., 36., 2., 1.])
    p = solve_continuous_are(a, b, q, [[r]])
    k = (b.T@p/r).ravel()
    return k, float(np.max(np.linalg.eigvals(a-b@k[None]).real))


def post_capture(state, plate, end, friction, kick, rtol, method, samples):
    start = np.r_[plate.position[:2], plate.rate[:2]]
    theta = np.pi/2 if end == -1 else 1.5*np.pi
    feedback, spectral_abscissa = gain(theta, end, friction)
    eq_x = start[0]+.80*start[2]
    eq_z = start[1]+.28*start[3]
    phases = []
    # The controller observes position, velocity, tilt and spin.
    def reference(t):
        speed = start[2]*np.exp(-t/.80)
        x = eq_x - .80*speed
        direction = np.sign(start[2]) if abs(start[2]) > .1 else 1.
        motion = .27*direction*(1-np.exp(-t)*np.cos(2*t)) if t > 0. else 0.
        return x+motion, speed

    def command(t, y):
        x, z, vx, vz = y[6:]
        target, speed = reference(t)
        state_error = np.array([x-target, y[2]-theta, vx-speed, y[5]])
        ax = float(np.clip(-feedback@state_error, -3.8, 3.8))
        az = float(np.clip(22*(eq_z-z)-8*vz, -5.9, 19.))
        return components(y[6:], [ax, az])

    def dynamics(t, y, slide):
        p = command(t, y)
        acc, _, _, _ = contact_force(y[:6], p, (end,), friction, sliding_direction=slide)
        return np.r_[y[3:6], acc, y[8:10], p.accel[:2]]

    z = np.r_[state, start]
    times = np.linspace(0., 4.8, 360*samples+1)
    impulse_work = 0.
    if kick:
        split = 35*samples
        first = solve_ivp(lambda t, y: dynamics(t, y, None), (0., times[split]), z,
                          dense_output=True, method=method, rtol=rtol, atol=.025*rtol)
        phases.append((times[:split+1], first.sol, "rolling"))
        z = first.y[:, -1]
        before = energy(z[:6])
        n = geometry(z[:6], command(times[split], z), end)["normal"]
        increment = ROD_INV_MASS*np.array([kick, 0., 0.])
        # An external lateral impulse in tangent-to-the-active-normal space.
        increment -= ROD_INV_MASS*n*(n@increment)/((n*ROD_INV_MASS)@n)
        z[3:6] += increment
        impulse_work = energy(z[:6])-before
        sign = np.sign(geometry(z[:6], command(times[split], z), end)["slip"])

        def stick(t, y):
            return sign*geometry(y[:6], command(t, y), end)["slip"]-1e-8
        stick.terminal = True
        stick.direction = -1
        slide = solve_ivp(lambda t, y: dynamics(t, y, sign), (times[split], times[-1]), z,
                          events=stick, dense_output=True, max_step=.0016,
                          method=method, rtol=rtol, atol=.025*rtol)
        if not len(slide.t_events[0]):
            raise RuntimeError("Sliding contact did not recover static friction.")
        resume = slide.t[-1]
        phases.append((np.linspace(times[split], resume, 18), slide.sol, "sliding"))
        z = slide.y[:, -1]
        rest = np.r_[resume, times[times>resume]]
    else:
        resume, rest = 0., times

    solution = solve_ivp(lambda t, y: dynamics(t, y, None), (resume, times[-1]), z,
                         dense_output=True, method=method, rtol=rtol, atol=.025*rtol)
    if not solution.success:
        raise RuntimeError(solution.message)
    phases.append((rest, solution.sol, "rolling"))
    samples = []
    for time, interpolant, mode in phases:
        for t, y in zip(time, interpolant(time).T):
            samples.append((t, y[:6], command(t, y), (end,), mode))
    return samples, spectral_abscissa, float(impulse_work)


def mechanical_energy(z, plate):
    return (energy(z)+PLATE_MASS*G*plate.position[1]
            + .5*PLATE_MASS*(plate.rate[:2]@plate.rate[:2])
            + .5*PLATE_INERTIA*plate.rate[2]**2)


def rollout(case, friction=FRICTION, kick=0., tolerance=3e-10,
            method="DOP853", samples=3):
    launch = flat_launch() if case == "deployment" else toss_launch()
    transfer = flat_transfer if case == "deployment" else lambda z, l: toss_transfer(z, l, friction)

    def initial_rhs(time, z):
        a, *_ = contact_force(z, launch.contact(time), launch.ends, friction)
        return np.r_[z[3:], a]

    solution = solve_ivp(initial_rhs, (0., launch.duration), launch.initial,
                         dense_output=True, rtol=tolerance, atol=.03*tolerance, method=method)
    if not solution.success:
        raise RuntimeError(solution.message)
    release = solution.y[:, -1]
    duration, trajectory, predicted_end, _, _ = transfer(release, launch)
    release_contacts = [geometry(release, trajectory(0.), end) for end in launch.ends]
    separating_accel = min(c["normal"]@FREE + c["bias_n"] for c in release_contacts)
    if separating_accel <= 0.:
        raise RuntimeError("The released tip must accelerate away from the platform.")
    gate = lambda s: min(geometry(ballistic(release, s), trajectory(s), end)["gap"]
                         for end in [-1, 1])
    search = np.linspace(.0002, duration+.002, 500)
    v = [gate(s) for s in search]
    crossings = [i for i in range(1, len(v)) if v[i] <= 0. < v[i-1]]
    if not crossings:
        raise RuntimeError("The planned landing trajectory misses the rod.")
    i = crossings[0]
    actual_time = brentq(gate, search[i-1], search[i], xtol=1e-14)
    incoming = ballistic(release, actual_time)
    plate = trajectory(actual_time)
    end = min([-1, 1], key=lambda side: geometry(incoming, plate, side)["gap"])
    if end != predicted_end:
        raise RuntimeError("Trajectory makes contact with the wrong end.")
    caught, impulse, post_rate = impact(incoming, plate, end, friction)
    after = Plate(plate.position, post_rate, plate.accel)
    support, spectral, kick_work = post_capture(caught, after, end, friction, kick,
                                                tolerance, method, samples)
    impact_loss = mechanical_energy(incoming, plate)-mechanical_energy(caught, after)
    linear_momentum_defect = (ROD_MASS*(caught[3:5]-incoming[3:5])
                              + PLATE_MASS*(post_rate[:2]-plate.rate[:2]))
    contact_time = launch.duration + actual_time

    records = [(time, z, launch.contact(time), launch.ends,
                "two tips" if len(launch.ends) > 1 else "rolling")
               for time, z in zip(np.linspace(0., launch.duration, 105*samples, endpoint=True),
                                  solution.sol(np.linspace(0., launch.duration, 105*samples, endpoint=True)).T)]
    records += [(launch.duration+s, ballistic(release, s), trajectory(s), (), "flight")
                for s in np.linspace(0., actual_time, 105*samples, endpoint=True)]
    records += [(contact_time+t, z, p, ends, mode) for t, z, p, ends, mode in support]
    times, states, plates, ends, modes = zip(*records)
    times, states = np.array(times), np.array(states)
    forces, actuators, cone_margin, gaps, slips, drag = [], [], [], [], [], []
    for z, p, side, mode in zip(states, plates, ends, modes):
        direction = np.sign(geometry(z, p, side[0])["slip"]) if mode == "sliding" else None
        _, wrench, normals, tangent = contact_force(z, p, side, friction, direction)
        forces.append(wrench)
        actuators.append(actuator_load(p, wrench))
        if side:
            cone_margin.append(friction*sum(normals)-abs(tangent))
            gaps.extend(abs(geometry(z, p, end)["gap"]) for end in side)
            slip = geometry(z, p, side[0])["slip"]
            slips.append(slip)
            drag.append(-tangent*slip if mode == "sliding" else 0.)
        else:
            slips.append(0.)
            drag.append(0.)
    power = np.asarray(actuators)*np.array([p.rate for p in plates])
    forces, actuators = np.asarray(forces), np.asarray(actuators)
    act_peak = np.max(abs(actuators), axis=0)
    theta = np.pi/2 if end == -1 else 1.5*np.pi
    signed_work = np.trapezoid(np.sum(power, axis=1), times)
    slide_loss = np.trapezoid(drag, times)
    mechanical_change = (mechanical_energy(states[-1], plates[-1])
                         - mechanical_energy(states[0], plates[0]))
    metrics = {
        "release_s": launch.duration, "flight_s": float(actual_time),
        "minimum_release_separating_accel_m_s2": float(separating_accel),
        "flight_rotation_degrees": float(np.degrees(incoming[2]-release[2])),
        "flight_midpoint_gap_m": float(gate(actual_time/2)),
        "catch_normal_impulse_Ns": float(impulse[0]),
        "catch_tangential_impulse_Ns": float(impulse[1]),
        "capture_gap_error_m": float(abs(gate(actual_time))),
        "terminal_tilt_rad": float(np.max(abs(states[-25:, 2]-theta))),
        "terminal_spin_rad_s": float(np.max(abs(states[-25:, 5]))),
        "peak_drive_force_torque": act_peak.tolist(),
        "absolute_drive_work_J": np.trapezoid(abs(power), times, axis=0).tolist(),
        "peak_drive_power_W": float(np.max(np.sum(abs(power), axis=1))),
        "minimum_cone_margin_N": float(min(cone_margin)),
        "max_active_gap_error_m": float(max(gaps)),
        "impact_dissipation_J": float(impact_loss),
        "slide_dissipation_J": float(slide_loss),
        "energy_ledger_defect_J": float(mechanical_change-signed_work+slide_loss+impact_loss-kick_work),
        "capture_linear_momentum_defect_Ns": float(np.linalg.norm(linear_momentum_defect)),
        "peak_slip_speed_m_s": float(max(abs(np.asarray(slips)))),
        "terminal_rolling_abscissa": spectral,
        "external_impulse_work_J": kick_work,
        "peak_plate_seat_m": float(max(abs(geometry(z, p, side[0])["seat"])
                                       for z, p, side in zip(states, plates, ends) if side)),
    }
    metrics["passed"] = bool(metrics["terminal_tilt_rad"] < .03
                             and metrics["max_active_gap_error_m"] < 2e-5
                             and metrics["peak_drive_power_W"] <= BUS_POWER_LIMIT
                             and impact_loss >= 0. and np.all(act_peak <= [
                                 X_FORCE_LIMIT, Z_FORCE_LIMIT, PITCH_LIMIT]))
    keep = np.r_[np.diff(times) > 1e-12, True]
    return (times[keep], states[keep], np.array([p.position for p in plates])[keep],
            np.asarray(modes)[keep], forces[keep], power[keep], metrics)
