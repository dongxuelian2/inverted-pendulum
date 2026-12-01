"""Floquet analysis, actuator-constrained waveform optimization, and capture."""

from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import minimize

from model import G, Wave

STROKE = 0.12
SPEED = 3.6
ACCELERATION = 190.0
POWER = 330.0
TORQUE = 2.0
LAUNCH_TIME = 2.0


def floquet(rates, damping, wave, steps=96):
    """Batched RK4 for the two independent fundamental columns per mode."""
    rates = np.atleast_1d(rates)
    dt = 1 / (wave.frequency * steps)
    matrices = np.repeat(np.eye(2)[None], len(rates), axis=0)

    def derivative(matrix, support_acceleration):
        return np.stack((matrix[:, 1], (G + support_acceleration) * rates[:, None]
                         * matrix[:, 0] - damping * matrix[:, 1]), axis=1)

    accelerations = wave.evaluate(np.arange(2 * steps + 1) * dt / 2)[2]
    for a0, am, a1 in zip(accelerations[:-2:2], accelerations[1::2], accelerations[2::2]):
        k1 = derivative(matrices, a0)
        k2 = derivative(matrices + dt * k1 / 2, am)
        k3 = derivative(matrices + dt * k2 / 2, am)
        k4 = derivative(matrices + dt * k3, a1)
        matrices += dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    return matrices


def growth(rates, damping, wave, steps=96):
    radius = np.max(np.abs(np.linalg.eigvals(floquet(rates, damping, wave, steps))), axis=1)
    return np.log(radius) * wave.frequency


def averaged_growth(rates, damping, wave):
    stiffness = rates * (rates * wave.speed_variance - G)
    return (-damping / 2 + np.sqrt((damping**2 / 4 - stiffness).astype(complex))).real


def optimize(chains, harmonics):
    """Minimize upright support absolute power with reserve at both band edges."""
    rates = np.concatenate([model.modal_rates for model in chains])
    rates = np.concatenate([rates / scale for scale in (.965, 1., 1.035)])
    damping = chains[-1].damping
    support_mass = 0.35 + max(model.mass.sum() for model in chains)
    phase = np.arange(192) / 192

    def wave(z):
        return Wave(z[0], z[1] / 10, z[2] / 100 if harmonics else 0.0)

    def limits(z):
        drive = wave(z)
        displacement, velocity, acceleration = drive.evaluate(phase / drive.frequency)
        power = support_mass * (G + acceleration) * velocity
        return [1 - max(abs(displacement)) / STROKE,
                1 - max(abs(velocity)) / SPEED,
                1 - max(abs(acceleration)) / ACCELERATION,
                1 - max(abs(power)) / POWER]

    def decay_constraints(z):
        # A 2x2 real matrix has both roots inside radius r exactly when the
        # scaled trace and determinant satisfy the second-order Jury tests.
        drive = wave(z)
        target = np.exp(-0.2 / drive.frequency)
        matrices = floquet(rates, damping, drive, steps=72)
        trace = np.trace(matrices, axis1=1, axis2=2) / target
        determinant = np.linalg.det(matrices) / target**2
        return np.r_[.95 * (1 + determinant) - trace,
                     .95 * (1 + determinant) + trace, 1 - determinant]

    def objective(z):
        drive = wave(z)
        _, velocity, acceleration = drive.evaluate(phase / drive.frequency)
        return support_mass * np.mean(abs((G + acceleration) * velocity)) / 100

    bounds = [(8, 12), (0.3, 1.2)] + ([(-0.8, 0.8)] if harmonics else [])
    candidates = []
    for guess in [(8, 0.65), (9, 0.58), (10, 0.48)]:
        result = minimize(
            objective, [*guess, 0.0] if harmonics else guess, method="SLSQP", bounds=bounds,
            constraints=[{"type": "ineq", "fun": limits}, {"type": "ineq", "fun": decay_constraints}],
            options={"ftol": 2e-9, "maxiter": 55},
        )
        if min(limits(result.x)) >= -1e-7 and min(decay_constraints(result.x)) >= -1e-7:
            candidates.append(result)
    if not candidates:
        raise RuntimeError("The waveform search found no feasible point")
    return wave(min(candidates, key=lambda candidate: candidate.fun).x)


def smoothstep(s):
    if s <= 0:
        return np.zeros(3)
    if s >= 1:
        return np.array([1., 0., 0.])
    return np.array([10*s**3 - 15*s**4 + 6*s**5, 30*s**2*(1-s)**2, 60*s*(1-s)*(1-2*s)])


@dataclass(frozen=True)
class Scenario:
    angle: float = 0.075
    kick: float = 0.35
    kick_time: float = 3.7
    launch: bool = False
    assist: bool = False


def simulate(model, wave, scenario, duration=10.0, sample_step=.01, method="DOP853"):
    n = model.n
    kick_time = scenario.kick_time
    completed = LAUNCH_TIME + 0.6 if scenario.launch else 0.0

    def drives(t, q, v):
        ramp, ds, dds = smoothstep((t - LAUNCH_TIME) / 0.6) / np.array([1, .6, .6**2])
        if not scenario.launch:
            ramp, ds, dds = 1, 0, 0
        y, dy, ddy = wave.evaluate(t)
        support = np.array([ramp*y, ramp*dy + ds*y, ramp*ddy + 2*ds*dy + dds*y])
        command = np.zeros(n)
        if scenario.launch and t < LAUNCH_TIME:
            ref, dref, ddref = -np.pi * smoothstep(t / LAUNCH_TIME)
            ref += np.pi
            dref /= LAUNCH_TIME
            ddref /= LAUNCH_TIME**2
            desired_acceleration = ddref + 55 * (ref - q) + 14 * (dref - v)
            command = model.inertia(q) @ desired_acceleration + model.bias(q, v, support[2])
        elif scenario.assist and t >= completed:
            command = model.h0 @ (-22 * np.sin(q) - 5 * v)
        return support, np.clip(np.linalg.solve(model.b, command), -TORQUE, TORQUE)

    def metrics(t, state):
        q, v = state[:n], state[n:2*n]
        (y, dy, ddy), torque = drives(t, q, v)
        a = model.acceleration(q, v, ddy, torque)
        force = model.support_force(q, v, a, ddy)
        power = np.r_[dy * force, torque * (model.b.T @ v)]
        return a, power, v @ model.d @ v, model.energy(q, v, y, dy), y, dy, ddy, force, torque

    def rhs(t, state):
        a, power, loss, *_ = metrics(t, state)
        return np.r_[state[n:2*n], a, power.sum() - loss, abs(power), loss]

    times = np.linspace(0, duration, round(duration / sample_step) + 1)
    initial_angles = np.full(n, np.pi) if scenario.launch else scenario.angle * (-1.)**np.arange(n)
    state = np.r_[initial_angles, np.zeros(2*n+3)]
    segments = []
    incident_energy = 0.0
    boundaries = sorted({0., duration, *[t for t in (kick_time, LAUNCH_TIME, completed)
                                         if 0 < t < duration]})
    for start, stop in zip(boundaries[:-1], boundaries[1:]):
        if start == kick_time and scenario.kick:
            before = metrics(start, state)[3]
            state[n:2*n] += scenario.kick * (-1.)**np.arange(n)
            incident_energy = metrics(start, state)[3] - before
        # Integrate the left-hand drive at phase boundaries. Absolute power has
        # cusps at zero crossings; resolve those independently of angle accuracy.
        def segment_rhs(t, z):
            return rhs(min(t, np.nextafter(stop, start)), z)

        res = solve_ivp(segment_rhs, (start, stop), state, method=method, dense_output=True,
                        rtol=2e-11, atol=1e-12, max_step=1/(32*wave.frequency))
        if not res.success:
            raise RuntimeError(res.message)
        selected = (times >= start) & ((times < stop) if stop < duration else (times <= stop))
        segments.append(res.sol(times[selected]).T)
        state = res.y[:, -1]
    states = np.concatenate(segments)
    diagnostics = [metrics(t, s) for t, s in zip(times, states)]
    energy = np.array([d[3] for d in diagnostics])
    balance = energy - energy[0] - states[:, 2*n] - incident_energy * (times >= kick_time)
    return {
        "time": times, "angles": states[:, :n], "velocity": states[:, n:2*n], "energy": energy,
        "power": np.array([d[1] for d in diagnostics]), "support": np.array([d[4:7] for d in diagnostics]),
        "force": np.array([d[7] for d in diagnostics]), "torque": np.array([d[8] for d in diagnostics]),
        "points": np.array([model.points(s[:n], d[4]) for s, d in zip(states, diagnostics)]),
        "balance_residual": balance, "absolute_work": states[-1, 2*n+1:-1],
    }
