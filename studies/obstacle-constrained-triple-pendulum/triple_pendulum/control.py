"""Single-motor sampled feedback and independent adaptive nonlinear simulation."""

from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are

from .geometry import margins
from .model import DOWN, DRIVE
from .verify import bernstein_steps, certify

SAMPLE_TIME = .015
HOLD_TIME = 2.4
Q = np.diag([28., 18., 12., .7, .22, .12])
R = .04
KICK_VECTOR = np.array([1., -.25, .12])


@dataclass
class Rollout:
    time: np.ndarray
    state: np.ndarray
    torque: np.ndarray
    energy: np.ndarray
    margins: np.ndarray
    lower: np.ndarray
    switch_time: float
    kick_time: float | None
    settled: bool
    mode: str
    terminal_error: np.ndarray
    spectral_radius: float

    @property
    def certified(self):
        # Saturation is an exact bound by construction, even at zero torque slack.
        return bool(np.min(self.lower[:4]) > 0 and self.lower[4] >= 0)


def sampled_model(plant, state, torque, dt):
    a, b = plant.linearize(state, torque)
    aug = np.zeros((7, 7))
    aug[:6, :6], aug[:6, 6:] = a, b
    transition = expm(aug * dt)
    return transition[:6, :6], transition[:6, 6:]


def riccati(a, b, p, dt):
    gain = (b.T @ p @ a) / (R * dt + (b.T @ p @ b).item())
    updated = Q * dt + a.T @ p @ (a - b @ gain)
    return gain[0], (updated + updated.T) / 2


def upright_gain(plant, target):
    a, b = sampled_model(plant, target, 0., SAMPLE_TIME)
    terminal = solve_discrete_are(a, b, Q * SAMPLE_TIME, [[R * SAMPLE_TIME]])
    gain, _ = riccati(a, b, terminal, SAMPLE_TIME)
    return a, b, gain, terminal


def feedback(plant, state, desired, nominal, gain, nonlinear):
    error = state - desired
    correction = float(-gain @ error)
    if not nonlinear:
        return correction
    # Set the actuated joint's acceleration to the reference plus its
    # linearized closed-loop deviation. Unactuated dynamics remain physical.
    linear, drive = plant.linearize(desired, nominal)
    virtual = (plant.rhs(desired, nominal)[3] + linear[3] @ error
               + drive[3, 0] * correction)
    drift = plant.rhs(state, nominal)[3]
    mass, _, _ = plant.terms(state[:3], state[3:])
    drive_at_state = np.linalg.solve(mass, DRIVE)[0]
    return float((virtual - drift) / drive_at_state)


def integrate(plant, state, torque, start, stop, tolerance):
    result = solve_ivp(lambda t, x: plant.rhs(x, torque(t)), (start, stop), state,
                       method="DOP853", dense_output=True, rtol=tolerance,
                       atol=tolerance / 20)
    if not result.success or not np.isfinite(result.y).all():
        raise RuntimeError("Adaptive integration failed")
    return result


class Nominal:
    """Independently integrated reference, with the optimizer's nodes as anchors."""

    def __init__(self, plant, plan):
        self.time, self.pieces = plan.time, []
        torque = lambda t: np.interp(t, plan.time, plan.torque)
        errors = []
        for i, (start, stop) in enumerate(zip(plan.time[:-1], plan.time[1:])):
            result = integrate(plant, plan.state[i], torque, start, stop, 2e-11)
            self.pieces.append(result.sol)
            errors.append(np.abs(result.y[:, -1] - plan.state[i + 1]))
        self.error = np.max(errors, axis=0)

    def __call__(self, t):
        i = np.clip(np.searchsorted(self.time, t, side="right") - 1, 0, len(self.pieces) - 1)
        return self.pieces[i](t)


def local_replay_error(plant, plan):
    """Independent, node-reset check of the integration defects in physical units."""
    return Nominal(plant, plan).error


def input_breakpoints(start, stop, time, nominal, correction, limit):
    """Split at every command slope change, including entries into saturation."""
    knots = np.r_[start, time[(start < time) & (time < stop)], stop]
    command = np.interp(knots, time, nominal) + correction
    crossings = []
    for i, (left, right) in enumerate(zip(command[:-1], command[1:])):
        for cap in (-limit, limit):
            if min(left, right) < cap < max(left, right):
                fraction = (cap - left) / (right - left)
                crossings.append(knots[i] + fraction * (knots[i + 1] - knots[i]))
    return np.unique(np.r_[knots, crossings])


def rollout(plant, scene, plan, *, kick=0., kick_phase="balance", mode="tvlqr",
            tolerance=2e-9, nominal=None):
    if mode not in {"nonlinear", "tvlqr", "feedforward"} or kick_phase not in {"balance", "swing"}:
        raise ValueError("Unknown controller or disturbance time")
    target = plan.state[-1]
    duration = float(plan.time[-1])
    swing_steps = int(np.ceil(duration / SAMPLE_TIME))
    swing_times = np.linspace(0., duration, swing_steps + 1)
    dt = duration / swing_steps
    hold_steps = round(HOLD_TIME / SAMPLE_TIME)
    times = np.r_[swing_times, duration + SAMPLE_TIME * np.arange(1, hold_steps + 1)]
    ref = Nominal(plant, plan) if nominal is None else nominal
    desired = np.array([ref(t) for t in swing_times[:-1]])
    a, b, balance_gain, terminal = upright_gain(plant, target)
    spectral_radius = max(abs(np.linalg.eigvals(a - b @ balance_gain[None, :])))
    gain = np.empty((swing_steps, 6))
    if mode != "feedforward":
        p = terminal
        for i in reversed(range(swing_steps)):
            mid = (times[i] + times[i + 1]) / 2
            a, b = sampled_model(plant, ref(mid), np.interp(mid, plan.time, plan.torque), dt)
            gain[i], p = riccati(a, b, p, dt)
    kick_step = (swing_steps + round(.36 / SAMPLE_TIME)
                 if kick_phase == "balance" else round(.60 * swing_steps))
    kick_time = float(times[kick_step]) if kick else None
    state = DOWN.copy()
    lower = np.full(5, np.inf)
    terminal_error = np.zeros(6)
    all_t, all_x, all_u = [], [], []
    for i, (start, stop) in enumerate(zip(times[:-1], times[1:])):
        if kick and i == kick_step:
            mass, _, _ = plant.terms(state[:3], state[3:])
            state[3:] += np.linalg.solve(mass, kick * KICK_VECTOR)
        if i >= swing_steps:
            correction = feedback(plant, state, target, 0., balance_gain, mode == "nonlinear")
        elif mode != "feedforward":
            correction = feedback(plant, state, desired[i], np.interp(start, plan.time, plan.torque),
                                  gain[i], mode == "nonlinear")
        else:
            correction = 0.

        def torque(t):
            nominal = np.interp(t, plan.time, plan.torque)
            return np.clip(nominal + correction, -scene.torque_max, scene.torque_max)

        knots = input_breakpoints(start, stop, plan.time, plan.torque, correction, scene.torque_max)
        lower[4] = min(lower[4], scene.torque_max - np.max(np.abs(torque(knots))))
        for a, b in zip(knots[:-1], knots[1:]):
            result = integrate(plant, state, torque, a, b, tolerance)
            pieces = bernstein_steps(result)
            for coefficients in pieces:
                lower[:4] = np.minimum(lower[:4], certify(plant, scene, coefficients))
            if b >= times[-1] - .30 - 1e-10:
                terminal_error = np.maximum(terminal_error, np.max(np.abs(pieces - target), axis=(0, 1)))
            # Retain both sides of sample-and-hold jumps and the optional impulse.
            sample = np.linspace(a, b, 3)
            all_t.extend(sample)
            all_x.extend(result.sol(sample).T)
            all_u.extend(torque(sample))
            state = result.y[:, -1].copy()

    t, x, u = np.asarray(all_t), np.asarray(all_x), np.asarray(all_u)
    settled = max(terminal_error[:3]) < .015 and max(terminal_error[3:]) < .035
    return Rollout(t, x, u, np.stack(plant.energy(x), axis=-1), margins(plant, scene, x, u),
                   lower, duration, kick_time, bool(settled), mode,
                   terminal_error, float(spectral_radius))
