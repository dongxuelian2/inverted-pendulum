"""Time-varying Riccati tracking and nonlinear independent replay."""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicHermiteSpline
from scipy.linalg import expm, solve_discrete_are

from optimize import FORCE, POWER, symbolic


class Tracker:
    def __init__(self, beam, seed, step=.0125):
        n = beam.dofs
        self.beam = beam
        self.duration = seed["duration"]
        self.step = step
        path = np.asarray(seed["states"])
        self.forces = np.asarray(seed["forces"])
        self.knots = np.linspace(0, self.duration, len(path))
        self.reference = CubicHermiteSpline(
            self.knots, path, np.array([beam.rhs(z,u) for z,u in zip(path,self.forces)])
        )
        self.ticks = np.arange(0., self.duration, step)
        _, _, jacobian = symbolic(beam)
        costs = np.r_[18., 95., 10*np.arange(1,n-1)**2, 2.5, 7., .04*np.ones(n-2)]
        state_cost = np.diag(costs)
        effort_cost = np.array([[.09]])

        def matrices(z, u):
            a, b = (np.array(m) for m in jacobian(z,u))
            generator = np.block([[a, b], [np.zeros((1,2*n+1))]])
            discrete = expm(step*generator)[:2*n]
            return discrete[:,:2*n], discrete[:, 2*n:]

        a, b = matrices(beam.endpoint(True), 0.)
        value = solve_discrete_are(a, b, state_cost, effort_cost)
        self.terminal = np.linalg.solve(effort_cost+b.T@value@b, b.T@value@a).ravel()
        gain = []
        for tick in self.ticks[::-1]:
            a, b = matrices(self.reference(tick), self.nominal_force(tick))
            k = np.linalg.solve(effort_cost+b.T@value@b, b.T@value@a)
            value = state_cost + a.T@value@(a-b@k)
            value = (value+value.T)/2
            gain.append(k.ravel())
        self.gain = np.array(gain[::-1])

    def nominal_force(self, t):
        return np.interp(t, self.knots, self.forces)

    def command(self, t, state, feedback):
        n = self.beam.dofs
        if t >= self.duration:
            reference = self.beam.endpoint(True)
            gain = self.terminal
            force = 0.
        else:
            reference = self.reference(t)
            i = min(int(t/self.step), len(self.ticks)-1)
            gain = self.gain[i]
            force = self.nominal_force(t)
        if feedback:
            error = state - reference
            error[1] = np.arctan2(np.sin(error[1]), np.cos(error[1]))
            force -= gain @ error
        cap = min(FORCE, POWER/max(abs(state[n]), .01))
        return np.clip(force, -cap, cap)


def project(state, n):
    q, v = np.split(state, 2)
    return np.r_[q[:n],v[:n]]


def replay(plant, tracker, kick=0., offset=0., kick_time=1.25, feedback=True,
           duration=5.3, step=.0125, method="DOP853", initial_bend=0.):
    n = plant.dofs
    initial = plant.endpoint(False)
    initial[1] += offset
    if initial_bend:
        if plant.modes < 1:
            raise ValueError("A bent initial state requires a flexible beam")
        initial[2] = initial_bend
    state = np.r_[initial, np.zeros(3)]
    initial_energy = sum(plant.energy(*np.split(initial,2)))
    impact_work = 0.
    sign = np.zeros(2*n)
    sign[n+1] = 1.
    if n>2:
        sign[n+2] = -.7

    def force(t, z):
        return tracker.command(t, project(z,tracker.beam.dofs), feedback)

    def rhs(t, full):
        z = full[:2*n]
        u = force(t,z)
        speed = z[n:]
        power = u*speed[0]
        loss = speed @ plant.damping @ speed
        return np.r_[plant.rhs(z,u),power,abs(power),loss]

    times = np.unique(np.r_[np.linspace(0, duration, round(duration/step)+1),
                            kick_time if 0 < kick_time < duration else [], tracker.duration])
    breaks = sorted({0.,duration,*tracker.ticks[1:],tracker.duration,
                     *([kick_time] if 0 < kick_time < duration else [])})
    all_states = []
    for start,stop in zip(breaks[:-1],breaks[1:]):
        if start == kick_time:
            before = sum(plant.energy(*np.split(state[:2*n],2)))
            state[:2*n] += kick*sign
            impact_work = sum(plant.energy(*np.split(state[:2*n],2))) - before
        valid = (times >= start) & ((times < stop) if stop < duration else (times <= stop))
        solution = solve_ivp(rhs,(start,stop),state,dense_output=True,method=method,
                             rtol=5e-8,atol=5e-10,max_step=.0125)
        if not solution.success:
            raise RuntimeError(solution.message)
        all_states.extend(solution.sol(times[valid]).T if np.any(valid) else [])
        state = solution.y[:,-1]
    history = np.array(all_states)
    states = history[:,:2*n]
    force_history = np.array([force(t,z) for t,z in zip(times,states)])
    energy = np.array([plant.energy(*np.split(z,2)) for z in states])
    balance = energy.sum(axis=1)-initial_energy-history[:,2*n]+history[:,2*n+2]
    balance -= impact_work*(times>=kick_time)
    shape, curvature, moment, pin = map(np.array,zip(*[plant.samples(z,u,sections=41)
                                                       for z,u in zip(states,force_history)]))
    return {"time":times,"state":states,"force":force_history,"power":force_history*states[:,n],
            "energy":energy,"balance":balance,"work":history[:,2*n+1],"shape":shape,
            "curvature":curvature,"moment":moment,"pin":pin}
