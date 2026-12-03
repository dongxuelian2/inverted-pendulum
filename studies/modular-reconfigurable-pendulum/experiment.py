"""Split the two-plus-three assembly, maneuver on its supports and re-dock."""
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import null_space

from control import command, projected_linearization
from model import (LENGTH, drives, dynamics, latch_constraints, lock, mechanical,
                   points, port)

SCENARIOS = {
    "Serial redocking": ("serial", True, 1.65, .52),
    "Switch to parallel port": ("parallel", True, 2.15, .44),
    "Matched fixed topology": ("serial", False, 1.65, .52),
    "Missed lock deadline": ("parallel", True, .32, .85),
    "Single-module isolation": ("serial", True, 1.90, .39),
}


def simulate(scenario, dt=.012, disturbance=0., duration=6., *,
             method="RK45", settings=None, collar=None):
    destination, open_latch, travel, excursion = settings or SCENARIOS[scenario]
    split = 1 if scenario == "Single-module isolation" else 2
    deadline = 1.65 if scenario == "Missed lock deadline" else duration
    initial = np.zeros(19)
    initial[2] = sum(LENGTH[:split])
    topology, offset = "serial", np.zeros(2)
    events, samples = [], []
    capture_loss = peak_load = max_residual = 0.
    initial_energy = mechanical(initial[:8], initial[8:16], split)[2]
    previous = initial
    release, kick = .65, 1.06

    def rhs(t, s):
        q, v = s[:8], s[8:16]
        u = command(t, q, v, topology, destination, travel, excursion, split)
        a, _, _, loss = dynamics(q, v, u, topology, offset, split, collar)
        return np.r_[v, a, u@v[drives(split)], np.abs(u*v[drives(split)]).sum(), loss]

    segments = sorted({0., release, kick, deadline, duration})
    segments = [t for t in segments if t <= duration]
    time = 0.
    for end in segments[1:]:
        while time < end-2e-12:
            # A lock command is issued only after the transfer phase has ended.
            def trigger(t, s):
                q, v = s[:8], s[8:16]
                p, jac, _ = port(q, v, destination, split=split)
                a = q[2+split] if destination == "serial" else 0.
                w = v[2+split] if destination == "serial" else 0.
                return max(np.linalg.norm(q[1:3]-p)/.008,
                           np.linalg.norm(v[1:3]-jac@v)/.11,
                           abs(q[3+split]-a)/.11, abs(v[3+split]-w)/.53,
                           1 + (release+travel-t)*20) - 1
            trigger.terminal = True
            trigger.direction = -1
            armed = open_latch and topology is None and time < deadline-1e-10
            sol = solve_ivp(rhs, (time, end), previous, max_step=dt, rtol=3e-8,
                            atol=2e-10, method=method, events=trigger if armed else None)
            for t, s in zip(sol.t[1:], sol.y.T[1:]):
                q, v = s[:8], s[8:16]
                u = command(t, q, v, topology, destination, travel, excursion, split)
                _, load, energy, _ = dynamics(q, v, u, topology, offset, split, collar)
                peak_load = max(peak_load, np.linalg.norm(load))
                if topology:
                    gap, _, _ = latch_constraints(q, v, topology, offset, split)
                    max_residual = max(max_residual, np.linalg.norm(gap))
                samples.append((t, s, topology, np.linalg.norm(load), energy))
            time = sol.t[-1]
            previous = sol.y[:, -1].copy()
            if sol.status == 1:
                capture = lock(previous[:8], previous[8:16], destination, split)
                if capture is None:
                    events.append({"kind": "rejected lock", "time": time})
                    previous = solve_ivp(rhs, (time, end), previous, max_step=dt,
                                         rtol=3e-8, atol=2e-10).y[:, -1]
                    time = end
                else:
                    topology = destination
                    offset, previous[8:16], impulse, capture_loss = capture
                    events.append({"kind": f"{destination} lock", "time": time,
                                   "impulse": float(np.linalg.norm(impulse))})
        if end == release and open_latch:
            _, load, _, _ = dynamics(previous[:8], previous[8:16],
                                     command(end, previous[:8], previous[8:16],
                                             topology, destination, travel, excursion, split),
                                     topology, offset, split, collar)
            if np.linalg.norm(load) < 24:
                if collar is not None:
                    gap = latch_constraints(previous[:8], previous[8:16], topology, offset, split)[0]
                    previous[18] += .5*collar[0]*(gap@gap)
                topology = None
                events.append({"kind": "release", "time": end, "load": float(np.linalg.norm(load))})
        if end == kick and disturbance:
            q, v = previous[:8], previous[8:16]
            mass, _, energy, _ = mechanical(q, v, split)
            impulse = np.zeros(8)
            impulse[3] = .12*disturbance
            change = np.linalg.solve(mass, impulse)
            if topology:
                _, jac, _ = latch_constraints(q, v, topology, offset, split)
                mobility = np.linalg.solve(mass, jac.T)
                change -= mobility @ np.linalg.solve(jac@mobility, jac@change)
            previous[8:16] += change
            previous[16] += mechanical(q, previous[8:16], split)[2]-energy
    def xyz(p, y=0.):
        return [p[0], y, p[1]]

    frames = []
    for time, s, mode, load, energy in samples[::max(1, len(samples)//170)]:
        q, v = s[:8], s[8:16]
        centers, _, _, directions = points(q, v, split)
        arms = []
        for i, (p, d) in enumerate(zip(centers, directions)):
            arms += [xyz(p-LENGTH[i]*d/2), xyz(p+LENGTH[i]*d/2)]
        # The socket linkage is visible only while its latch is engaged.
        hub = port(q, v, "parallel", split=split)[0]
        connector = port(q, v, mode, split=split)[0] if mode else hub
        arms += [xyz([q[0], 0.], -.19), xyz([q[0], 0.], .19),
                 xyz([q[1], 0.], .12), xyz(q[1:3], .12),
                 xyz([q[0], 0.]), xyz(hub), xyz(connector),
                 xyz(q[1:3]) if mode else xyz(connector)]
        frames.append([time, arms, [energy, load, s[17], 1. if mode else 0.]])
    q, v = previous[:8], previous[8:16]
    energy = dynamics(q, v, np.zeros(5), topology, offset, split, collar)[2]
    return {
        "metrics": {"events": events, "subchain_lengths": [split, 5-split],
                    "latch_load_feasible": bool(peak_load <= 52), "peak_latch_load_n": peak_load,
                    "constraint_residual_m": max_residual,
                    "absolute_work_j": float(previous[17]), "impact_heat_j": float(capture_loss),
                    "energy_defect_j": float(energy-initial_energy-previous[16]
                                              +previous[18]+capture_loss),
                    "final_max_lean_rad": float(np.max(np.abs(q[3:]))),
                    "peak_relative_excursion_m": float(max(abs(s[1]-port(s[:8], s[8:16],
                                                                        destination, split=split)[0][0])
                                                           for _, s, _, _, _ in samples))},
        "frames": frames,
    }


def tangent_report():
    report = {}
    for topology in (None, "serial", "parallel"):
        q = np.zeros(8)
        tangent = np.eye(8)
        if topology is not None:
            q[1:3] = port(q, np.zeros(8), topology)[0]
            _, jac, _ = latch_constraints(q, np.zeros(8), topology, (0., 0.))
            tangent = null_space(jac)
        a, b = projected_linearization(q, topology, tangent)
        unstable = [lam for lam in np.linalg.eigvals(a) if lam.real >= -1e-8]
        report[topology or "separated"] = {
            "configuration_dimension": tangent.shape[1],
            "unstable_modes": len(unstable),
            "minimum_unstable_pbh_singular_value": float(min(
                np.linalg.svd(np.c_[lam*np.eye(len(a))-a, b], compute_uv=False)[-1]
                for lam in unstable)),
        }
    return report


def optimize_transfer():
    """Bounded continuous travel time search for each discrete socket."""
    from scipy.optimize import minimize_scalar

    output = []
    for name in ("Serial redocking", "Switch to parallel port"):
        port_name, _, _, excursion = SCENARIOS[name]
        def score(travel):
            result = simulate(name, settings=(port_name, True, travel, excursion),
                              duration=4.6, dt=.028)["metrics"]
            capture = next((e for e in result["events"] if e["kind"].endswith(" lock")), None)
            return (result["absolute_work_j"]+2.5*capture["time"]
                    if capture and result["latch_load_feasible"] else 1e3)
        fit = minimize_scalar(score, bounds=(1.05, 2.85), method="bounded",
                              options={"maxiter": 9, "xatol": .04})
        output.append({"port": port_name, "duration_s": float(fit.x),
                       "finite_search_objective": float(fit.fun)})
    return output
