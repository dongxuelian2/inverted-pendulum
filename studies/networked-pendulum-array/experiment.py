"""Nonlinear finite-network trials with torque saturation and explicit failures."""
import time

import numpy as np
from scipy.integrate import solve_ivp

from control import Feedback, TORQUE_LIMIT, even_layout, grounded_margin, modal_test
from model import DAMPING, acceleration, energy, elasticity

from model import graph

SCENARIOS = {
    "10 rods · chain capture": (10, "chain", "central", False, False),
    "50 rods · ring impulse": (50, "ring", "central", False, False),
    "100 rods · grid recovery": (100, "grid", "central", False, True),
    "100 rods · delayed local feedback": (100, "grid", "local", False, True),
    "50 rods · irregular graph": (50, "irregular", "central", False, True),
    "150 rods · reduced modal ring": (150, "ring", "modal", False, False),
    "10 rods · collective swing-up": (10, "chain", "central", True, False),
    "10 rods · traveling launch": (10, "chain", "central", True, True),
    "10 rods · symmetric obstruction": (10, "ring", "local", False, False),
}


def simulate(scenario, dt=.0125, disturbance=0., duration=8.):
    n, kind, method, launch, fault = SCENARIOS[scenario]
    edges = graph(n, kind)
    nodes = even_layout(n, kind, 2 if launch else 3)
    if "obstruction" in scenario:
        nodes = np.array([0])
    inertia = np.ones(n)
    if fault:
        inertia += .05*np.sin(2.8*np.arange(n))
    initial_edges, initial_nodes = edges, nodes
    margin = grounded_margin(n, edges, nodes)
    values, vectors, unstable, blocked, conditioning = modal_test(n, edges, nodes)
    started = time.perf_counter()
    feedback = Feedback(n, edges, nodes, inertia, method)
    solve_time = time.perf_counter()-started
    t_drop = 2.5
    wave_offsets = np.arange(len(nodes))*.16 if "traveling" in scenario.lower() else 0.
    angles = np.pi*np.ones(n) if launch else .12*np.cos(.83*np.arange(n))+.045
    if blocked:
        angles += .07*vectors[:, 1]*np.sqrt(n)
    state = np.r_[angles, np.zeros(n), 0., 0., 0.]
    initial_energy = energy(angles, state[n:2*n], edges, inertia)
    positions = (np.column_stack((np.arange(n) % int(np.sqrt(n)),
                                  np.arange(n)//int(np.sqrt(n)))) if kind == "grid"
                 else np.column_stack((np.arange(n), np.zeros(n))))
    if kind == "ring":
        theta = np.arange(n)*2*np.pi/n
        positions = (n/(2*np.pi))*np.column_stack((np.cos(theta), np.sin(theta)))
    positions = (positions-positions.mean(axis=0))*.51
    frames, max_torque, lost_energy, external_work = [], 0., 0., 0.
    saturated = 0
    failed = False
    cut = None
    history = [state.copy()]
    steps = int(round(duration/dt))
    dt = duration/steps
    error_history = []
    allocation = np.zeros(n)

    for k in range(steps+1):
        t = k*dt
        q, v = state[:n], state[n:2*n]
        if k == round(t_drop/dt):
            impulse = .55*(1+disturbance)
            before = energy(q, v, edges, inertia)
            v[n//2] += impulse/inertia[n//2]
            external_work = energy(q, v, edges, inertia)-before
            if fault and not launch:
                if len(nodes) > 1:
                    nodes = np.delete(nodes, len(nodes)//2)
                cut = np.argmin(np.abs(edges[:, 0]-n//2))
                lost_energy = elasticity(q, edges)[1]-elasticity(q, np.delete(edges, cut, axis=0))[1]
                edges = np.delete(edges, cut, axis=0)
                feedback = Feedback(n, edges, nodes, inertia, method)
                failed = True
        measured = history[max(0, k-round(.055/dt))] if method == "local" else state
        theta, rate = measured[:n], measured[n:2*n]
        if launch and (t < 3.4 or np.max(np.abs(q)) > .7):
            raw = feedback.launch(t, theta, rate, wave_offsets)
        else:
            raw = feedback.balance(theta, rate)
        allocation[:] = 0.
        allocation[nodes] = np.clip(raw, -TORQUE_LIMIT, TORQUE_LIMIT)
        max_torque = max(max_torque, float(np.max(np.abs(allocation))))
        saturated += int(np.any(np.abs(raw) > TORQUE_LIMIT))
        current_energy = energy(q, v, edges, inertia)
        error_history.append(float(np.sqrt(np.mean(q**2))))
        if k % max(1, steps//160) == 0 or k == steps:
            tips = np.column_stack((positions[:, 0]+.43*np.sin(q), positions[:, 1], .65*np.cos(q)))
            roots = np.column_stack((positions, np.zeros(n)))
            points = np.stack((roots, tips), axis=1).reshape(-1, 3).tolist()
            links = tips[initial_edges]
            if cut is not None:
                links[cut, 1] = links[cut, 0]
            points += links.reshape(-1, 3).tolist()
            frames.append([t, points, [current_energy, error_history[-1],
                                       state[-2], 1. if failed else 0.]])
        if k == steps:
            break

        def rhs(_, s):
            angle, speed = s[:n], s[n:2*n]
            work = allocation*speed
            return np.r_[speed, acceleration(angle, speed, allocation, edges, inertia),
                         work.sum(), np.abs(work).sum(), DAMPING*(speed@speed)]
        if dt >= .02:
            state = solve_ivp(rhs, (0, dt), state, rtol=2e-9, atol=2e-11).y[:, -1]
        else:
            a = rhs(0., state)
            b = rhs(0., state+dt*a/2)
            c = rhs(0., state+dt*b/2)
            d = rhs(0., state+dt*c)
            state = state+dt*(a+2*b+2*c+d)/6
        history.append(state.copy())
    return {"metrics": {
        "nodes": n, "motors": initial_nodes.tolist(), "blocked_unstable_modes": blocked,
        "unstable_modes": unstable, "pbh_minimum_singular_value": conditioning,
        "grounded_stiffness_margin": margin, "feedback_coordinates":
        int(feedback.basis.shape[1]*2 if feedback.basis is not None else 2*n),
        "max_graph_stiffness": float(values[-1]), "absolute_work_j": float(state[-2]),
        "energy_defect_j": float(current_energy-initial_energy-state[-3]+state[-1]
                                 +lost_energy-external_work),
        "peak_torque_nm": max_torque, "saturation_fraction": saturated/(steps+1),
        "final_rms_rad": error_history[-1], "final_max_abs_rad": float(np.max(np.abs(state[:n]))),
        "fault": failed, "gain_solve_seconds": solve_time,
        "achieved_capture": bool(np.max(np.abs(state[:n])) < .08)},
        "frames": frames, "rod_count": n, "motor_indices": initial_nodes.tolist()}


def layouts():
    output = []
    for kind in ("chain", "ring", "grid", "irregular"):
        edges = graph(50, kind)
        for spacing in (2, 3, 5, 10):
            nodes = even_layout(50, kind, spacing)
            _, _, unstable, blocked, sigma = modal_test(50, edges, nodes)
            output.append({"graph": kind, "motors": len(nodes), "unstable": unstable,
                           "blocked": blocked, "pbh_minimum": sigma,
                           "grounded_margin": grounded_margin(50, edges, nodes)})
    return output
