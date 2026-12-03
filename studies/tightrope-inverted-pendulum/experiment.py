"""Moving load trials with non-prescribed cable state and mesh refinement."""
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import root

from control import anchors, servo
from model import Cable, SPAN, shape

SCENARIOS = {"Fixed pretension": ("fixed", 22, .017),
             "Active anchor screws": ("active", 22, .017),
             "Wave-aware traversal": ("wave aware", 22, .017),
             "Fine-mesh verification": ("wave aware", 44, .017),
             "Low-pretension stress": ("wave aware", 22, .006)}


def simulate(scenario, dt=.016, disturbance=0., duration=8., method="RK45"):
    policy, elements, preload = SCENARIOS[scenario]
    model = Cable(elements, preload)
    n = model.qsize
    zero = np.zeros(n)
    q0 = np.r_[np.c_[np.linspace(0, SPAN, elements+1)[1:-1],
                      np.zeros((elements-1, 2))].ravel(), 1.15, 0., 0.]
    def static(cable):
        return model.assemble(np.r_[cable, q0[-3:]], zero, np.zeros(3),
                              (0., 0., 0.))[1][:-3]
    q0[2:-3:3] = -.04*q0[:-3:3]*(SPAN-q0[:-3:3])
    equilibrium = root(static, q0[:-3], tol=1e-12)
    if np.linalg.norm(equilibrium.fun, np.inf) > 1e-6:
        raise ValueError("Cable equilibrium could not be resolved")
    q0[:-3] = equilibrium.x
    q0[-2:] = [.085, -.05]
    state = np.r_[q0, zero, 0., 0., 0., 0.]
    initial_energy = model.assemble(q0, zero, np.zeros(3), anchors(0., policy), True)[6]

    def evaluate(t, s):
        q, v = s[:n], s[n:2*n]
        boundary = anchors(t, policy)
        act = servo(t, q, v, model, policy)
        details = model.assemble(q, v, act, boundary, True)
        # Coulomb stick limit expressed in the actual spline tangent metric.
        nodes = details[1]
        index, _, first, _ = shape(q[-3], model.h)
        metric = np.linalg.norm(first@nodes[index])
        for _ in range(5):
            limit = .52*details[-1]*metric
            if abs(act[0]) <= limit*(1.+1e-6):
                break
            act[0] = np.clip(act[0], -limit, limit)
            details = model.assemble(q, v, act, boundary, True)
        return act, details, boundary, metric

    def rhs(t, s):
        u, data, boundary, _ = evaluate(t, s)
        v = s[n:2*n]
        anchor_powers = data[-2][:, 0]*boundary[1]*np.array([-1., 1.])
        power = u*v[-3:]
        return np.r_[v, data[0], power.sum()+anchor_powers.sum(), np.abs(power).sum(),
                     np.abs(anchor_powers).sum(), data[-3]]

    period = 2.6
    external = 0.
    solutions = []
    for a, b in zip([0., period], [min(period, duration), duration]):
        if b <= a:
            break
        sol = solve_ivp(rhs, (a, b), state, dense_output=True, max_step=dt, method=method,
                        rtol=1e-7, atol=1e-12)
        if not sol.success:
            raise RuntimeError(sol.message)
        solutions.append(sol)
        state = sol.y[:, -1].copy()
        if b < duration:
            q, v = state[:n], state[n:2*n]
            mass = model.assemble(q, v, np.zeros(3), anchors(b, policy))[0]
            impulse = np.zeros(n)
            impulse[3*(elements//2-1)+1] = .085*(1+disturbance)
            before = model.assemble(q, v, np.zeros(3), anchors(b, policy), True)[6]
            v += np.linalg.solve(mass, impulse)
            external += model.assemble(q, v, np.zeros(3), anchors(b, policy), True)[6]-before

    frames = []
    minimum_tension, maximum_strain, maximum_load, traction = np.inf, 0., 0., 0.
    for t in np.unique(np.r_[np.linspace(0., duration, 181), period if period <= duration else duration]):
        s = next(sol.sol(t) for sol in solutions if t <= sol.t[-1]+1e-12)
        act, data, _, metric = evaluate(t, s)
        _, nodes, support, tip, tensions, strains, energy, _, _, normal = data
        minimum_tension = min(minimum_tension, float(min(tensions)))
        maximum_strain = max(maximum_strain, float(max(strains)))
        maximum_load = max(maximum_load, float(normal))
        traction = max(traction, abs(act[0])/max(normal*metric, 1e-9))
        segments = np.stack((nodes[:-1], nodes[1:]), axis=1).reshape(-1, 3).tolist()
        segments.extend([support.tolist(), tip.tolist()])
        frames.append([t, segments,
                       [energy, float(min(tensions)), s[-3]+s[-2], float(np.max(np.abs(s[n-2:n])))],
                       tensions.tolist()])
    return {"metrics": {
        "elements": elements, "final_material_coordinate_m": float(state[n-3]),
        "final_lean_rad": float(np.linalg.norm(state[n-2:n])),
        "minimum_tension_n": minimum_tension, "maximum_cable_strain": maximum_strain,
        "peak_friction_ratio": float(traction),
        "peak_carriage_normal_load_n": maximum_load, "drive_work_j": float(state[-3]),
        "anchor_work_j": float(state[-2]), "energy_defect_j":
        float(frames[-1][2][0]-initial_energy-state[-4]+state[-1]-external)},
        "frames": frames, "rod_count": elements+1, "cable_segments": elements}
