"""Matched payloads, bed reorganization, mechanical work and contact heat."""
import numpy as np
from scipy.integrate import solve_ivp

from control import servo
from model import BEARING, Cavity, HIGH, LOW, WIDTH, rotation

SCENARIOS = {"Granular · 28 discs": (28, .48, .48, .08, "granular", False),
             "Granular · agitation": (28, .48, .48, .08, "granular", True),
             "Granular · coarse sparse bed": (16, .21, .66, .11, "granular", False),
             "Granular · sticky dense bed": (40, .69, .32, .045, "granular", False),
             "Empty cavity": (0, .0, .48, .08, "empty", False),
             "Equal fixed mass": (28, .0, .48, .08, "fixed", False),
             "Barotropic particle fluid": (28, .065, .28, .08, "liquid", False)}


def simulate(scenario, dt=.001, disturbance=0., duration=4.8, independent=False, settings=None,
             radius_scale=1.):
    number, friction, restitution, dispersion, fill, shaped = settings or SCENARIOS[scenario]
    model = Cavity(number, friction, restitution, dispersion, fill, radius_scale)
    state = np.r_[model.packed(), 0., 0., 0., 0.]
    initial_energy = model.assemble(state[:-4], 0.)[1]
    frames, max_overlap, max_torque, max_contacts = [], 0., 0., 0
    peak_load = external = 0.
    min_com, max_com = np.inf, -np.inf
    steps = round(duration/dt)
    kick_step, dt = round(3.45/duration*steps), duration/steps

    def rhs(t, s):
        command = servo(t, s, model.payload, 1.85, shaped)
        body, _, heat, _, _, _, _, _ = model.assemble(s[:-4], command)
        power = command*s[1]
        return np.r_[body, power, abs(power), heat, BEARING*s[1]**2]

    for i in range(steps+1):
        t = i*dt
        if i == kick_step and i < steps:
            old_energy = model.assemble(state[:-4], 0.)[1]
            state[1] += .075*(1+disturbance)/model.jbody
            external = model.assemble(state[:-4], 0.)[1]-old_energy
        torque = servo(t, state, model.payload, 1.85, shaped)
        sample = i % max(1, steps//152) == 0 or i == steps
        _, energy, _, contacts, overlap, p, edges, load = model.assemble(state[:-4], torque, sample)
        max_overlap = max(max_overlap, overlap)
        max_contacts = max(max_contacts, contacts)
        max_torque = max(max_torque, abs(torque))
        peak_load = max(peak_load, abs(load))
        rot = rotation(state[0])
        center = (model.particle_mass@p/model.payload if len(p) else np.array([0., .52])@rot)
        center_height = (center@rot.T)[1]
        min_com, max_com = min(min_com, center_height), max(max_com, center_height)
        if sample:
            corners = np.array([[-WIDTH/2, LOW], [WIDTH/2, LOW], [WIDTH/2, HIGH],
                                [-WIDTH/2, HIGH]])@rot
            outline = np.stack((corners, np.roll(corners, -1, axis=0)), axis=1).reshape(-1, 2)
            outline = np.vstack((outline, [0., 0.], np.array([0., LOW])@rot))
            rendered = np.r_[outline, p, [center]]
            if len(edges):
                network = edges.reshape(-1, 2)
                extension = np.c_[network[:, 0], np.zeros(len(network)), network[:, 1]].tolist()
            else:
                extension = []
            frames.append([t, np.c_[rendered[:, 0], np.zeros(len(rendered)),
                                    rendered[:, 1]].tolist(),
                           [energy, state[-2], state[-3], center_height], extension])
        if i == steps:
            break
        if independent:
            state = solve_ivp(rhs, (t, t+dt), state, method="RK23", rtol=4e-6,
                              atol=2e-8).y[:, -1]
        else:
            a = rhs(t, state)
            b = rhs(t+dt/2, state+dt*a/2)
            c = rhs(t+dt/2, state+dt*b/2)
            d = rhs(t+dt, state+dt*c)
            state += dt*(a+2*b+2*c+d)/6
    return {"metrics": {"particle_count": len(p), "payload_kg": float(model.payload),
                        "absolute_work_j": float(state[-3]), "collision_heat_j": float(state[-2]),
                        "max_overlap_m": max_overlap, "maximum_contacts": int(max_contacts),
                        "peak_motor_torque_nm": max_torque, "peak_payload_torque_nm": peak_load,
                        "bed_excursion_m": float(max_com-min_com),
                        "final_abs_lean_rad": float(abs(state[0])),
                        "energy_defect_j": float(energy-initial_energy-state[-4]+state[-2]
                                                 +state[-1]-external)},
            "frames": frames, "rod_count": 5, "particle_count": len(p)}


def sweep():
    trials = []
    for key, choices in {0: (16, 28, 40), 1: (.20, .48, .72),
                         2: (.32, .48, .66), 3: (0., .08, .13)}.items():
        for value in choices:
            settings = list(SCENARIOS["Granular · 28 discs"])
            settings[key] = value
            result = simulate("Granular · 28 discs", settings=settings, dt=.0015)["metrics"]
            trials.append({"coordinate": ["count", "friction", "restitution", "dispersion"][key],
                           "value": value, "work_j": result["absolute_work_j"],
                           "heat_j": result["collision_heat_j"],
                           "final_lean_rad": result["final_abs_lean_rad"]})
    return trials
