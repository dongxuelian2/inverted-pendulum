"""Matched randomized seas, start from hanging, frequency response and radiation memory."""
import numpy as np
from scipy.integrate import solve_ivp

from control import Pilot
from model import (DRAG, MEMORY_COUPLING, MEMORY_RATE, Seas, kinematics, mechanical)

SCENARIOS = {"Random sea · predictive": ("forecast", "random", False, False),
             "Random sea · joint feedback": ("joint", "random", False, False),
             "Random sea · pendulum only": ("pendulum", "random", False, False),
             "Same sea · radiation-memory verification": ("forecast", "random", False, True),
             "Hanging launch in regular waves": ("forecast", "regular", True, False),
             "Extreme multidirectional sea": ("forecast", "extreme", False, True)}


def simulate(scenario, dt=.036, disturbance=0., duration=16., *, method="DOP853"):
    policy, kind, launch, memory = SCENARIOS[scenario]
    pilot, sea = Pilot(policy, launch), Seas(kind)
    state = np.zeros(27)
    state[6] = np.pi if launch else .18
    state[7] = -.045
    state[3:5] = [.035, -.035]
    strength = 1.+.25*disturbance
    start_energy = mechanical(state[:8], state[8:16])[2]

    def evaluate(t, s):
        q, v, radiation = s[:8], s[8:16], s[16:22]
        act = pilot.force(t, q, v, sea, strength)
        wave = sea.load(t, q, strength)
        mass, passive, energy, mapping = mechanical(q, v)
        loss = DRAG@(v*v)
        if memory:
            passive[:6] -= radiation
            energy += .5*(radiation**2)@(1/MEMORY_COUPLING)
            loss += (radiation**2)@(MEMORY_RATE/MEMORY_COUPLING)
        force = mapping@act
        acceleration = np.linalg.solve(mass, passive+force+wave-DRAG*v)
        mechanical_power = act*(mapping.T@v)
        electrical_proxy = .71*np.sum(np.abs(act[:8])**1.5)+np.abs(mechanical_power[8:]).sum()/.79
        return acceleration, wave, mechanical_power, energy, loss, electrical_proxy, act

    def rhs(t, s):
        v, radiation = s[8:16], s[16:22]
        acc, wave, power, _, loss, proxy, _ = evaluate(t, s)
        memory_rate = MEMORY_COUPLING*v[:6]-MEMORY_RATE*radiation if memory else np.zeros(6)
        return np.r_[v, acc, memory_rate, power.sum(), np.abs(power).sum(), loss,
                     wave@v, proxy]

    sol = solve_ivp(rhs, (0, duration), state, dense_output=True,
                    rtol=3e-8, atol=3e-10, max_step=dt, method=method)
    if not sol.success:
        raise RuntimeError(sol.message)
    frames, lean, hull, power = [], [], [], []
    c = np.array([[-.74, -.56, .04], [.74, -.56, .04],
                  [.74, .56, .04], [-.74, .56, .04]])
    offsets = np.linspace(-1.8, 1.8, 8)
    gx, gy = np.meshgrid(offsets, offsets)
    grid = np.c_[gx.ravel(), gy.ravel()]
    wave_edges = np.array([(i, i+1) for i in range(len(grid)-1) if (i+1)%len(offsets)]
                          + [(i, i+len(offsets)) for i in range(len(grid)-len(offsets))])
    for t in np.linspace(0., duration, 181):
        s = sol.sol(t)
        _, wave, _, energy, _, proxy, act = evaluate(t, s)
        q = s[:8]
        rotation, _, bob, _ = kinematics(q)
        tip = rotation@[0., 0., .28] + q[:3]
        outline = (c @ rotation.T)+q[:3]
        lines = np.stack((outline, np.roll(outline, -1, axis=0)), axis=1).reshape(-1, 3)
        surface = np.c_[grid, -.10+sea.elevation(t, grid)]
        world = np.r_[np.vstack((tip, bob)), lines, surface[wave_edges].reshape(-1, 3)]
        lean.append(float(np.arccos(np.clip((bob-tip)[2]/np.linalg.norm(bob-tip), -1, 1))))
        hull.append(np.r_[q[2], q[3:5]])
        power.append(float(np.max(np.abs(act[:8]))))
        frames.append([t, world.tolist(), [energy, np.linalg.norm(wave[:6]), s[-1], lean[-1]]])
    peak = np.array(hull)
    result = sol.y[:, -1]
    return {"metrics": {"world_lean_rms_rad": float(np.sqrt(np.mean(np.square(lean[55:])))),
                        "world_lean_peak_final_two_thirds_rad": float(max(lean[60:])),
                        "hull_motion_rms": np.sqrt(np.mean(peak[55:]**2, axis=0)).tolist(),
                        "peak_thruster_n": max(power), "absolute_actuator_work_j": float(result[-4]),
                        "electrical_energy_proxy_j": float(result[-1]),
                        "energy_defect_j": float(frames[-1][2][0]-start_energy-result[-5]
                                                 +result[-3]-result[-2]),
                        "final_relative_lean_rad": float(np.linalg.norm(result[6:8]))},
            "frames": frames, "rod_count": 5, "water_segments": len(wave_edges)}


def frequency_response():
    pilot = Pilot("joint", False)
    state, inertia = pilot.a, pilot.inverse
    witness = []
    for frequency in np.linspace(.5, 4.8, 44):
        wave = np.zeros(8)
        wave[4] = 1.
        matrix = 1j*frequency*np.eye(16)-state+np.vstack((np.zeros((8, 8)), inertia))@pilot.gain
        response = np.linalg.solve(matrix, np.r_[np.zeros(8), inertia@wave])
        witness.append([frequency, float(abs(response[4])), float(abs(response[4]+response[6]))])
    return witness
