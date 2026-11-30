"""Reproduce the modal and nonlinear comparisons and export lab trajectories."""

import json
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from control import Scenario, averaged_growth, floquet, growth, optimize, simulate
from model import G, Chain, Wave

ROOT = Path(__file__).resolve().parent
SCENARIOS = {
    "stable": Scenario(),
    "unstable": Scenario(),
    "assisted": Scenario(assist=True),
    "launch": Scenario(launch=True, assist=False),
}


def phase_map(rates, damping, harmonic_ratio, frequencies=56, amplitudes=64):
    """Integrate all modal fundamental matrices on the same phase mesh."""
    f = np.linspace(4, 18, frequencies)
    a = np.linspace(.012, .10, amplitudes)
    frequency, amplitude, rate = np.meshgrid(f, a, rates, indexing="ij")
    omega = 2 * np.pi * frequency
    shape = frequency.shape + (2, 2)
    phi = np.broadcast_to(np.eye(2), shape).copy()
    steps = 128
    h = 1 / (steps * frequency)[..., None, None]
    time = np.linspace(0, 2*np.pi, 2*steps+1)
    profile = np.cos(time) + 9*harmonic_ratio*np.cos(3*time)

    def derivative(matrix, factor):
        return np.stack((matrix[..., 1, :],
                         factor[..., None] * matrix[..., 0, :] - damping * matrix[..., 1, :]), axis=-2)

    for p0, pm, p1 in zip(profile[:-2:2], profile[1::2], profile[2::2]):
        k0, km, k1 = [rate*(G - omega**2*amplitude*p) for p in (p0, pm, p1)]
        r0 = derivative(phi, k0)
        rm = derivative(phi+h*r0/2, km)
        rn = derivative(phi+h*rm/2, km)
        r1 = derivative(phi+h*rn, k1)
        phi += h * (r0 + 2*rm + 2*rn + r1)/6
    growths = np.log(abs(np.linalg.eigvals(phi)).max(axis=-1))*frequency
    averaged_stable = 0.5 * (2*np.pi*f[:, None]*a)**2 * (1+9*harmonic_ratio**2) > G/min(rates)
    return {"frequency": f.tolist(), "amplitude": a.tolist(), "growth": growths.max(axis=-1).tolist(),
            "averaged": averaged_stable.tolist()}


def independent_monodromy(rate, damping, wave):
    def derivative(t, state):
        theta, speed = state.reshape(2, 2)
        return np.array([speed, rate*(G+wave.evaluate(t)[2])*theta-damping*speed]).flatten()

    result = solve_ivp(derivative, (0, 1/wave.frequency), np.eye(2).flatten(),
                       method="DOP853", atol=1e-12, rtol=1e-12)
    return result.y[:, -1].reshape(2, 2)


def display_run(data):
    keys = ("time", "points", "angles", "energy", "power", "support")
    return {key: data[key][::4].round(6).tolist() for key in keys}


def summary(data, wave, scenario):
    angles = np.arctan2(np.sin(data["angles"]), np.cos(data["angles"]))
    phase_ticks = np.arange(np.ceil(wave.frequency*(scenario.kick_time+1)),
                            np.floor(wave.frequency*data["time"][-1])+1) / wave.frequency
    envelope = (np.max(np.abs(angles), axis=1)**2 +
                np.max(np.abs(data["velocity"]), axis=1)**2 / (2*np.pi)**2)**.5
    late = round(2*len(phase_ticks)/3)
    return {
        "final_angle_deg": float(np.max(abs(np.rad2deg(angles[-1])))),
        "late_stroboscopic_envelope": float(np.interp(phase_ticks[late:], data["time"], envelope).max()),
        "peak_displacement_m": float(np.max(abs(data["support"][:, 0]))),
        "peak_speed_m_s": float(np.max(abs(data["support"][:, 1]))),
        "peak_acceleration_m_s2": float(np.max(abs(data["support"][:, 2]))),
        "peak_support_power_w": float(np.max(abs(data["power"][:, 0]))),
        "absolute_support_work_j": float(data["absolute_work"][0]),
        "absolute_joint_work_j": float(sum(data["absolute_work"][1:])),
        "peak_joint_torque_nm": float(np.max(abs(data["torque"]))),
        "energy_residual_j": float(max(abs(data["balance_residual"]))),
    }


def read_waveforms():
    data = json.loads((ROOT / "results.json").read_text())
    return {name: Wave(**value) for name, value in data["waveforms"].items()}


def run_grid():
    chains = [Chain(n) for n in (1, 2, 3)]
    sinusoid = optimize(chains, False)
    optimized = optimize(chains, True)
    waves = {"sinusoidal": sinusoid, "optimized": optimized,
             "unstable": Wave(optimized.frequency, .50*optimized.amplitude)}
    data = {"waveforms": {key: vars(wave) for key, wave in waves.items()}, "results": {},
            "monodromy_error": 0.0, "mass_sensitivity": {}}
    runs = {}
    for label, wave in waves.items():
        for chain in chains:
            key = f"{label}-{chain.n}"
            rates = chain.modal_rates
            record = {"modal_rates": rates.tolist(),
                      "exact_growth_per_s": growth(rates, chain.damping, wave, 512).tolist(),
                      "averaged_growth_per_s": averaged_growth(rates, chain.damping, wave).tolist()}
            scenarios = ("unstable",) if label == "unstable" else ("stable", "assisted", "launch")
            matrices = floquet(rates, chain.damping, wave, 512)
            data["monodromy_error"] = max(data["monodromy_error"], max(
                np.max(abs(m - independent_monodromy(rate, chain.damping, wave)))
                for m, rate in zip(matrices, rates)))
            for name in scenarios:
                setup = SCENARIOS[name]
                trajectory = simulate(chain, wave, setup, sample_step=.005)
                record[name] = summary(trajectory, wave, setup)
                runs[f"{key}-{name}"] = display_run(trajectory)
            data["results"][key] = record
    # Vary spacing and all support-force contributions from the point masses.
    for length_scale in (.90, .95, 1.0, 1.05, 1.10):
        chain = Chain(3, length_scale=length_scale, mass_scale=1.1)
        data["mass_sensitivity"][str(length_scale)] = float(
            max(growth(chain.modal_rates, chain.damping, optimized, 512)))
    rates = np.concatenate([m.modal_rates for m in chains])
    for key in ("optimized", "sinusoidal"):
        wave = waves[key]
        data["results"][key+"-asymptotics"] = [
            {"hz": hz, "exact_growth": growth(rates, .65, drive, 512).tolist(),
             "averaged_growth": averaged_growth(rates, .65, drive).tolist()}
            for hz in (wave.frequency, 12, 20, 40, 80)
            for drive in (Wave(hz, wave.amplitude*wave.frequency/hz,
                               wave.harmonic*wave.frequency/hz),)]
    return data, runs, phase_map(rates, .65, optimized.harmonic/optimized.amplitude)
