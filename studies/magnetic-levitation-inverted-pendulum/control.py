"""Geometric tracking with bounded coil current allocation and sampled voltage."""

from dataclasses import dataclass
import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from model import (AMBIENT, BUS_POWER_LIMIT, CoilArray, CURRENT_LIMIT, G, HEAT_CAPACITY,
                   INDUCTANCE, INERTIA, MASS, RESISTANCE, TEMPERATURE_LIMIT,
                   THERMAL_CONDUCTANCE, VOLTAGE_LIMIT, dynamics, initial_state,
                   quat_error, rotation)

WEIGHT = np.r_[np.ones(3), np.full(3, 45.)]
UPRIGHT = np.array([1., 0., 0., 0.])


def allocate(matrix, target, old, regularization=.000105):
    a = np.vstack([WEIGHT[:, None]*matrix, regularization*np.eye(len(old))])
    b = np.r_[WEIGHT*target, regularization*.1*old]
    candidate = np.linalg.lstsq(a, b, rcond=None)[0]
    if np.max(np.abs(candidate)) <= CURRENT_LIMIT:
        return candidate
    return lsq_linear(a, b, bounds=(-CURRENT_LIMIT, CURRENT_LIMIT),
                      method="bvls", tol=1e-10).x


def reference(t, tracking):
    if not tracking or not .65 < t < 2.65:
        return np.zeros(3), np.zeros(3), np.zeros(3), UPRIGHT, np.zeros(3)
    omega = np.pi
    phase = omega*(t-.65)
    a, b, c = .0025, .0038, .0025
    p = np.array([a*(1-np.cos(phase))**2, b*(1-np.cos(phase))*np.sin(phase),
                  c*(1-np.cos(phase))**2])
    pd = omega*np.array([a*(2*np.sin(phase)-np.sin(2*phase)),
                         b*(np.cos(phase)-np.cos(2*phase)),
                         c*(2*np.sin(phase)-np.sin(2*phase))])
    pdd = omega**2*np.array([a*(2*np.cos(phase)-2*np.cos(2*phase)),
                             b*(-np.sin(phase)+2*np.sin(2*phase)),
                             c*(2*np.cos(phase)-2*np.cos(2*phase))])
    yaw = .21*(1-np.cos(phase))**2
    yaw_rate = .21*omega*(2*np.sin(phase)-np.sin(2*phase))
    return p, pd, pdd, np.array([np.cos(yaw/2), 0., 0., np.sin(yaw/2)]), np.array([0., 0., yaw_rate])


@dataclass(frozen=True)
class Scenario:
    tilt_degrees: float = 25.
    tracking: bool = True
    kick: float = .0011
    true_winding: bool = False
    initial_offset: tuple = (.001, -.001, .001)
    duration: float = 3.25


def rollout(scenario=Scenario(), coils=CoilArray(), step=.004, substeps=2):
    nominal = coils.quadrature(18)
    physical = coils.quadrature(28, winding=True) if scenario.true_winding else coils.quadrature(24)
    n = len(nominal.centers)
    xyz = Rotation.from_euler("xyz", [scenario.tilt_degrees, -5., 17.], degrees=True).as_quat()
    state = initial_state(n, np.asarray(scenario.initial_offset), np.roll(xyz, 1))
    t = np.arange(round(scenario.duration/step)+1)*step
    states, wrenches, voltages, goals = [state.copy()], [], [], []
    ledger, initial_energy, kick_work = np.zeros(5), MASS*(-G@state[:3]), 0.
    minimum_clearance = np.inf
    for i, time in enumerate(t):
        position, speed = state[:3], state[3:6]
        quat, angular = state[6:10], state[10:13]
        current, temperature = state[13:13+n], state[13+n:]
        matrix = rotation(quat)
        if i == round(1.55/step) and scenario.kick:
            old_angular = angular.copy()
            kick = scenario.kick*np.array([1., -1.6, .7])
            speed += kick/MASS
            angular += np.linalg.solve(INERTIA, matrix.T@np.cross(matrix[:, 2]*.028, kick))
            kick_work = float(kick@speed-(kick@kick)/(2*MASS)
                              + (angular@INERTIA@angular-old_angular@INERTIA@old_angular)/2)
        p, v, acc, q, w = reference(time, scenario.tracking)
        discrepancy = quat_error(quat, q)*np.sign(quat@q)
        holding_accel = acc + np.clip(280.*(p-position)+33.*(v-speed), -5., 5.)
        body_alpha = -520.*(matrix.T@discrepancy)+23.*(matrix.T@w-angular)
        target = np.r_[MASS*(holding_accel-G),
                       matrix@(INERTIA@body_alpha+np.cross(angular, INERTIA@angular))]
        desired = allocate(nominal.wrench(position, quat), target, current)
        resistance = RESISTANCE*(1+.00393*(temperature-AMBIENT))
        # This exact RL inversion reaches the requested current in two samples
        # without clamping or overwriting the integrated current state.
        fraction = -np.expm1(-2*step*resistance/INDUCTANCE)
        voltage = resistance*(current+(desired-current)/fraction)
        voltage = np.clip(voltage, -VOLTAGE_LIMIT, VOLTAGE_LIMIT)
        # A conservative envelope also covers current increase during the hold.
        envelope = np.maximum(abs(current), np.minimum(CURRENT_LIMIT, abs(voltage)/resistance))
        voltage *= min(1., BUS_POWER_LIMIT/max(abs(voltage)@envelope, 1e-10))
        # Boundary invariant: the target under a held voltage remains inside
        # the rated current interval, including cold-resistance tolerance.
        voltage = np.clip(voltage, -RESISTANCE*CURRENT_LIMIT, RESISTANCE*CURRENT_LIMIT)
        wrench = physical.wrench(position, quat)@current
        wrenches.append(wrench)
        voltages.append(voltage)
        goals.append(p)
        magnets = position+np.array([-.04, 0., .04])[:, None]*matrix[:, 2]
        minimum_clearance = min(minimum_clearance,
                                np.min(np.linalg.norm(magnets[:, None, None]-physical.path, axis=-1)))
        if i+1 == len(t):
            break

        def augmented(z):
            s = z[:len(state)]
            p_now, v_now, q_now, w_now = s[:3], s[3:6], s[6:10], s[10:13]
            amps, temp = s[13:13+n], s[13+n:]
            derivative = dynamics(s, voltage, physical)
            magnetic = MASS*(derivative[3:6]-G)@v_now + w_now@INERTIA@derivative[10:13]
            heat = (RESISTANCE*(1+.00393*(temp-AMBIENT)))@(amps**2)
            electrical = voltage@amps
            return np.r_[derivative, electrical, abs(voltage)@abs(amps),
                         heat, magnetic, THERMAL_CONDUCTANCE*sum(temp-AMBIENT)]

        delta = step/substeps
        z = np.r_[state, ledger]
        for _ in range(substeps):
            k1 = augmented(z)
            k2 = augmented(z+delta*k1/2)
            k3 = augmented(z+delta*k2/2)
            k4 = augmented(z+delta*k3)
            z += delta*(k1+2*k2+2*k3+k4)/6
        state, ledger = z[:len(state)], z[len(state):]
        states.append(state.copy())

    x, u, w, goal = map(np.asarray, (states, voltages, wrenches, goals))
    angle = np.array([np.arccos(np.clip(rotation(q)[2, 2], -1., 1.)) for q in x[:, 6:10]])
    currents = x[:, 13:13+n]
    temp = x[:, 13+n:]
    energy = .5*MASS*np.sum(x[:, 3:6]**2, axis=1) - MASS*(x[:, :3]@G)
    energy += .5*np.einsum("ni,ij,nj->n", x[:, 10:13], INERTIA, x[:, 10:13])
    metrics = {
        "peak_tilt_degrees": float(np.degrees(max(angle))),
        "terminal_tilt_degrees": float(np.degrees(max(angle[t >= t[-1]-.2]))),
        "yaw_capture_error_degrees": float(np.degrees(2*np.arccos(min(1., abs(x[-1, 6]))))),
        "peak_position_error_m": float(np.max(np.linalg.norm(x[:, :3]-goal, axis=1))),
        "terminal_position_error_m": float(np.linalg.norm(x[-1, :3])),
        "peak_current_A": float(np.max(abs(currents))),
        "peak_voltage_V": float(np.max(abs(u))),
        "peak_absolute_bus_power_W": float(np.max(np.sum(abs(u*currents), axis=1))),
        "peak_temperature_C": float(np.max(temp)),
        "minimum_filament_distance_m": float(minimum_clearance),
        "signed_bus_energy_J": float(ledger[0]),
        "absolute_bus_energy_J": float(ledger[1]),
        "copper_loss_J": float(ledger[2]),
        "coil_energy_defect_J": float(ledger[0]-ledger[2]-INDUCTANCE/2*np.sum(currents[-1]**2)),
        "thermal_energy_defect_J": float(ledger[2]-ledger[4]-HEAT_CAPACITY*np.sum(temp[-1]-AMBIENT)),
        "mechanical_energy_defect_J": float(energy[-1]-initial_energy-ledger[3]-kick_work),
        "quaternion_norm_defect": float(np.max(abs(np.linalg.norm(x[:, 6:10], axis=1)-1))),
    }
    metrics["passed"] = bool(metrics["terminal_tilt_degrees"] < 1.
                             and metrics["yaw_capture_error_degrees"] < 2.
                             and metrics["terminal_position_error_m"] < .0015
                             and metrics["peak_temperature_C"] < TEMPERATURE_LIMIT
                             and metrics["minimum_filament_distance_m"] > .012
                             and metrics["peak_current_A"] <= CURRENT_LIMIT
                             and metrics["peak_absolute_bus_power_W"] <= BUS_POWER_LIMIT)
    return t, x, u, w, goal, energy, metrics


def workspace(coils, positions, tilts):
    """Trim feasibility at fixed pose and full field-wrench rank."""
    field = coils.quadrature(24)
    records = []
    for p in positions:
        for tilt in tilts:
            q = np.roll(Rotation.from_euler("x", tilt, degrees=True).as_quat(), 1)
            w = field.wrench(np.asarray(p), q)
            target = -np.r_[MASS*G, np.zeros(3)]
            current = allocate(w, target, np.zeros(w.shape[1]), regularization=0.)
            residual = np.linalg.norm(WEIGHT*(w@current-target))
            singular_values = np.linalg.svd(WEIGHT[:, None]*w, compute_uv=False)
            records.append({"position_m": list(p), "tilt_degrees": tilt,
                            "min_weighted_wrench_singular_value": float(singular_values[-1]),
                            "trim_defect_N": float(residual),
                            "trim_power_W": float(RESISTANCE*current@current),
                            "trim_peak_A": float(np.max(abs(current)))})
    return records
