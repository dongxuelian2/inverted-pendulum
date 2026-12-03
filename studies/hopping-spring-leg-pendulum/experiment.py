"""Terrain event simulation, apex return maps and bounded-power recovery."""
import numpy as np
from scipy.integrate import solve_ivp

from control import foot_offset, rebound, wheel
from model import (BODY_HIP, FLYWHEEL, G, LENGTH, MASS, MASS_MATRIX, MU, axial_drive,
                   elastic_energy, elastic_force, energy, forces, geometry, impact)

SCENARIOS = {"Periodic hopping": (0., False, 308., 4.2, True),
             "Forward · tiered platforms": (.62, True, 308., 4.2, True),
             "Forward · open-loop rebound": (.62, True, 308., 4.2, False),
             "Stiffer leg comparison": (.48, True, 404., 5.5, True)}
PLATFORMS = [(-2., 0.), (.68, .11), (1.40, .24), (2.09, .10),
             (2.81, .32), (3.70, .12), (6.30, 0.)]


def ground(x, tiered):
    return next((z for a, z in reversed(PLATFORMS) if a <= x), 0.) if tiered else 0.


def landing_platform(s, speed, tiered):
    if not tiered:
        return -np.inf, np.inf, 0.
    hip = s[0]-BODY_HIP*np.sin(s[2])
    height = s[1]-BODY_HIP*np.cos(s[2])
    desired = foot_offset(s, speed)
    candidates = []
    for (start, level), (end, _) in zip(PLATFORMS, [*PLATFORMS[1:], (np.inf, 0.)]):
        discriminant = s[4]**2+2*G*(height-level-np.sqrt(LENGTH**2-desired**2))
        if discriminant < 0.:
            continue
        time = (s[4]+np.sqrt(discriminant))/G
        if time < 0.:
            continue
        target = hip+time*s[3]+desired
        left, right = start+.035, end-.035
        cost = abs(target-np.clip(target, left, right))
        candidates.append((cost, time, left, right, level))
    if not candidates:
        return -np.inf, np.inf, ground(hip, tiered)
    _, _, left, right, level = min(candidates)
    return left, right, level


def simulate(scenario, dt=.012, disturbance=0., duration=7.5, *, initial=None,
             stop_at_apex=False, method="DOP853", settings=None, hardening=0.):
    goal_speed, tiered, stiffness, damping, feedback = settings or SCENARIOS[scenario]
    state = np.r_[0., .93, .025, goal_speed, -.0001, 0., 0., 0., 0., 0., 0.]
    if initial is not None:
        state[:7] = initial
    initial_energy = energy(state, None, stiffness)
    t, mode, toe = 0., "flight", None
    amplifier = 0.
    external = total_heat = peak_impact = peak_force = max_friction = max_compression = 0.
    min_clearance = np.inf
    apices, contacts, segments = [], [], []
    current_apex = state[1]
    peak_power = 0.
    done, kicked = False, False
    platform = landing_platform(state, goal_speed, tiered)
    momentum_gain = -.04 if tiered else .24

    def toe_offset(s):
        hip = s[0]-BODY_HIP*np.sin(s[2])
        left, right, _ = platform
        position = np.clip(hip+foot_offset(s, goal_speed), left, right)
        return np.clip(position-hip, -.29, .29)

    while t < duration-1e-10 and not done:
        before = state
        def rhs(_, s):
            generalized, drive_power, loss, _, _ = forces(s, toe, stiffness, damping,
                                                           amplifier, hardening)
            torque = wheel(s, momentum_gain)
            generalized[1] -= MASS*G
            generalized[2] -= torque
            rotor_power = torque*(s[6]/FLYWHEEL-s[5])
            return np.r_[s[3:6], np.linalg.solve(MASS_MATRIX, generalized), torque,
                         rotor_power+drive_power, loss, abs(rotor_power)+abs(drive_power),
                         drive_power]

        def touchdown(_, s):
            hip_height = s[1]-BODY_HIP*np.cos(s[2])
            return hip_height-platform[2]-np.sqrt(LENGTH**2-toe_offset(s)**2)

        def liftoff(_, s):
            *_, length, direction, row, speed = geometry(s, toe)
            # Dampers cannot pull on the ground. Leave at zero total compressive force.
            compression = LENGTH-length
            drive = axial_drive(max(0., compression), speed, amplifier)
            return elastic_force(compression, stiffness, hardening)+drive-damping*speed

        def apex(_, s):
            return s[4]

        def clearance(_, s):
            return s[1]-ground(s[0], tiered)-.135

        def friction_margin(_, s):
            if toe is None:
                return 1.
            unit = geometry(s, toe)[3]
            return MU*unit[1]-abs(unit[0])

        active = touchdown if mode == "flight" else apex if mode == "ascent" else liftoff
        for event in (active, clearance, friction_margin):
            event.terminal = True
            event.direction = -1
        end = min(duration, 2.16) if disturbance and not kicked else duration
        sol = solve_ivp(rhs, (t, end), before, events=(active, clearance, friction_margin),
                        method=method, max_step=dt,
                        dense_output=True, rtol=5e-9, atol=2e-11)
        segments.append((sol, mode, toe, amplifier, platform))
        t, state = sol.t[-1], sol.y[:, -1].copy()
        if sol.status != 1:
            if disturbance and not kicked and t < duration:
                old = energy(state, toe, stiffness, hardening)
                state[3:6] += [disturbance*.28, -.12*disturbance, disturbance*.42]
                external += energy(state, toe, stiffness, hardening)-old
                if toe is None:
                    platform = landing_platform(state, goal_speed, tiered)
                kicked = True
            continue
        if len(sol.t_events[1]) or len(sol.t_events[2]):
            name = "body clearance lost" if len(sol.t_events[1]) else "stance cone exceeded"
            contacts.append({"type": name, "time": float(t)})
            break
        if mode == "flight":
            foot = state[0]-BODY_HIP*np.sin(state[2])+toe_offset(state)
            toe = np.array([foot, platform[2]])
            if ground(foot, tiered) != platform[2]:
                toe = None
                contacts.append({"type": "unreachable platform", "time": float(t)})
                break
            state, impulse, heat = impact(state, toe)
            total_heat += heat
            peak_impact = max(peak_impact, impulse)
            contacts.append({"type": "touchdown", "time": float(t), "toe": toe.tolist(),
                             "impulse_ns": impulse})
            mode = "stance"
            target_height = .92+toe[1]
            amplifier = rebound(current_apex, target_height) if feedback else 24.
        elif mode == "stance":
            # Residual spring energy is dissipated in the internal extension stop
            # as the unloaded leg returns to its neutral length.
            total_heat += elastic_energy(max(0., LENGTH-geometry(state, toe)[2]),
                                         stiffness, hardening)
            toe = None
            contacts.append({"type": "liftoff", "time": float(t)})
            mode = "ascent"
            platform = landing_platform(state, goal_speed, tiered)
            if state[4] <= 0.:
                mode = "flight"
        else:
            apices.append(state[:7].copy())
            current_apex = state[1]
            mode = "flight"
            done = stop_at_apex

    frames = []
    for i, (sol, step, foot, throttle, platform) in enumerate(segments):
        times = np.linspace(sol.t[0], sol.t[-1], max(3, round(29*(sol.t[-1]-sol.t[0]))+1))
        for tt in times if i == 0 else times[1:]:
            s = sol.sol(tt)
            p = s[:2]
            angle = s[2]
            axis = np.array([np.sin(angle), np.cos(angle)])
            hip = p-BODY_HIP*axis
            if foot is None:
                offset = toe_offset(s)
                endpoint = hip+np.array([offset, -np.sqrt(LENGTH**2-offset**2)])
            else:
                endpoint = foot
                _, _, length, unit, _, _ = geometry(s, foot)
                _, leg_power, _, force, normal = forces(s, foot, stiffness, damping,
                                                       throttle, hardening)
                peak_force = max(peak_force, force)
                max_compression = max(max_compression, LENGTH-length)
                max_friction = max(max_friction, abs(unit[0]/unit[1]))
                peak_power = max(peak_power, leg_power)
            min_clearance = min(min_clearance, hip[1]-ground(hip[0], tiered))
            leg = np.stack((hip, (3*hip+endpoint)/4, (3*hip+endpoint)/4,
                            (hip+endpoint)/2, (hip+endpoint)/2, (hip+3*endpoint)/4,
                            (hip+3*endpoint)/4, endpoint))
            leg[1:-1] += np.c_[.034*np.array([1, 1, -1, -1, 1, 1]), np.zeros(6)]
            pts = np.vstack((leg, hip, p+.24*axis, [p[0]-.12, p[1]], [p[0]+.12, p[1]]))
            land = np.array((PLATFORMS if tiered else [(-2., 0.)])
                            +[(max(6.5, p[0]+1.15), 0.)])
            floor = np.array([[x, z] for (x, z) in land])
            terrain_segments = np.stack((floor[:-1], np.c_[floor[1:, 0], floor[:-1, 1]]), axis=1)
            pts = np.r_[pts, terrain_segments.reshape(-1, 2)]
            frames.append([float(tt), np.c_[pts[:, 0], np.zeros(len(pts)), pts[:, 1]].tolist(),
                           [energy(s, foot, stiffness, hardening), s[9],
                            max(0., LENGTH-geometry(s, foot)[2]) if foot is not None else 0.,
                            s[2]]])

    return {"metrics": {
        "touchdowns": sum(e["type"] == "touchdown" for e in contacts), "events": contacts,
        "apex_heights_m": [float(s[1]) for s in apices], "peak_contact_force_n": float(peak_force),
        "peak_impact_ns": float(peak_impact), "maximum_leg_compression_m": max_compression,
        "stance_friction_ratio": float(max_friction), "friction_feasible": bool(max_friction < MU),
        "peak_leg_power_w": float(peak_power), "minimum_hip_clearance_m": min_clearance,
        "final_x_m": float(state[0]), "absolute_actuator_work_j": float(state[9]),
        "axial_actuator_work_j": float(state[10]), "impact_and_extension_heat_j": total_heat,
        "energy_defect_j": float(energy(state, toe, stiffness, hardening)-initial_energy-state[7]+state[8]
                                 +total_heat-external),
        "final_pitch_rad": float(state[2]), "peak_terrain_height_m":
        max((event["toe"][1] for event in contacts if "toe" in event), default=0.)},
        "frames": frames, "rod_count": 6, "apices": apices}


def orbit():
    """Apex fixed point and section Jacobian modulo horizontal translation."""
    from scipy.optimize import brentq

    coordinates = [1, 2, 3, 5, 6]
    def advance(point):
        state = np.zeros(7)
        state[coordinates] = point
        state[4] = -1e-7
        case = simulate("Periodic hopping", initial=state,
                        stop_at_apex=True, duration=1.5)
        if not case["apices"]:
            raise ValueError("Apex return did not complete")
        return case["apices"][-1][coordinates]

    def limit(height):
        return advance(np.r_[height, np.zeros(4)])[0]-height

    lo, hi = .74, 1.14
    height = brentq(limit, lo, hi, xtol=2e-9)
    fixed = np.r_[height, np.zeros(4)]
    differences = []
    for epsilon in (2e-4, 1e-4):
        jacobian = np.column_stack([(advance(fixed+delta)-advance(fixed-delta))/(2*epsilon)
                                     for delta in epsilon*np.eye(5)])
        differences.append(float(max(abs(np.linalg.eigvals(jacobian)))))
    poles = np.linalg.eigvals(jacobian)
    return {"fixed_apex_height_m": height, "vertical_floquet_multiplier": jacobian[0, 0],
            "section_eigenvalues_re_im": [[p.real, p.imag] for p in poles],
            "spectral_radius": differences[-1],
            "spectral_radius_refinement_delta": abs(differences[1]-differences[0])}


def spring_sweep():
    rows = []
    for stiffness in (285., 308., 347.):
        for damping in (3.6, 4.2, 5.):
            result = simulate("Forward · tiered platforms", dt=.022,
                              settings=(.62, True, stiffness, damping, True))["metrics"]
            rows.append({"stiffness_n_m": stiffness, "damping_ns_m": damping,
                         "distance_m": result["final_x_m"], "landings": result["touchdowns"],
                         "force_n": result["peak_contact_force_n"],
                         "work_j": result["absolute_actuator_work_j"],
                         "completed": bool(result["peak_terrain_height_m"] >= .32
                                           and result["final_x_m"] >= 3.7
                                           and result["friction_feasible"])})
    return sorted(rows, key=lambda row: (not row["completed"], row["work_j"]/max(.1, row["distance_m"])))
