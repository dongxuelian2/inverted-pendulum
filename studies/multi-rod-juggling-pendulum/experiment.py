"""Repeated throws, measured-state catch replanning and measurable hard failures."""
import numpy as np
from scipy.integrate import quad, solve_ivp
from scipy.optimize import brentq

from control import blend, shot, stance
from model import (G, HEAD_MASS, HEAD_INERTIA, INERTIA, LENGTH, MASS, catch,
                   direction, empty_head_load, flight, grasp_load, segment_clearance)

SCENARIOS = {"Three-rod staggered rotation": (3, .72, 1.58, .29, True),
             "Two rods · parallel events": (2, .73, 1.58, .0, True),
             "Disturbed · replanned catch": (3, .72, 1.58, .29, True),
             "Disturbed · fixed catch": (3, .72, 1.58, .29, False)}
SPEED_MISMATCH = .065
CONTROL_DELAY = .065


def simulate(scenario, dt=.014, disturbance=0., duration=6.8, independent=False,
             settings=None):
    count, flight_time, cycle, offset, replan = settings or SCENARIOS[scenario]
    phases, events, disturbances = [], [], []
    floor_times = []
    head_breakpoints = []
    lanes = (np.arange(count)-(count-1)/2)*.40
    for i, y in enumerate(lanes):
        # Each arm constrains a chosen vertical plane while gripping;
        # the rod is free in Cartesian space after detachment.
        azimuth = (i-(count-1)/2)*.19
        axis = np.array([np.sin(azimuth), np.cos(azimuth), 0.])
        launch_time = .81+i*offset
        rest = np.array([0., y, .81, 0.])
        last_q, last_v, previous_time = rest, np.zeros(4), -.10
        arm = []
        turn, base_angle = 0, 0.
        while previous_time < duration:
            q0, q1, v0 = shot(y, turn, flight_time)
            q0[3] += base_angle
            q1[3] += base_angle
            for part in stance(previous_time, launch_time, last_q, last_v,
                               q0, v0, last_q[3]):
                arm.append(("hold", part.x[0], part.x[-1], axis, part))
            end = launch_time+flight_time
            kick_time = .48*flight_time
            kick = np.zeros(3)
            if i == 1 and turn == 1 and ("Disturbed" in scenario or disturbance):
                kick = np.array([.43, .11, .06])*(1.+disturbance)
            def ballistic(local, q0=q0, v0=v0, axis=axis, kick_time=kick_time, kick=kick):
                p, v, n, _ = flight(q0[:3], v0[:3], direction(axis, q0[3]), axis*v0[3], local)
                if independent:
                    def rhs(_, s):
                        return np.r_[s[3:6], G, np.cross(axis*v0[3], s[6:])]
                    result = solve_ivp(rhs, (0., local), np.r_[q0[:3], v0[:3],
                                                              direction(axis, q0[3])],
                                       rtol=2e-9, atol=1e-11).y[:, -1]
                    p, v, n = result[:3], result[3:6], result[6:]
                if local >= kick_time:
                    p += kick*(local-kick_time)
                    v += kick
                return np.r_[p, q0[3]+local*v0[3]], np.r_[v, v0[3]], n
            arm.append(("flight", launch_time, end, axis, ballistic))
            actual, v, n = ballistic(flight_time)
            start_direction = direction(axis, q0[3])
            end_direction = direction(axis, q1[3])
            now = np.r_[q0[:3]-LENGTH/2*start_direction, q0[3]]
            speed = np.r_[v0[:3]-LENGTH/2*v0[3]*np.cross(axis, start_direction), v0[3]]
            target = np.r_[q1[:3]-LENGTH/2*end_direction, q1[3]]
            target_rate = np.r_[v0[:3]+flight_time*G-LENGTH/2*v0[3]*np.cross(axis, end_direction)
                                +[SPEED_MISMATCH, 0., 0.], v0[3]]
            planned = blend(launch_time, end, now, speed, target, target_rate)
            update = launch_time+kick_time+CONTROL_DELAY
            updated = planned
            if replan and np.any(kick) and update < end:
                # Infer the disturbance from the delayed observations. Match
                # motor pose, velocity and acceleration at the replanning time.
                observed, measured_v, _ = ballistic(update-launch_time)
                nominal_v = v0[:3]+(update-launch_time)*G
                target[:3] = observed[:3]+measured_v[:3]*(end-update)+.5*G*(end-update)**2-LENGTH/2*end_direction
                target_rate[:3] += measured_v[:3]-nominal_v
                updated = blend(update, end, planned(update), planned(update, nu=1),
                                target, target_rate, a0=planned(update, nu=2))
                head_breakpoints.append(update)

            def air_head(t, nu=0, update=update, planned=planned, updated=updated):
                return (planned if t < update else updated)(t, nu=nu)
            arm[-1] += (air_head,)
            if launch_time <= duration:
                events.append({"rod": i, "time": launch_time, "type": "release"})
                if np.any(kick):
                    disturbances.append({"rod": i, "time": launch_time+kick_time,
                                         "delta_velocity_mps": kick.tolist()})
            result = catch(actual[:3], v[:3], n, v[3], target[:3], target_rate[:3],
                           end_direction, target_rate[-1], axis)
            if result is None:
                if end <= duration:
                    events.append({"rod": i, "time": end, "type": "missed grasp"})
                def lower_end(local):
                    p, _, direction_at_time = ballistic(local)
                    return p[2]-LENGTH/2*abs(direction_at_time[2])-.012
                floor = launch_time+brentq(lower_end, flight_time, flight_time+1.1)
                floor_times.append(floor)
                brake_time = .29
                braking = blend(end, end+brake_time, target, target_rate,
                                target+.5*brake_time*target_rate, np.zeros(4))
                head_breakpoints.extend((end, braking.x[-1]))
                def missed_head(t, nu=0, end=end, braking=braking, air_head=air_head):
                    return (air_head(t, nu) if t <= end else
                            braking(min(t, braking.x[-1]), nu=nu))
                arm[-1] = ("miss", launch_time, floor, axis, ballistic, missed_head)
                break
            pv, av, impulse, heat, residual = result
            if end <= duration:
                events.append({"rod": i, "time": end, "type": "capture",
                               "impulse_ns": float(np.linalg.norm(impulse[:3])),
                               "heat_j": float(heat), "velocity_defect": residual})
            last_q, last_v = actual, np.r_[pv, av]
            previous_time, launch_time = end, launch_time+cycle
            base_angle = q1[3]
            turn += 1
        phases.append(arm)

    frames = []
    demands = []
    peak_force = peak_torque = min_clearance = 0.
    min_clearance = np.inf
    max_workspace = min_height = 0.
    min_height = np.inf
    end = min(duration, *floor_times) if floor_times else duration
    events = [e for e in events if e["time"] <= end]
    times = np.unique(np.r_[np.linspace(0., end, round(end/dt)+1),
                            [e["time"] for e in events if 0 <= e["time"] <= end]])
    last_work = np.zeros(len(times))
    total_energy = []
    for k, t in enumerate(times):
        rendered, rods, powers, energy, hand_energy = [], [], [], 0., 0.
        for i, arm in enumerate(phases):
            mode, a, b, axis, policy, *other = next(p for p in arm if p[0] == "miss" and t >= p[1]
                                                  or p[1]-1e-12 <= t <= p[2]+1e-12)
            if mode == "hold":
                q, v = policy(t), policy(t, nu=1)
                n = direction(axis, q[3])
                head, force, torque, power = grasp_load(axis, q, v, policy(t, nu=2))
                head_rate = v[:3]-LENGTH/2*v[3]*np.cross(axis, n)
                wrist_rate = v[3]
            else:
                q, v, n = policy(t-a)
                # The unloaded gripper travels continuously to the predicted catch.
                h = other[0]
                head, force, torque, power, head_twist = empty_head_load(h, t)
                head_rate, wrist_rate = head_twist[:3], head_twist[3]
            peak_force = max(peak_force, float(np.linalg.norm(force)))
            peak_torque = max(peak_torque, float(abs(torque)))
            max_workspace = max(max_workspace, float(np.linalg.norm(head[:2]-[0., lanes[i]])))
            min_height = min(min_height, head[2])
            powers.extend(power)
            energy += .5*(MASS*(v[:3]@v[:3])+INERTIA*v[3]**2) - MASS*G@q[:3]
            hand_energy += (.5*(HEAD_MASS*(head_rate@head_rate)+HEAD_INERTIA*wrist_rate**2)
                            - HEAD_MASS*G@head)
            rods.append((q[:3], n))
            rendered.extend([q[:3]-LENGTH/2*n, q[:3]+LENGTH/2*n, head,
                             np.array([-.53, head[1], .09])])
        for i, rod in enumerate(rods):
            for other in rods[i+1:]:
                min_clearance = min(min_clearance, segment_clearance(*rod, *other)-.024)
        demands.append(float(np.abs(powers).sum()))
        total_energy.append(float(energy+hand_energy))
        if k:
            last_work[k] = last_work[k-1]+(demands[-1]+demands[-2])*(t-times[k-1])/2
        if k % max(1, len(times)//175) == 0 or k == len(times)-1:
            frames.append([t, np.array(rendered).tolist(),
                           [energy, demands[-1], last_work[k],
                            sum(e["time"] <= t and e["type"] == "capture" for e in events)]])
    events.sort(key=lambda e: e["time"])
    external = 0.
    for kick in disturbances:
        if kick["time"] <= end:
            shot_mode = next(m for m in phases[kick["rod"]]
                             if m[0] in ("flight", "miss") and m[1] <= kick["time"] <= m[2])
            before = shot_mode[4](kick["time"]-shot_mode[1]-1e-9)[1][:3]
            delta = np.asarray(kick["delta_velocity_mps"])
            external += MASS*delta@(before+delta/2)
    heat = sum(e.get("heat_j", 0.) for e in events)
    net_work = 0.
    for arm in phases:
        for kind, start, finish, axis, reference, *other in arm:
            a, b = max(0., start), min(end, finish)
            if b <= a:
                continue
            if kind == "hold":
                def power(t):
                    return grasp_load(axis, reference(t), reference(t, nu=1), reference(t, nu=2))[3].sum()
            else:
                def power(t):
                    return empty_head_load(other[0], t)[3].sum()
            knots = sorted({v for v in head_breakpoints if a < v < b})
            net_work += quad(power, a, b, points=knots, epsabs=1e-8)[0]
    return {"metrics": {
        "captures": sum(e["type"] == "capture" for e in events),
        "misses": sum(e["type"] == "missed grasp" for e in events), "events": events,
        "disturbances": disturbances, "minimum_surface_gap_m": float(min_clearance),
        "absolute_work_j": float(last_work[-1]), "peak_bus_w": max(demands),
        "capture_heat_j": heat,
        "energy_defect_j": float(total_energy[-1]-total_energy[0]-net_work+heat-external),
        "peak_force_n": peak_force, "peak_torque_nm": peak_torque,
        "peak_horizontal_workspace_m": max_workspace, "minimum_gripper_height_m": float(min_height),
        "terminated_at_floor": bool(floor_times and end < duration),
        "admissible": bool(not floor_times and peak_force < 75. and peak_torque < 8.5 and max(demands) < 240.
                           and min_clearance > 0. and max_workspace < .65 and min_height > .05)},
        "frames": frames, "rod_count": 2*count}


def schedule_search():
    trials = []
    for interval in (.67, .72, .77):
        for phase in (.18, .25, .29, .33):
            result = simulate("Three-rod staggered rotation", duration=4.8, dt=.027,
                              settings=(3, interval, 1.58, phase, True))["metrics"]
            trials.append({"flight_s": interval, "phase_s": phase, "captures": result["captures"],
                           "absolute_work_j": result["absolute_work_j"],
                           "peak_bus_w": result["peak_bus_w"], "admissible": result["admissible"]})
    return sorted(trials, key=lambda row: (not row["admissible"], row["peak_bus_w"]))
