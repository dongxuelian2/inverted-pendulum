"""Curved-terrain motion, internal drive, slip stress and contact cross-check."""
import numpy as np
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

from control import Pilot, nominal, state_to_pose
from model import RADIUS, Terrain, quaternion_rate, solve

SCENARIOS = {"Curved terrain · feed-forward": (True, True, False, .22, "curve"),
             "Same terrain · flat controller": (True, False, False, .22, "curve"),
             "Curved corridor · staged rise": (True, True, False, .40, "narrow"),
             "Low-friction patch": (True, True, True, .22, "curve"),
             "Low-friction · planned detour": (True, True, True, .22, .34),
             "Flat ground · reference": (False, False, False, .22, "curve")}


def simulate(scenario, dt=.026, disturbance=0., duration=9., *, contact_model=None,
             travel_time=6.5, path_override=None):
    curved, aware, slippery, initial_lean, path = SCENARIOS[scenario]
    if path_override is not None:
        path = path_override
    if contact_model is None:
        contact_model = "compliant" if slippery else "schur"
    terrain, pilot = Terrain(curved, slippery), Pilot(aware, travel_time, path)
    coordinate, speed = state_to_pose(np.r_[0., 0., initial_lean, -.04, np.zeros(4)])
    state = np.r_[coordinate, speed, 0., 0., 0., 0.]
    start_energy = solve(state[:10], state[10:18], np.zeros(3), terrain)[1]
    impulse_work = 0.

    def evaluate(t, s):
        motor = pilot.inputs(t, s[:10], s[10:18], terrain)
        return motor, solve(s[:10], s[10:18], motor, terrain, contact_model)

    def rhs(t, s):
        motor, data = evaluate(t, s)
        v = s[10:18]
        a, _, loss, slip, force, _, _, mapping, *_ = data
        mechanical = motor*(mapping.T@v)
        return np.r_[v[:2], quaternion_rate(s[2:6], v[2:5]), quaternion_rate(s[6:10], v[5:]),
                     a, mechanical.sum(), np.abs(mechanical).sum(), loss, force@slip]
    def normal_guard(t, s):
        return evaluate(t, s)[1][5]

    normal_guard.terminal = True
    normal_guard.direction = -1

    def attitude_guard(_, s):
        return Rotation.from_quat(s[6:10]).as_matrix()[2, 2]-np.cos(1.12)

    attitude_guard.terminal = True
    attitude_guard.direction = -1
    kick = 3.82
    segments = []
    interval = [(0., min(kick, duration))]
    if duration > kick:
        interval.append((kick, duration))
    for a, b in interval:
        if a:
            # An external body impulse is projected onto the tangential contact
            # manifold, with the sphere reaction included in the impulse solve.
            from model import mechanical
            m, _, _, c, *_ = mechanical(state[:10], state[10:18], terrain)
            impulse = np.r_[.16, -.32, 0., 0., 0., .046, 0., 0.]*(1.+disturbance)
            unconstrained = np.linalg.solve(m, impulse)
            mobility = np.linalg.solve(m, c.T)
            delta = unconstrained-mobility@np.linalg.solve(c@mobility, c@unconstrained)
            impulse_work += .5*delta@m@(2*state[10:18]+delta)
            state[10:18] += delta
        sol = solve_ivp(rhs, (a, b), state, method="Radau" if contact_model == "compliant" else "DOP853",
                        rtol=2e-7 if slippery else 3e-8, atol=6e-9 if slippery else 1e-10,
                        max_step=dt, dense_output=True, events=(normal_guard, attitude_guard))
        if not sol.success:
            raise RuntimeError(sol.message)
        segments.append(sol)
        state = sol.y[:, -1].copy()
        if sol.status == 1:
            break
    frames, tracking, slip_speed, normal_forces, tractions, lean, peak_motor = [], [], [], [], [], [], []
    cross_track = []
    offsets = np.linspace(-.92, 2.32, 9)
    ix, iy = np.meshgrid(offsets, np.linspace(-1., 1.36, 7))
    grid = np.c_[ix.ravel(), iy.ravel()]
    lines = np.array([(i, i+1) for i in range(len(grid)-1) if (i+1)%len(offsets)]
                     + [(i, i+len(offsets)) for i in range(len(grid)-len(offsets))])
    mesh = np.c_[grid, terrain.elevation(grid)][lines].reshape(-1, 3)
    for t in np.linspace(0., segments[-1].t[-1], 181):
        s = next(part.sol(t) for part in segments if t <= part.t[-1]+1e-10)
        motor, data = evaluate(t, s)
        _, energy, _, slip, reaction, normal, mu, _, center, arm, basis = data
        rot = Rotation.from_quat(s[2:6]).as_matrix()
        surface = terrain.geometry(s[:2])[2]
        ground = center-RADIUS*surface
        force = basis@reaction
        points = np.r_[[center, center+arm, ground, ground+.065*force],
                        (center+RADIUS*rot).T, mesh]
        error = np.linalg.norm(s[:2]-pilot.reference(t, terrain)[0])
        tracking.append(error)
        centerline = .17*np.sin(np.arccos(np.clip(1-2*s[0]/1.43, -1., 1.)))
        cross_track.append(abs(s[1]-centerline))
        slip_speed.append(float(np.linalg.norm(slip)))
        normal_forces.append(normal)
        tractions.append(float(np.linalg.norm(reaction)/max(mu*normal, 1e-6)))
        lean.append(float(np.arccos(np.clip(arm[2]/np.linalg.norm(arm), -1., 1.))))
        peak_motor.append(float(np.max(np.abs(motor))))
        frames.append([t, points.tolist(), [energy, tracking[-1], s[-3], lean[-1]]])
    errors = np.array(tracking)
    return {"metrics": {"rms_tracking_m": float(np.sqrt(np.mean(errors**2))),
                        "final_tracking_m": float(errors[-1]), "final_lean_rad": lean[-1],
                        "peak_lean_rad": max(lean), "peak_contact_slip_mps": max(slip_speed),
                        "min_normal_load_n": min(normal_forces), "maximum_friction_utilization": max(tractions),
                        "peak_motor_nm": max(peak_motor), "absolute_work_j": float(state[-3]),
                        "peak_path_error_m": float(errors.max()),
                        "narrow_corridor_edge_clearance_m":
                        (.46-RADIUS-max(cross_track) if path == "narrow" else None),
                        "contact_lost": bool(len(segments[-1].t_events[0])),
                        "attitude_guard_triggered": bool(len(segments[-1].t_events[1])),
                        "energy_defect_j": float(frames[-1][2][0]-start_energy
                                                 -state[-4]+state[-2]-state[-1]-impulse_work)},
            "frames": frames, "rod_count": 2, "sphere": True, "surface_segments": len(lines)}


def speed_search():
    result = []
    for time in (5.65, 6.5, 7.3):
        for bend in (.62, .71):
            report = simulate("Curved terrain · feed-forward", travel_time=time,
                              duration=time+2.5, path_override=bend, dt=.048)["metrics"]
            result.append({"travel_time_s": time, "lateral_path_amplitude_m": bend,
                           "worst_error_m": report["peak_path_error_m"],
                           "work_j": report["absolute_work_j"], "contact_lost": report["contact_lost"],
                           "friction_use": report["maximum_friction_utilization"],
                           "objective": report["absolute_work_j"]+1.15*time
                                        +35.*report["rms_tracking_m"]})
    return sorted(result, key=lambda row: (row["contact_lost"] or row["friction_use"] > .95,
                                          row["objective"]))
