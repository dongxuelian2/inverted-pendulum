"""Constraint-aware cart feedback and two independently integrated fluid plants."""

from dataclasses import dataclass
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are

from dispersive import DispersiveTank
from finite_volume import FiniteVolumeTank
from model import FORCE_LIMIT, POWER_LIMIT, G, ModalTank


@dataclass(frozen=True)
class Reference:
    state: np.ndarray
    force: np.ndarray
    duration: float


def gains(plant, reference, step):
    n = plant.n
    weights = np.r_[7., 45., np.full(n-2, 380.), 2.5, 3., np.full(n-2, 8.)]
    q, r = step*np.diag(weights), np.array([[.045*step]])

    def discrete(state, force):
        a, b = map(np.asarray, plant.jac(state, force))
        augmented = np.zeros((2*n+1, 2*n+1))
        augmented[:2*n, :2*n], augmented[:2*n, -1:] = a, b
        transition = expm(step*augmented)
        return transition[:-1, :-1], transition[:-1, -1:]

    a, b = discrete(plant.goal, 0.)
    p = solve_discrete_are(a, b, q, r)
    terminal = np.linalg.solve(r+b.T@p@b, b.T@p@a).ravel()
    gains = []
    for i in reversed(range(len(reference.force)-1)):
        point = (reference.state[:, i]+reference.state[:, i+1])/2
        a, b = discrete(point, (reference.force[i]+reference.force[i+1])/2)
        k = np.linalg.solve(r+b.T@p@b, b.T@p@a)
        p = q+a.T@p@(a-b@k)
        p = (p+p.T)/2
        gains.append(k.ravel())
    return np.array(gains[::-1]), terminal


def limit_force(value, speed):
    max_value = min(FORCE_LIMIT, POWER_LIMIT/max(abs(speed), 1e-6))
    return float(np.clip(value, -max_value, max_value))


def modal_chart(state, actual, controlled):
    if actual.n < controlled.n:
        raise ValueError("The validation model needs at least as many modes as the controller.")
    return np.r_[state[:controlled.n], state[actual.n:actual.n+controlled.n]]


def simulate(controller, reference, model="modal", resolution=3, impulse=0.,
             tolerance=1e-9, after=2.7):
    hw = controller.hw
    finite_volume = model == "euler"
    if finite_volume:
        actual = FiniteVolumeTank(hw, resolution)
    elif model == "dispersive":
        actual = DispersiveTank(hw, resolution)
    else:
        actual = ModalTank(hw, resolution, vertical_kinetic=controller.vertical_kinetic)
    step = reference.duration/(len(reference.force)-1)
    track, terminal = gains(controller, reference, step)
    if finite_volume:
        state = actual.start.copy()
        speed_index = 2
        integrate_step = actual.dx/actual.alpha*.84
        initial_energy = actual.energy(state)
        momentum0 = actual.momentum(state)
    else:
        state = actual.start.copy()
        speed_index = actual.n
        components = actual.outputs(state, 0.)
        initial_energy = float(components[0])+float(components[1])
        momentum0 = 0.
    length = len(state)
    cumulative = np.zeros(4)
    time, states, action = [0.], [state.copy()], [0.]
    stop = None
    impulse_energy = 0.
    impulse_entered = 0.
    n_p = actual.n if not finite_volume else None
    n_take = 4

    def summarize(s, u):
        if finite_volume:
            h = s[4:4+resolution]
            surface = np.r_[h[0], h, h[-1]]
            loc = np.r_[actual.edges[0], actual.centers, actual.edges[-1]]
            center = np.array([h@actual.centers/sum(h), h@h/(2*sum(h))])
            _, diag = actual.rhs(s, u, True)
            return loc, surface, center, diag[0], diag[1], diag[2], diag[3]
        loc, surface = actual.surface(s[:n_p])
        if model == "dispersive":
            _, outputs, load = actual.properties(s, u)
            return (loc, surface, actual.center(s[:n_p]), outputs[3],
                    load["base_pressure_Pa"], load["wall_x_N"], load["tank_z_N"])
        outputs = actual.outputs(s, u)
        ge = float(outputs[3])
        wall = hw.density*ge*(surface[-1]**2-surface[0]**2)*hw.breadth/2
        return (loc, surface, actual.center(s[:n_p]), ge,
                hw.density*ge*max(surface[0], surface[-1]), wall, hw.fluid_mass*ge)

    surfaces = [summarize(state, 0.)]
    for i in range(len(track)+int(np.ceil(after/step))):
        if i == len(track)//2 and impulse:
            if finite_volume:
                before = actual.energy(state)
                state = actual.kick(state, impulse)
                impulse_energy = actual.energy(state)-before
            else:
                output = actual.outputs(state, 0.)
                impulse_energy = -float(output[0])
                state[n_p:] += np.linalg.solve(np.asarray(output[-1]), np.eye(n_p)[0]*impulse)
                impulse_energy += float(actual.outputs(state, 0.)[0])
            impulse_entered = impulse

        if finite_volume:
            estimate = actual.chart(state, controller) if controller.modes else state[:4]
        else:
            estimate = modal_chart(state, actual, controller)
        if i < len(track):
            target, base = reference.state[:, i], reference.force[i]
            slope = (reference.force[i+1]-base)/step
            correction = -track[i]@(estimate-target)
        else:
            base, slope = 0., 0.
            correction = -terminal@(estimate-controller.goal)

        def extended(t, y):
            s = y[:length]
            speed = s[speed_index]
            u = limit_force(base+slope*t+correction, speed)
            if finite_volume:
                d, diag = actual.rhs(s, u, True)
                loss = diag[4]
            elif model == "dispersive":
                acc, results, _ = actual.properties(s, u)
                d, loss = np.r_[s[n_p:], acc], results[2]
            else:
                d = actual.rhs(s, u)
                loss = float(actual.outputs(s, u)[2])
            return np.r_[d, abs(u*speed), u*speed, loss, u-hw.cart_drag*speed]

        if finite_volume:
            pieces = 4*int(np.ceil(step/integrate_step/4))
            dt = step/pieces
            z = np.r_[state, cumulative]
            for k in range(pieces):
                tt = k*dt
                one = z + dt*extended(tt, z)
                two = .75*z+.25*(one + dt*extended(tt+dt, one))
                z = z/3+2*(two+dt*extended(tt+dt/2, two))/3
                if (k+1) % (pieces//4) == 0:
                    s, clock = z[:length].copy(), (k+1)*dt
                    u = limit_force(base+slope*clock+correction, s[speed_index])
                    sample = summarize(s, u)
                    if (np.min(sample[1]) <= 0. or np.max(sample[1]) >= hw.height
                            or sample[3] <= 0.):
                        stop = "The hydrostatic free-surface model left its non-spilling envelope."
                        break
                    time.append(i*step+clock)
                    states.append(s)
                    action.append(u)
                    surfaces.append(sample)
            if stop:
                break
            state, cumulative = z[:length], z[length:]
        else:
            sol = solve_ivp(extended, (0., step), np.r_[state, cumulative],
                            t_eval=np.linspace(step/n_take, step, n_take), method="DOP853",
                            rtol=tolerance, atol=.03*tolerance)
            if not sol.success:
                stop = "The modal free-surface model left its integration domain."
                break
            for clock, z in zip(sol.t, sol.y.T):
                s = z[:length]
                u = limit_force(base+slope*clock+correction, s[speed_index])
                sample = summarize(s, u)
                if (np.min(sample[1]) <= 0. or np.max(sample[1]) >= hw.height
                        or sample[3] <= 0.):
                    stop = "The modal free-surface model left its non-spilling envelope."
                    break
                time.append(i*step+clock)
                states.append(s.copy())
                action.append(u)
                surfaces.append(sample)
            if stop:
                break
            state, cumulative = sol.y[:length, -1], sol.y[length:, -1]

    t, x, u = np.array(time), np.array(states), np.array(action)
    if finite_volume:
        energy_delta = actual.energy(state)-initial_energy
        momentum_delta = actual.momentum(state)-momentum0
        volume = np.sum(x[:,4:4+resolution], axis=1)*actual.dx*hw.breadth
        volume_defect = np.max(abs(volume-volume[0]))
    else:
        out = actual.outputs(state, 0.)
        energy_delta = float(out[0])+float(out[1])-initial_energy
        momentum_delta = (np.asarray(out[-1])@state[n_p:])[0]
        volume_defect = 0.
    xsurface, hsurface, center, ge, pressure, force_x, force_z = zip(*surfaces)
    final = x[t >= t[-1]-.4]
    force_x, force_z = np.asarray(force_x), np.asarray(force_z)
    swing_vel = x[:,speed_index+1]
    tip_speed_x = x[:,speed_index]+hw.length*np.cos(x[:,1])*swing_vel
    internal_energy = []
    for j,s in enumerate(x):
        locations, depths = xsurface[j], hsurface[j]
        potential = .5*hw.density*hw.breadth*G*np.trapezoid((depths-hw.depth)**2,locations)
        if finite_volume:
            h = s[4:4+resolution]
            velocity = s[4+resolution:]/h
            kinetic = .5*actual.rho_b*actual.dx*np.sum(h*velocity**2)
        else:
            sine, derivative = actual.basis(np.linspace(0.,1.,len(locations)))
            velocity = sine@s[n_p+2:]
            height_rate = -depths**2/hw.depth*(derivative@s[n_p+2:])
            kinetic = .5*hw.fluid_mass*np.trapezoid(velocity**2+height_rate**2/3,
                                                     dx=1/(len(locations)-1))
        internal_energy.append(potential+kinetic)
    wall_work = force_x*tip_speed_x
    metrics = {
        "complete": stop is None, "stop_reason": stop,
        "peak_force_N": float(max(abs(u))), "peak_power_W": float(max(abs(u*x[:, speed_index]))),
        "peak_cart_m": float(max(abs(x[:, 0]))),
        "min_effective_g_m_s2": float(min(ge)),
        "peak_water_height_m": float(max(map(max, hsurface))),
        "min_water_height_m": float(min(map(min, hsurface))),
        "peak_wall_base_pressure_Pa": float(max(pressure)),
        "peak_horizontal_tank_load_N": float(max(abs(np.array(force_x)))),
        "peak_vertical_tank_load_N": float(max(force_z)),
        "peak_horizontal_fluid_com_m": float(np.max(abs(np.asarray(center)[:, 0]))),
        "peak_tank_reaction_N": float(np.max(np.hypot(force_x, force_z))),
        "peak_internal_fluid_energy_J": float(max(internal_energy)),
        "positive_horizontal_fluid_to_support_work_J": float(
            np.trapezoid(np.maximum(wall_work,0.),t)),
        "negative_horizontal_fluid_to_support_work_J": float(
            np.trapezoid(np.minimum(wall_work,0.),t)),
        "work_J": float(cumulative[0]), "physical_dissipation_J": float(cumulative[2]),
        "energy_defect_J": float(energy_delta-cumulative[1]+cumulative[2]-impulse_energy),
        "momentum_defect_Ns": float(momentum_delta-cumulative[3]-impulse_entered),
        "volume_defect_m3": float(volume_defect),
        "end_angle_rad": float(max(abs(final[:, 1]))),
        "end_angular_speed_rad_s": float(max(abs(final[:, speed_index+1]))),
        "end_wave_range_m": float(np.ptp(hsurface[-1])),
    }
    metrics["passed"] = bool(not stop and metrics["end_angle_rad"] < .035
                             and metrics["peak_cart_m"] < 2.03
                             and metrics["peak_wall_base_pressure_Pa"] < 3450.
                             and metrics["peak_tank_reaction_N"] < 14.
                             and metrics["end_angular_speed_rad_s"] < .07)
    return (t,x,u,xsurface,hsurface,np.array(center),force_x,np.array(internal_energy),metrics)
