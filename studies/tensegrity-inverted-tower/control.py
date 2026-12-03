"""Tension allocation and sampled winch control on a constrained structure."""

from dataclasses import dataclass
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from model import rod_clearance


@dataclass(frozen=True)
class Scenario:
    active: bool = True
    deploy: bool = False
    kick: float = 0.
    broken: int = -1
    target_shift: float = 0.
    duration: float = 4.5


def folded(plant, amount=.065):
    q = plant.q0.copy()
    for layer in range(2):
        base = 6*layer
        target = base+3
        height = .55-amount*(1.0+.30*layer)
        translation = np.array([0., 0., -amount*layer])
        q[base:target] += translation
        edge = plant.q0[target:target+3]-plant.q0[base:target]
        l = np.linalg.norm(edge,axis=1)
        span = np.sqrt((l**2-height**2)/(l**2-.55**2))
        edge[:,:2] *= span[:,None]
        edge[:,2] = height
        q[target:target+3] = q[base:target]+edge
    yaw = Rotation.from_euler("z", 22.*amount/.065, degrees=True)
    q[6:] = yaw.apply(q[6:])
    length = plant.member_geometry(q, plant.cables)[0]
    start = plant.start.copy()
    start[:plant.mobile] = q[3:].ravel()
    start[2*plant.mobile:] = length-plant.tension0/plant.hw.stiffness
    return start


def allocate(plant, state, target, failed, command):
    mobile = plant.mobile
    q = plant.coordinates(state)
    v = state[mobile:2*mobile]
    lengths, jc, _, js = plant.Jacobians(q)
    jc, js = jc[:,9:], js[:,9:]
    weighted = js*plant.inverse
    gram = weighted@js.T
    constraint = np.linalg.solve(gram, weighted)
    tangent = np.eye(mobile)-js.T@constraint
    influence = -(plant.inverse[:,None]*tangent)@jc.T
    acc, current, _, _, _ = plant.properties(state, failed)
    correction = 58.*(target-state[:mobile]) - 14.*v
    drive = np.r_[influence, .040*np.eye(len(lengths))]
    rhs = np.r_[correction-acc+influence@current, .040*plant.tension0]
    upper = np.full(len(lengths), 35.)
    upper[list(failed)] = 1e-8
    low = np.zeros(len(lengths))
    # A frictionless axial winch delivers only tensile effort through its cable.
    result = lsq_linear(drive, rhs, bounds=(low,upper), method="bvls", tol=1e-9)
    rate = jc@v
    desired = lengths-(result.x-plant.hw.damping*rate)/plant.hw.stiffness
    rest = state[2*mobile:]
    cmd = np.clip(desired, np.maximum(.03, plant.rest-.25), plant.rest+.29)
    cmd[list(failed)] = rest[list(failed)]
    stationary = np.linalg.norm(jc,axis=1)<1e-12
    cmd[stationary] = rest[stationary]
    return .72*cmd+.28*command


def rollout(plant, scenario=Scenario(), step=.02, method="DOP853", tolerance=3e-9,
            compliant=False):
    mobile = plant.mobile
    state = folded(plant) if scenario.deploy else plant.start.copy()
    initial_energy = plant.energy(state, compliant=compliant)
    power_ledger = np.zeros(3)
    properties = plant.compliant_properties if compliant else plant.properties
    target = plant.start[:mobile].copy()
    command = state[2*mobile:].copy()
    time, states = [0.], [state.copy()]
    _, initial_force, initial_comp, initial_support, initial_error = properties(state)
    forces, compression, supports, error = [[value] for value in [
        initial_force, initial_comp, initial_support, initial_error]]
    powers, references = [np.zeros(len(command))], [target.copy()]
    failed = ()
    energy_jump = 0.
    next_failure = 1.35
    next_kick = 1.35

    def measurements(s, cable_failure, u_rate):
        acc, force, comp, support, err = properties(s,cable_failure,u_rate)
        return np.r_[s[mobile:2*mobile],acc,u_rate], force, comp, support, err

    for i in range(round(scenario.duration/step)):
        t = i*step
        if i == round(next_failure/step) and scenario.broken>=0:
            failed = (scenario.broken,)
            lengths = plant.member_geometry(plant.coordinates(state),plant.cables)[0]
            amount = max(lengths[scenario.broken]-state[2*mobile+scenario.broken], 0.)
            energy_jump -= plant.hw.stiffness*amount**2/2
        if i == round(next_kick/step) and scenario.kick:
            _, _, _, all_rod = plant.Jacobians(plant.coordinates(state))
            rod = all_rod[:,9:]
            injection = np.zeros(mobile)
            injection[-9::3] = scenario.kick/3
            free = plant.inverse*injection
            change = free - (rod*plant.inverse).T@np.linalg.solve(
                (rod*plant.inverse)@rod.T, rod@free)
            speed = state[mobile:2*mobile]
            energy_jump += .5*np.sum((2*speed+change)*change/plant.inverse)
            speed += change
        target = plant.start[:mobile].copy()
        if scenario.deploy:
            s = np.clip(t/2.0, 0., 1.)
            target = folded(plant, .065*(1.-s*s*(3.-2*s)))[:mobile]
        if scenario.target_shift:
            s = np.clip((t-1.1)/1.4,0,1)
            # A raised payload deck is commanded via its three endpoint positions.
            target[-18::3] += scenario.target_shift*s*s*(3-2*s)
        if scenario.active:
            command = allocate(plant, state, target, failed, command)
            if scenario.deploy:
                objective = plant.start.copy()
                objective[:mobile] = target
                geometry = plant.coordinates(objective)
                cable_length = plant.member_geometry(geometry,plant.cables)[0]
                static = cable_length-plant.tension0/plant.hw.stiffness
                blend = .56+.38*np.clip((t-2.)/1.6, 0., 1.)
                command = blend*static+(1.-blend)*command

        def rate(s):
            return np.clip((command-s[2*mobile:])/.046, -.24, .24)

        def rhs(_, y):
            s = y[:-3]
            u = rate(s)
            derivative, tension, _, _, _ = measurements(s, failed, u)
            q, v = plant.coordinates(s), s[mobile:2*mobile]
            length, jc = plant.member_geometry(q,plant.cables)
            elastic = plant.hw.stiffness*np.maximum(length-s[2*mobile:],0.)
            if failed:
                elastic[list(failed)] = 0.
            loss = (tension-elastic)@(jc[:,9:]@v-u)
            if compliant:
                _, j = plant.member_geometry(q, plant.rods)
                loss += 7.4*np.sum((j[:,9:]@v)**2)
            work = -tension*u
            return np.r_[derivative, np.sum(work), np.sum(abs(work)), loss]

        options = {}
        if method == "Radau":
            def jacobian(tt, y):
                step_size = 1e-7
                perturbation = step_size*np.eye(len(y))
                columns = [(rhs(tt,y+delta)-rhs(tt,y-delta))/(2*step_size)
                           for delta in perturbation]
                return np.column_stack(columns)
            options["jac"] = jacobian
        integration = solve_ivp(rhs, (t,t+step),np.r_[state,power_ledger], t_eval=[t+.5*step,t+step],
                                method=method, rtol=tolerance, atol=tolerance*.05, **options)
        if not integration.success:
            raise RuntimeError(integration.message)
        for tt, s in zip(integration.t,integration.y[:-3].T):
            speed = rate(s)
            _, force, comp, support, err = measurements(s,failed,speed)
            time.append(tt)
            states.append(s.copy())
            forces.append(force)
            compression.append(comp)
            supports.append(support)
            error.append(err)
            powers.append(-force*speed)
            references.append(target.copy())
        state = integration.y[:-3,-1]
        power_ledger = integration.y[-3:,-1]

    t, x, tension, bars, support, constraint, power, goals = map(
        np.asarray, (time,states,forces,compression,supports,error,powers,references))
    nodes = np.array([plant.coordinates(s) for s in x])
    start_height = np.mean(nodes[0,-3:,2])
    steady_height = np.mean(nodes[-1,-3:,2])
    deviation = np.linalg.norm((x[:,:mobile]-goals).reshape(len(t),-1,3),axis=2)
    friction = np.linalg.norm(support[:,:,:2],axis=2)
    margin = plant.hw.ground_friction*support[:,:,2]-friction
    clearance = min(rod_clearance(q, plant.rods) for q in nodes)
    total_energy = plant.energy(state,failed,compliant)
    report = {
        "final_max_target_error_m": float(deviation[-1].max()),
        "max_disturbance_displacement_m": float(np.max(deviation[t>next_kick])),
        "height_change_m": float(steady_height-start_height),
        "minimum_foot_normal_N": float(np.min(support[:,:,2])),
        "minimum_foot_friction_margin_N": float(np.min(margin)),
        "maximum_rod_compression_N": float(np.max(bars)),
        "minimum_rod_compression_N": float(np.min(bars)),
        "highest_buckling_ratio": float(np.max(bars/plant.buckling)),
        "maximum_tension_N": float(np.max(tension)),
        "maximum_constraint_defect_m2": float(np.max(abs(constraint))),
        "number_of_slack_samples": int(np.count_nonzero(tension<1e-10)),
        "absolute_winch_work_J": float(power_ledger[1]),
        "axial_centerline_clearance_m": clearance,
        "energy_defect_J": float(total_energy-initial_energy-power_ledger[0]
                                 +power_ledger[2]-energy_jump),
        "peak_winch_power_W": float(np.max(np.sum(abs(power),axis=1))),
        "kick_and_failure_energy_J": float(energy_jump),
    }
    report["passed"] = bool(report["final_max_target_error_m"] < .035
                            and report["minimum_foot_normal_N"]>0.
                            and report["minimum_foot_friction_margin_N"]>0.
                            and report["minimum_rod_compression_N"]>=-1e-5
                            and report["highest_buckling_ratio"]<1.
                            and clearance > 2*plant.hw.tube_outer_radius
                            and report["maximum_tension_N"] < 35.)
    return t, nodes, tension, bars, power, report
