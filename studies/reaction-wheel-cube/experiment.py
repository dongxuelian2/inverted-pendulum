"""Hybrid contact experiments and independent energy and momentum audits."""

from dataclasses import replace
import json
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

from control import (CORNER_ATTITUDE, EDGE_AXIS, EDGE_ATTITUDE, MAX_SPEED, Setup,
                     corner_command, edge_command, face_command)
from model import Cube, G, UP

ROOT = Path(__file__).resolve().parent
LABELS = ("face", "edge", "vertex")


def transfer(model, setup, method="DOP853", sample=.0125):
    base = np.r_[0.,0.,0.,1.,np.zeros(9),np.zeros(4)]
    j = np.asarray(model.wheel_inertia)
    edge_world = np.array([model.a,0.,0.])
    tip_world = edge_world + EDGE_ATTITUDE.apply(model.corner-model.edge)
    phase1 = setup.face_duration
    phase2 = phase1 + setup.edge_duration + setup.edge_hold
    kick = phase2 + setup.tip_duration + .28
    end = phase2 + setup.tip_duration + setup.corner_hold
    breaks = [0.,phase1,phase2,kick,end]
    event_energy = 0.

    def calculate(t, z, phase):
        if phase == "face":
            drive = face_command(model,t,setup)
            speed = z[7:10]/j
            rate = np.r_[np.zeros(7),drive-model.rotor_drag*speed,speed]
            rotated = model.vertices + [0,0,model.a]
            center = np.array([0.,0.,model.a])
            moment = model.axes@rate[7:10]
            pressure = np.cross(UP,moment)/(model.mass*G)
            # The vertical pressure centroid has two independent barycentric weights.
            xy = rotated[rotated[:,2] < 1e-8,:2]
            weights = .25*np.prod(1+xy*pressure[:2]/model.a**2,axis=1)
            loads = model.mass*G*weights[:,None]*UP
            energy = model.energy(z,None,center)
            total = model.momentum(z,None)
            braking = np.zeros(3,dtype=bool)
        else:
            is_edge = phase == "edge"
            pivot = model.edge if is_edge else model.corner
            axis = EDGE_AXIS if is_edge else None
            local_time = t - (phase1 if is_edge else phase2)
            command = edge_command if is_edge else corner_command
            drive = command(model,z,local_time,setup)
            speed = z[7:10]/j
            rate = model.dynamics(z,drive,pivot,axis)
            center,rotated = model.configuration(z,pivot,edge_world if is_edge else tip_world)
            loads = model.ground_load(z,rate,pivot,axis)
            energy = model.energy(z,pivot,center)
            total = Rotation.from_quat(z[:4]).apply(model.momentum(z,pivot))
            braking = (setup.flywheel & (abs(speed)>20) & (drive*speed<0)
                       & (local_time < (setup.edge_duration if is_edge else setup.tip_duration)))
        motor_power = np.where(braking,0.,drive*speed)
        brake_power = np.where(braking,-drive*speed,0.)
        loss = model.rotor_drag*(speed@speed)+sum(brake_power)
        integrals = np.array([sum(motor_power),sum(abs(motor_power)),loss,sum(brake_power)])
        return np.r_[rate,integrals],rotated,center,loads,energy,total,drive,speed,motor_power,brake_power

    records = []
    for start,stop,phase in zip(breaks[:-1],breaks[1:],("face","edge","vertex","vertex")):
        if start == kick and setup.kick:
            rotation = Rotation.from_quat(base[:4])
            perturbation = rotation.inv().apply(setup.kick*np.array([1.,-.42,.31]))
            height = model.configuration(base,model.corner,tip_world)[0]
            before = sum(model.energy(base,model.corner,height))
            base[4:7] += perturbation
            base[7:10] -= j*(model.axes.T@perturbation)
            event_energy = sum(model.energy(base,model.corner,height))-before
        def rhs(t, z):
            return calculate(t,z,phase)[0]
        res = solve_ivp(rhs,(start,stop),base,dense_output=True,method=method,
                        rtol=1.5e-8,atol=2e-10,max_step=.015)
        if not res.success:
            raise RuntimeError(res.message)
        count = max(1,round((stop-start)/sample))
        times = np.linspace(start,stop,count,endpoint=False)
        if stop == end:
            times = np.r_[times,stop]
        states = res.sol(times).T
        records.extend((t, z, phase, calculate(t,z,phase)) for t,z in zip(times,states))
        base = res.y[:,-1].copy()
        base[:4] /= np.linalg.norm(base[:4])
    cols = list(zip(*records))
    t,z,mode = np.array(cols[0]),np.array(cols[1]),np.array(cols[2])
    control = list(zip(*cols[3]))
    (_, vertices, center, loads, energy, momentum, drive,
     speed, power, brakes) = [np.array(c) if i != 3 else c for i,c in enumerate(control)]
    margin = np.array([min(model.cone_margin(f)) for f in loads])
    normal = np.array([min(f[:,2]) for f in loads])
    work_balance = energy.sum(axis=1)-sum(energy[0])-z[:,13]+z[:,15]-event_energy*(t>=kick)
    return {"t":t,"state":z,"mode":mode,"vertices":vertices,"center":center,
            "energy":energy,"momentum":momentum,"drive":drive,"speed":speed,"power":power,
            "brakes":brakes,"margin":margin,"normal":normal,"balance":work_balance,
            "contact_load":np.array([sum(f[:,2]) for f in loads]),
            "kick_time":kick,"transfer_time":phase2+setup.tip_duration}


def falling_cube(model, restitution=.22, yaw=.22, method="DOP853"):
    """Release a short airborne experiment and resolve the first vertex impact."""
    if not 0 <= restitution <= 1:
        raise ValueError("Restitution must be in [0, 1]")
    rotation = Rotation.from_rotvec([.11,-.10,yaw])*CORNER_ATTITUDE
    corner_z = min(rotation.apply(model.vertices)[:,2])
    initial = np.r_[rotation.as_quat(),[.06,-.08,.03],[.026,-.018,.008],np.zeros(3),
                    [0.,0.,-corner_z+.07],[.09,-.06,-.02]]
    no_torque = np.zeros(3)

    def rhs(t,z):
        return np.r_[model.dynamics(z,no_torque,None),z[16:19],-G*UP]

    def height(t,z):
        return z[15]+min(Rotation.from_quat(z[:4]).apply(model.vertices)[:,2])
    height.terminal = True
    height.direction = -1
    integration = solve_ivp(rhs,(0.,.6),initial,events=height,dense_output=True,
                                method=method,rtol=1e-10,atol=2e-12,max_step=.006)
    before = integration.y[:,-1]
    t = float(integration.t[-1])
    r = Rotation.from_quat(before[:4])
    corner = model.vertices[np.argmin(r.apply(model.vertices)[:,2])]
    velocity,omega,h,impulse = model.impact(r,before[16:19],before[4:7],before[7:10],corner,restitution)
    after = before.copy()
    after[4:7],after[7:10],after[16:19] = omega,h,velocity
    post = after[16:19] + np.cross(r.apply(omega),r.apply(corner))
    if post[2] > 1e-9:
        second = solve_ivp(rhs,(t,t+.025),after,events=height,dense_output=True,
                           method=method,rtol=1e-10,atol=2e-12,max_step=.001)
        follow_times = np.linspace(t,second.t[-1],24)
        follow = second.sol(follow_times).T
    elif np.linalg.norm(post) < 1e-7:
        anchor = after[13:16]+r.apply(corner)
        def seated_rhs(time,z):
            return model.dynamics(z,no_torque,corner)
        derivative = seated_rhs(t,after[:13])
        if model.cone_margin(model.ground_load(after[:13],derivative,corner)[0]) >= 0:
            follow_times = np.linspace(t,t+.025,24)
            arc = solve_ivp(seated_rhs,(t,t+.025),after[:13],t_eval=follow_times,
                            method=method,rtol=1e-10,atol=2e-12,max_step=.001)
            follow = []
            for row in arc.y.T:
                pose = Rotation.from_quat(row[:4])
                center = anchor-pose.apply(corner)
                v = pose.apply(np.cross(row[4:7],-corner))
                follow.append(np.r_[row,center,v])
            follow = np.array(follow)
        else:
            follow_times,follow = [t],after[None]
    else:
        follow_times,follow = [t],after[None]
    before_times = np.linspace(0,t,80,endpoint=False)
    times = np.r_[before_times,follow_times]
    samples = np.r_[integration.sol(before_times).T,follow]
    vertices = np.array([Rotation.from_quat(z[:4]).apply(model.vertices)+z[13:16] for z in samples])

    def energy(z):
        return sum(model.energy(z,None,z[13:16]))+.5*model.mass*(z[16:19]@z[16:19])
    return {
        "t":times,"state":samples,"vertices":vertices,"impulse":impulse,"event_time":t,
        "corner":corner,"energy_loss":energy(before)-energy(after),
        "energy":np.array([energy(z) for z in samples]),"before":before,"after":after,
    }


def summarize(model, run):
    phase = run["mode"]
    z,t = run["state"],run["t"]
    v = phase == "vertex"
    rotations = Rotation.from_quat(z[v,:4])
    height = rotations.apply(-model.corner)
    lean = np.arctan2(np.linalg.norm(height[:,:2],axis=1),height[:,2])
    H = run["momentum"]
    after = (t>=run["kick_time"]) & v
    return {
        "transfer_s": float(run["transfer_time"]),
        "peak_motor_power_w": float(np.max(abs(run["power"]))),
        "peak_brake_power_w": float(np.max(run["brakes"])),
        "peak_torque_nm": float(np.max(abs(run["drive"]))),
        "peak_rotor_speed_rad_s": float(np.max(abs(run["speed"]))),
        "minimum_friction_margin_n": float(run["margin"].min()),
        "minimum_normal_load_n": float(run["normal"].min()),
        "minimum_vertex_gap_m": float(run["vertices"][:,:,2].min()),
        "peak_support_force_n": float(run["contact_load"].max()),
        "motor_absolute_work_j": float(z[-1,14]),
        "brake_heat_j": float(z[-1,16]),
        "final_tilt_degrees": float(np.rad2deg(lean[-1])),
        "final_omega_rad_s": float(np.linalg.norm(z[-1,4:7])),
        "corner_horizontal_momentum_final_nms": float(np.linalg.norm(H[-1,:2])),
        "corner_yaw_momentum_drift_nms": float(np.ptp(H[after,2])),
        "energy_residual_j": float(np.max(abs(run["balance"]))),
        "speed_budget_rad_s": MAX_SPEED,
    }


def display(model, run):
    rows = np.arange(len(run["t"]))
    selection = np.unique(np.r_[rows[::2],rows[-1]])
    vertex = run["mode"] == "vertex"
    edge = run["mode"] == "edge"
    contacts = np.where(vertex,2,np.where(edge,1,0))
    record = {
        "t":run["t"],"p":run["center"],"q":run["state"][:,:4],"r":run["state"][:,10:13],
        "m":contacts,"e":run["energy"],"h":run["momentum"],"w":run["speed"],
        "f":run["contact_load"],"margin":run["margin"],
    }
    data = {key: values[selection].round(7).tolist() for key,values in record.items()}
    data.update(axes=model.axes.T.tolist(),side=model.side,metrics=summarize(model,run))
    return data


def display_impact(model, impact):
    t,z = impact["t"],impact["state"]
    n = len(t)
    rotation = Rotation.from_quat(z[:,:4])
    h = rotation.apply(np.array([model.momentum(row,None) for row in z]))
    return {
        "t":t.tolist(),"p":z[:,13:16].tolist(),"q":z[:,:4].tolist(),"r":z[:,10:13].tolist(),
        "m":np.where(abs(t-impact["event_time"])<.001,4,3).tolist(),
        "e":np.column_stack([impact["energy"],np.zeros((n,2))]).tolist(),
        "h":h.tolist(),"w":(z[:,7:10]/np.asarray(model.wheel_inertia)).tolist(),
        "f":[0.]*n,"margin":[0.]*n,"axes":model.axes.T.tolist(),"side":model.side,
        "impulse":impact["impulse"].tolist(),"event":impact["event_time"],
        "metrics":{"impact_energy_loss_j": float(impact["energy_loss"])},
    }
