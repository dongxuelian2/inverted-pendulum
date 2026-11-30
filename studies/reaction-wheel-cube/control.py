"""Finite-momentum face launch, constrained edge capture and vertex feedback."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from model import G, UP

MOTOR_TORQUE = .67
MOTOR_POWER = 85.
BRAKE_TORQUE = .85
BRAKE_POWER = 150.
MAX_SPEED = 330.
ENGINEERING_RADIUS = .13
EDGE_AXIS = np.array([0.,1.,0.])
EDGE_ATTITUDE = Rotation.from_rotvec(np.pi/4*EDGE_AXIS)
TIP_AXIS = np.array([-1.,0.,0.])
TIP_ANGLE = np.arctan(1/np.sqrt(2))
CORNER_ATTITUDE = Rotation.from_rotvec(TIP_AXIS*TIP_ANGLE)*EDGE_ATTITUDE


@dataclass(frozen=True)
class Setup:
    flywheel: bool = True
    unload: bool = True
    allocation: str = "bounded"
    kick: float = .33
    face_duration: float = 1.05
    edge_duration: float = .67
    edge_hold: float = .35
    tip_duration: float = .82
    corner_hold: float = 3.4


def smoothstep(t, duration):
    s = np.clip(t/duration,0,1)
    return np.array([s**3*(10+s*(-15+6*s)),30*s*s*(1-s)**2/duration,
                     60*s*(1-s)*(1-2*s)/duration**2])


def allocation(model, goal, h, method, brake):
    speed = np.asarray(h)/np.asarray(model.wheel_inertia)
    bound = np.minimum(MOTOR_TORQUE,MOTOR_POWER/np.maximum(abs(speed),1.))
    lower, upper = -bound.copy(),bound.copy()
    if brake:
        dynamic = np.minimum(BRAKE_TORQUE,BRAKE_POWER/np.maximum(abs(speed),1.))
        lower = np.where(speed>20,np.minimum(lower,-dynamic),lower)
        upper = np.where(speed<-20,np.maximum(upper,dynamic),upper)
    lower = np.where(speed < -.95*MAX_SPEED, np.maximum(lower, -bound/16), lower)
    upper = np.where(speed > .95*MAX_SPEED, np.minimum(upper, bound/16), upper)
    direct = np.linalg.solve(model.axes,goal)
    if method == "component" or np.all((direct>=lower)&(direct<=upper)):
        return np.clip(direct,lower,upper)
    weighted = np.diag(1e-4+.003*(speed/MAX_SPEED)**6)
    solution = lsq_linear(np.vstack((model.axes,weighted)),np.r_[goal,np.zeros(3)],
                          bounds=(lower,upper),method="bvls",tol=1e-10)
    return solution.x


def edge_command(model, state, t, setup):
    r = Rotation.from_quat(state[:4])
    s, v, a = smoothstep(t,setup.edge_duration)*np.pi/4
    error = (r.inv()*Rotation.from_rotvec(s*EDGE_AXIS)).as_rotvec()@EDGE_AXIS
    omega = state[4:7]@EDGE_AXIS
    desired = a + 95*error + 18*(v-omega)
    inertia = EDGE_AXIS@model.inertia(model.edge)@EDGE_AXIS
    target = EDGE_AXIS@model.gravity_torque(r,model.edge)-inertia*desired
    target += EDGE_AXIS@model.axes@(model.rotor_drag*state[7:10]/np.asarray(model.wheel_inertia))
    drive = allocation(model, EDGE_AXIS*target, state[7:10],setup.allocation,setup.flywheel)
    return drive


def corner_command(model, state, t, setup):
    rotation = Rotation.from_quat(state[:4])
    h = state[7:10]
    if t < setup.tip_duration:
        s,v,a = smoothstep(t,setup.tip_duration)*TIP_ANGLE
        reference = Rotation.from_rotvec(TIP_AXIS*s)*EDGE_ATTITUDE
        reference_w = rotation.inv().apply(TIP_AXIS*v)
        reference_a = rotation.inv().apply(TIP_AXIS*a)
    else:
        s,v,a = smoothstep(t-setup.tip_duration-.42,1.3)*.28
        reference = Rotation.from_rotvec(UP*s)*CORNER_ATTITUDE
        reference_w = rotation.inv().apply(UP*v)
        reference_a = rotation.inv().apply(UP*a)
        if setup.unload:
            H = rotation.apply(model.momentum(state,model.corner))
            horizontal = H.copy()
            horizontal[2] = 0.
            lean = -1.25/(model.mass*G*ENGINEERING_RADIUS)*horizontal
            lean *= min(1., .19/max(np.linalg.norm(lean),1e-10))
            turn_on = smoothstep(t-setup.tip_duration-.20,.60)[0]
            reference = Rotation.from_rotvec(lean*turn_on)*reference
    error = (rotation.inv()*reference).as_rotvec()
    desired = reference_a + 68*error + 15*(reference_w-state[4:7])
    target = (model.gravity_torque(rotation,model.corner)
              -np.cross(state[4:7],model.momentum(state,model.corner))
              -model.inertia(model.corner)@desired
              +model.axes@(model.rotor_drag*h/np.asarray(model.wheel_inertia)))
    return allocation(model,target,h,setup.allocation,setup.flywheel and t<setup.tip_duration)


def face_command(model, t, setup):
    if not setup.flywheel:
        return np.zeros(3)
    # The face can sustain this moment with its center of pressure inside
    # the footprint. A slightly tilted layout uses all three rotors.
    body_torque = EDGE_AXIS * (.178*np.sin(np.pi*t/setup.face_duration)**2)
    return np.linalg.solve(model.axes,body_torque)
