"""Rigid cube, three internal rotors, and unilateral ground contact."""

from dataclasses import dataclass
from functools import cached_property
from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

UP = np.array([0.,0.,1.])
G = 9.81


def skew(x):
    a,b,c = x
    return np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])


def quat_rate(q, omega):
    vector, scalar = q[:3], q[3]
    return .5*np.r_[scalar*omega+np.cross(vector,omega),-vector@omega]


@dataclass(frozen=True)
class Cube:
    side: float = .15
    mass: float = .61
    wheel_inertia: tuple = (.0011,.0011,.0011)
    transverse_inertia: float = .0003
    carrier_inertia: float = .0017
    rotor_drag: float = 2e-5
    friction: float = .70
    tilted: bool = False

    @property
    def a(self):
        return self.side/2

    @cached_property
    def axes(self):
        raw = np.array([[1.,.23,.14],[-.12,1.,.25],[.18,-.22,1.]]) if self.tilted else np.eye(3)
        return raw / np.linalg.norm(raw,axis=0)

    @cached_property
    def vertices(self):
        return self.a*np.array(list(product((-1.,1.),repeat=3)))

    @property
    def edge(self):
        return self.a*np.array([1.,0.,-1.])

    @property
    def corner(self):
        return self.a*np.array([1.,1.,-1.])

    @cached_property
    def shell(self):
        return self.carrier_inertia*np.eye(3)+self.transverse_inertia*(3*np.eye(3)-self.axes@self.axes.T)

    def inertia(self, pivot):
        if pivot is None:
            return self.shell
        return self.shell+self.mass*((pivot@pivot)*np.eye(3)-np.outer(pivot,pivot))

    def locked(self, pivot):
        return self.inertia(pivot)+(self.axes*np.asarray(self.wheel_inertia))@self.axes.T

    def momentum(self, state, pivot):
        return self.locked(pivot)@state[4:7]+self.axes@state[7:10]

    def gravity_torque(self, rotation, pivot):
        if pivot is None:
            return np.zeros(3)
        return np.cross(-pivot, rotation.inv().apply(-self.mass*G*UP))

    def dynamics(self, state, drive, pivot, axis=None):
        q, w, h = state[:4], state[4:7], state[7:10]
        rotation = Rotation.from_quat(q)
        inert = self.inertia(pivot)
        net = drive-self.rotor_drag*h/np.asarray(self.wheel_inertia)
        generalized = self.gravity_torque(rotation,pivot)-np.cross(w,self.momentum(state,pivot))-self.axes@net
        acceleration = (axis*(axis@generalized)/(axis@inert@axis) if axis is not None
                        else np.linalg.solve(inert,generalized))
        rate = net-np.asarray(self.wheel_inertia)*(self.axes.T@acceleration)
        return np.r_[quat_rate(q,w),acceleration,rate,h/np.asarray(self.wheel_inertia)]

    def configuration(self, state, pivot, anchor):
        rotation = Rotation.from_quat(state[:4])
        center = anchor-rotation.apply(pivot)
        return center, rotation.apply(self.vertices)+center

    def ground_load(self, state, derivative, pivot, axis=None):
        rotation = Rotation.from_quat(state[:4])
        w = state[4:7]
        acc = derivative[4:7]
        force = self.mass*(G*UP+rotation.apply(np.cross(acc,-pivot)+np.cross(w,np.cross(w,-pivot))))
        if axis is None:
            return force[None]
        moment = (self.locked(pivot)@acc+self.axes@derivative[7:10]
                  +np.cross(w,self.momentum(state,pivot))-self.gravity_torque(rotation,pivot))
        difference = rotation.apply(-np.cross(axis,moment)/self.a)
        return np.array([(force-difference)/2,(force+difference)/2])

    def energy(self, state, pivot, center):
        w,h = state[4:7],state[7:10]
        full_speed = h/np.asarray(self.wheel_inertia)+self.axes.T@w
        return np.array([.5*w@self.inertia(pivot)@w,
                        .5*sum(np.asarray(self.wheel_inertia)*full_speed**2),
                        self.mass*G*center[2]])

    def cone_margin(self, force):
        return self.friction*force[...,2]-np.linalg.norm(force[...,:2],axis=-1)

    def impact(self, rotation, velocity, omega, h, vertex, restitution):
        """Single-vertex Newton impact with maximum-dissipation Coulomb slip."""
        from scipy.optimize import brentq

        r = rotation.apply(vertex)
        jac = np.c_[np.eye(3),-skew(r)]
        body_rotation = rotation.as_matrix()
        inverse = np.zeros((6,6))
        inverse[:3,:3] = np.eye(3)/self.mass
        inverse[3:,3:] = body_rotation@np.linalg.inv(self.shell)@body_rotation.T
        contact = velocity+np.cross(rotation.apply(omega),r)
        if contact[2] >= 0:
            raise ValueError("The vertex must be approaching the ground")
        mobility = jac@inverse@jac.T
        normal_change = -(1+restitution)*contact[2]
        impulse = np.linalg.solve(mobility,np.r_[-contact[:2],normal_change])
        if impulse[2] < 0 or self.cone_margin(impulse) < 0:
            def candidate(phi):
                direction = np.array([self.friction*np.cos(phi),self.friction*np.sin(phi),1.])
                scale = mobility[2]@direction
                if scale <= 1e-12:
                    return None
                return (normal_change/scale)*direction

            def alignment(phi):
                p = candidate(phi)
                if p is None:
                    return np.nan
                after = contact+mobility@p
                return np.array([-np.sin(phi),np.cos(phi)])@after[:2]

            angles = np.linspace(0,2*np.pi,181)
            values = [alignment(x) for x in angles]
            plausible = []
            for i,(v0,v1) in enumerate(zip(values[:-1],values[1:])):
                if v0*v1 > 0 or not np.isfinite(v0*v1):
                    continue
                phi = brentq(alignment, angles[i], angles[i+1])
                p = candidate(phi)
                after = contact+mobility@p
                if p[:2]@after[:2] <= 1e-10:
                    loss = contact@p+.5*p@mobility@p
                    if loss <= 1e-9:
                        plausible.append((loss,p))
            if not plausible:
                raise RuntimeError("No dissipative Newton–Coulomb impact solution")
            impulse = min(plausible,key=lambda entry:entry[0])[1]
        change = inverse@jac.T@impulse
        dw = rotation.inv().apply(change[3:])
        dh = -np.asarray(self.wheel_inertia)*(self.axes.T@dw)
        return velocity+change[:3], omega+dw, h+dh, impulse
