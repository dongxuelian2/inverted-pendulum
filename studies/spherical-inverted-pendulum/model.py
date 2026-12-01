"""Global extrinsic dynamics of a spherical cart–pendulum on S²."""

from dataclasses import dataclass

import numpy as np

UP = np.array([0.,0.,1.])


@dataclass(frozen=True)
class Plant:
    cart_mass: float = .74
    bob_mass: float = .23
    length: float = .52
    cart_drag: float = .09
    hinge_drag: float = .003
    gravity: float = 9.81

    @property
    def total_mass(self):
        return self.cart_mass+self.bob_mass

    def dynamics(self, state, force):
        v,n,w = state[2:4],state[4:7],state[7:10]
        m,L = self.bob_mass,self.length
        tangent = np.eye(3)-np.outer(n,n)
        damping = self.hinge_drag/(m*L**2)
        r = np.r_[force-self.cart_drag*v,0.]
        bias = m*(tangent@(self.gravity*UP) + L*(w@w)*n + L*damping*w)
        acc = np.linalg.solve(self.cart_mass*np.eye(2)+m*np.outer(n[:2],n[:2]), (r+bias)[:2])
        ndd = -(w@w)*n-tangent@np.r_[acc,self.gravity]/L-damping*w
        return np.r_[v,acc,w,ndd]

    def energy(self,state):
        v,n,w = state[2:4],state[4:7],state[7:10]
        mass,L = self.bob_mass,self.length
        translation = .5*self.cart_mass*(v@v)
        bob_speed = np.r_[v,0.]+L*w
        return np.array([translation,.5*mass*(bob_speed@bob_speed),mass*self.gravity*L*n[2]])


def unit_state(state):
    corrected = np.array(state,copy=True)
    direction = corrected[4:7]
    direction /= np.linalg.norm(direction)
    corrected[7:10] -= direction*(direction@corrected[7:10])
    return corrected


def chart_pose(theta, latitude):
    s,c = np.sin(theta),np.cos(theta)
    h,k = np.sin(latitude),np.cos(latitude)
    return (np.array([s*k,h,c*k]),
            np.array([[c*k,-s*h],[0.,k],[-s*k,-c*h]]))


def from_chart(state):
    p,theta,latitude = state[:2],state[2],state[3]
    n,jac = chart_pose(theta,latitude)
    return np.r_[p,state[4:6],n,jac@state[6:8]]


def to_chart(state, reference_theta):
    n,w = state[4:7],state[7:10]
    theta = np.arctan2(n[0],n[2])
    theta += 2*np.pi * np.round((reference_theta-theta)/(2*np.pi))
    latitude = np.arctan2(n[1],np.hypot(n[0],n[2]))
    _,jac = chart_pose(theta,latitude)
    rate = (jac.T@w)/np.sum(jac**2,axis=0)
    return np.r_[state[:2],theta,latitude,state[2:4],rate]
