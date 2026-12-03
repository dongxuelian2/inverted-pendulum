"""Geometric flight tracking, constrained rotor allocation, and release planning."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from model import (G, UP, INVERSE_MIX, MIX, ROTOR_LIMIT, matrix, quat, datum, rhs)

WEIGHTS = np.array([1.,9.,9.,3.5])
CATCH_SPEED = 1.3
CATCH_MISS = .022


def allocate(collective, torque):
    request = np.r_[collective,torque]
    actuators = INVERSE_MIX@request
    if np.all((0<=actuators)&(actuators<=ROTOR_LIMIT)):
        return actuators
    return np.clip(lsq_linear(WEIGHTS[:,None]*MIX,WEIGHTS*request,
                              bounds=(0.,ROTOR_LIMIT),method="bvls").x,0.,ROTOR_LIMIT)


def rotation_yaw(yaw):
    return Rotation.from_euler("z",yaw).as_matrix()


def rotor_attitude(z, body, collective, desired, rate_desired, alpha):
    r=matrix(z[6:10])
    w=z[10:]
    delta=quat(desired.T@r)
    error=np.sign(delta[0])*delta[1:]
    relative=r.T@desired@rate_desired
    angular = -155.*error + 23.*(relative-w)+r.T@desired@alpha
    moment = body.inertia@angular+np.cross(w,body.inertia@w)+np.cross(
        body.center,collective*UP)
    return allocate(collective,moment)


def direction(force,yaw):
    normal=force/np.linalg.norm(force)
    heading=rotation_yaw(yaw)[:,0]
    lateral=np.cross(normal,heading)
    lateral/=np.linalg.norm(lateral)
    return np.stack([np.cross(lateral,normal),lateral,normal],axis=1)


class Curve:
    """Seventh-order real-time approach with matched velocity and zero terminal jerk."""

    def __init__(self, duration, p0, v0, p1, v1, a0=np.zeros(3), a1=np.zeros(3)):
        self.duration=duration
        self.c=np.zeros((8,3))
        self.c[:3]=np.array([p0,v0*duration,a0*duration**2/2])
        powers=np.arange(4,8)
        lhs=[np.ones(4),powers,powers*(powers-1),powers*(powers-1)*(powers-2)]
        rhs=np.array([p1-self.c[:3].sum(axis=0),v1*duration-self.c[1]-2*self.c[2],
                      a1*duration**2-2*self.c[2],np.zeros(3)])
        self.c[4:]=np.linalg.solve(np.array(lhs),rhs)

    def get(self,t):
        x=np.clip(t/self.duration,0.,1.)
        p=np.arange(8)
        return [x**p@self.c,
                (x**p[:-1]*p[1:])@self.c[1:]/self.duration,
                (x**p[:-2]*p[1:-1]*p[2:])@self.c[2:]/self.duration**2]


def vee(r):
    return .5*np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])


def tracking(z,body,curve,t,yaw,force_feedback=True):
    p,v,r=datum(z,body)
    target,vel,acc=curve.get(t)
    correction=11.*(target-p)+7.*(vel-v) if force_feedback else 0.
    acceleration=acc+correction
    acceleration[2]=max(acceleration[2],-8.3)
    bound=.86*(acceleration[2]+9.81)
    acceleration[:2]*=min(1.,bound/max(np.linalg.norm(acceleration[:2]),1e-9))
    f=body.mass*(acceleration-G)
    desired=direction(f,yaw)

    def angular(ti):
        h=.0011
        a=direction(curve.get(ti-h)[2]-G,yaw)
        b=direction(curve.get(ti+h)[2]-G,yaw)
        c=direction(curve.get(ti)[2]-G,yaw)
        return vee(c.T@((b-a)/(2*h)))
    feed=angular(t)
    alpha=(angular(t+.0018)-angular(t-.0018))/.0036
    return rotor_attitude(z,body,np.clip(r[:,2]@f,.3,4*ROTOR_LIMIT),
                          desired,feed,np.clip(alpha,-44.,44.))


class Hold:
    def __init__(self,p):self.p=np.asarray(p)
    def get(self,_):return self.p,np.zeros(3),np.zeros(3)


def launch(z,body,phase,yaw,rotation_degrees=25.5):
    wait=.14
    turn=.145
    a=np.deg2rad(rotation_degrees)/turn**2
    t=np.clip(phase-wait,0.,turn)
    desired=rotation_yaw(yaw)@Rotation.from_euler("y",a*t*t).as_matrix()
    throttle=18.65 if phase<wait else 12.6
    omega=np.array([0.,2*a*t,0.])
    alpha=np.array([0.,2*a if phase>=wait else 0.,0.])
    return rotor_attitude(z,body,throttle,desired,omega,alpha)


def integrate(z,body,motors,dt,wind=None):
    f=lambda x:rhs(x,body,motors,wind)
    a=f(z); b=f(z+.5*dt*a); c=f(z+.5*dt*b); d=f(z+dt*c)
    return z+(dt/6)*(a+2*b+2*c+d)
