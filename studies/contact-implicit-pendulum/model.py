"""Planar cart pole with rigid pad contact against convex corridor faces."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Surface:
    normal: tuple
    offset: float
    name: str

    @property
    def inward(self):
        return np.asarray(self.normal)

    @property
    def tangent(self):
        x,y = self.normal
        return np.array([-y,x])


@dataclass(frozen=True)
class Plant:
    cart_mass: float = .72
    tip_mass: float = .24
    length: float = .50
    cart_drag: float = .10
    pivot_drag: float = .004
    friction: float = .10
    restitution: float = 0.
    gravity: float = 9.81
    left: float = -.60
    right: float = .38
    wedge: bool = False

    @property
    def surfaces(self):
        faces = [Surface((1.,0.),self.left,"Left wall"),
                 Surface((-1.,0.),-self.right,"Right wall")]
        if self.wedge:
            faces.append(Surface((-.78,-np.sqrt(1-.78**2)),-.355,"Sloping rigid face"))
        return faces

    def tip(self,q):
        l = self.length
        return np.array([q[0]+l*np.sin(q[1]),l*np.cos(q[1])])

    def gap(self,q,wall):
        return wall.inward @ self.tip(q)-wall.offset

    def tip_jacobian(self,q):
        a,l = q[1],self.length
        return np.array([[1.,l*np.cos(a)],[0.,-l*np.sin(a)]])

    def face_jacobian(self,q,wall):
        return np.array([wall.inward,wall.tangent])@self.tip_jacobian(q)

    def terms(self,q,v):
        a,l,m = q[1],self.length,self.tip_mass
        c,s = np.cos(a),np.sin(a)
        mass = np.array([[self.cart_mass+m,m*l*c],[m*l*c,m*l**2]])
        bias = np.array([-m*l*s*v[1]**2+self.cart_drag*v[0],
                         -m*self.gravity*l*s+self.pivot_drag*v[1]])
        return mass,bias

    def energy(self,z):
        q,v = z[:2],z[2:]
        mass,_ = self.terms(q,v)
        return .5*v@mass@v+self.tip_mass*self.gravity*self.length*np.cos(q[1])

    def acceleration(self,z,force,wall=None):
        q,v = z[:2],z[2:]
        mass,bias = self.terms(q,v)
        free = np.linalg.solve(mass,np.array([force,0.])-bias)
        if wall is None:
            return free,np.zeros(2)
        jac = self.face_jacobian(q,wall)
        angle = q[1]
        dJv = -self.length*v[1]**2 * (wall.inward@np.array([np.sin(angle),np.cos(angle)]))
        friction_factor = -self.friction*np.tanh((jac[1]@v)/.055)
        direction = np.linalg.solve(mass,jac[0]+friction_factor*jac[1])
        normal_force = -(jac[0]@free+dJv)/(jac[0]@direction)
        return free+normal_force*direction,normal_force*np.array([1.,friction_factor])

    def impact(self,z,wall):
        q,v = z[:2],z[2:]
        mass,_ = self.terms(q,v)
        jac = self.face_jacobian(q,wall)
        speed = jac@v
        if speed[0]>=0:
            return z.copy(),np.zeros(2),0.
        mobility = np.linalg.solve(mass,jac.T)
        w = jac@mobility
        goal = -(1+self.restitution)*speed[0]
        candidates=[]
        if np.linalg.det(w)>1e-12:
            sticking = np.linalg.solve(w,[goal,-speed[1]])
            if sticking[0]>=0 and abs(sticking[1])<=self.friction*sticking[0]:
                candidates.append(sticking)
        for sign in (-1.,1.):
            ray = np.array([1.,-self.friction*sign])
            if w[0]@ray<=0:
                continue
            impulse=goal*ray/(w[0]@ray)
            if sign*(speed+w@impulse)[1]>=-1e-10:
                candidates.append(impulse)
        valid=[]
        for impulse in candidates:
            after=np.r_[q,v+mobility@impulse]
            loss=self.energy(z)-self.energy(after)
            if loss>=-1e-9:
                valid.append((loss,after,impulse))
        if not valid:
            raise RuntimeError("No dissipative wall impact solution")
        loss,after,impulse=max(valid,key=lambda record:record[0])
        return after,impulse,loss
