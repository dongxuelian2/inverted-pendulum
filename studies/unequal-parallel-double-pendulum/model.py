"""Parallel passive rods with a common cart-force actuator."""

from dataclasses import dataclass
from functools import cached_property

import numpy as np


@dataclass(frozen=True)
class Plant:
    lengths: tuple = (.43,.77)
    masses: tuple = (.19,.17)
    inertia_factors: tuple = (1/3,1/3)
    cart_mass: float = .84
    cart_drag: float = .09
    damping_rate: float = .23
    gravity: float = 9.81
    axis_spacing: float = .09
    rod_radius: float = .008

    @cached_property
    def first_moments(self):
        return np.asarray(self.lengths)*np.asarray(self.masses)/2

    @cached_property
    def inertias(self):
        return np.asarray(self.masses)*np.asarray(self.lengths)**2*np.asarray(self.inertia_factors)

    @property
    def translated_mass(self):
        return self.cart_mass+sum(self.masses)

    def mass_matrix(self,q):
        c=self.first_moments*np.cos(q[1:])
        return np.array([[self.translated_mass,c[0],c[1]],
                         [c[0],self.inertias[0],0.],[c[1],0.,self.inertias[1]]])

    def dynamics(self,z,force):
        q,v=z[:3],z[3:]
        sine=np.sin(q[1:])
        centrifugal=self.first_moments@(sine*v[1:]**2)
        drive=np.r_[force-self.cart_drag*v[0]+centrifugal,
                    self.first_moments*self.gravity*sine-self.damping_rate*self.inertias*v[1:]]
        return np.r_[v,np.linalg.solve(self.mass_matrix(q),drive)]

    def energy(self,z):
        q,v=z[:3],z[3:]
        potential=self.gravity*self.first_moments@np.cos(q[1:])
        return np.array([.5*v@self.mass_matrix(q)@v,potential])

    def relative_energies(self,z):
        return .5*self.inertias*z[4:]**2+self.gravity*self.first_moments*np.cos(z[1:3])

    def modal_energy_flux(self,z,force):
        acc=self.dynamics(z,force)[3]
        return -self.first_moments*np.cos(z[1:3])*z[4:]*acc

    def tips(self,z):
        theta=z[1:3]
        return np.stack((z[0]+np.asarray(self.lengths)*np.sin(theta),
                         np.asarray(self.lengths)*np.cos(theta)),axis=1)

    def equilibrium(self, signs):
        return np.r_[0., np.where(np.asarray(signs)>0,0.,np.pi), np.zeros(3)]

    def acceleration_pair(self,signs):
        signs=np.asarray(signs)
        a=np.zeros((6,6))
        a[:3,3:]=np.eye(3)
        a[4:,1:3]=np.diag(signs*self.gravity*self.first_moments/self.inertias)
        a[4:,4:]=-self.damping_rate*np.eye(2)
        b=np.r_[np.zeros(3),1.,-signs*self.first_moments/self.inertias]
        return a,b

    def force_pair(self,signs):
        a,b=self.acceleration_pair(signs)
        q=self.equilibrium(signs)[:3]
        h=self.mass_matrix(q)
        reconstruction=h[0]@a[3:,:]
        reconstruction[3]+=self.cart_drag
        gain=h[0]@b[3:]
        return a-np.outer(b,reconstruction)/gain,b/gain

    def clearance_bound(self):
        return self.axis_spacing-2*self.rod_radius
