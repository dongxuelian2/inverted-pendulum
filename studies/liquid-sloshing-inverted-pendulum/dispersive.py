"""Independent quadrature-assembled nonhydrostatic free-surface integrator."""

import numpy as np

from model import G


class DispersiveTank:
    def __init__(self, hardware, modes):
        self.hw, self.modes, self.n = hardware, modes, modes+2
        a, w = np.polynomial.legendre.leggauss(max(50, 5*modes))
        self.nodes, self.weights = (a+1)/2, w/2
        self.sin, self.cos = self.basis(self.nodes)
        self.goal = np.zeros(2*self.n)
        self.start = self.goal.copy()
        self.start[1] = np.pi
        self.eye = np.eye(self.n)
        self.friction = (self.sin.T*self.weights)@self.sin*hardware.fluid_drag*hardware.fluid_mass

    def basis(self, s):
        k = np.arange(1, self.modes+1)*np.pi
        return np.sin(np.asarray(s)[:, None]*k), np.cos(np.asarray(s)[:, None]*k)*k/self.hw.width

    def surface(self, q, nodes=61):
        s = np.linspace(0., 1., nodes)
        phi, derivative = self.basis(s)
        return (self.hw.width*(s-.5)+phi@q[2:],
                self.hw.depth/(1+derivative@q[2:]))

    def center(self, q):
        return np.array([self.weights@self.sin@q[2:],
                         self.weights@(self.hw.depth/(1+self.cos@q[2:]))/2])

    def properties(self, state, drive):
        q, v = np.split(state, 2)
        hw, n = self.hw, self.n
        s, c = np.sin(q[1]), np.cos(q[1])
        omega = v[1]
        d = hw.depth
        m = hw.fluid_mass
        j = 1+self.cos@q[2:]
        dj = self.cos@v[2:]
        vx = self.eye[0]+hw.length*c*self.eye[1]
        vz = -hw.length*s*self.eye[1]
        jac_x = np.column_stack([np.tile(vx[:2], (len(j),1)), self.sin])
        jac_z1 = np.column_stack([np.zeros((len(j),2)), -d*self.cos/j[:, None]**2])
        moment_z1 = self.weights@jac_z1
        matrix = m*((jac_x.T*self.weights)@jac_x + np.outer(vz, vz)
                    + (np.outer(vz, moment_z1)+np.outer(moment_z1, vz))/2
                    + (jac_z1.T*self.weights)@jac_z1/3)
        matrix[:2,:2] += hw.dry_mass(q[1])
        bias_x = -hw.length*s*omega**2
        bias_z0 = G - hw.length*c*omega**2
        bias_z1 = 2*d*dj**2/j**3
        bias = m*(bias_x*(self.weights@jac_x) + (bias_z0+.5*self.weights@bias_z1)*vz
                  + .5*bias_z0*moment_z1 + (self.weights*bias_z1)@jac_z1/3)
        bias[0] -= hw.first_moment*s*omega**2
        bias[1] -= hw.first_moment*G*s
        damping = np.r_[hw.cart_drag*v[0], hw.pin_drag*omega, self.friction@v[2:]]
        acc = np.linalg.solve(matrix, drive*self.eye[0]-bias-damping)
        kinetic = .5*v@matrix@v
        grav = G*(hw.first_moment+m*hw.length)*(c+1) + .5*m*G*(self.weights@(d/j)-d)
        support = bias_z0+vz@acc
        hdd = bias_z1+jac_z1@acc
        ax = jac_x@acc+bias_x
        az = support+hdd/2
        results = {"wall_x_N": -float(m*(self.weights@ax)),
                   "tank_z_N": float(m*(self.weights@az))}
        _, shape = self.basis([0., 1.])
        wall_j = 1+shape@q[2:]
        wall_dj = shape@v[2:]
        wall_h = d/wall_j
        wall_hdd = 2*d*wall_dj**2/wall_j**3 - d*(shape@acc[2:])/wall_j**2
        results["base_pressure_Pa"] = float(hw.density*max(wall_h*(support+wall_hdd/2)))
        return acc, (kinetic, grav, v@damping, support, 0., matrix), results

    def outputs(self, state, force):
        return self.properties(state, force)[1]

    def rhs(self, state, force):
        return np.r_[state[self.n:], self.properties(state, force)[0]]
