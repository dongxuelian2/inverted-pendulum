"""Independent conservative Eulerian shallow-water and structure coupling."""

import numpy as np

from model import G


def minmod(a, b):
    return np.where(a*b > 0., np.sign(a)*np.minimum(abs(a), abs(b)), 0.)


class FiniteVolumeTank:
    def __init__(self, hardware, cells=100):
        self.hw, self.cells = hardware, cells
        self.dx = hardware.width/cells
        self.centers = (np.arange(cells)+.5)*self.dx-hardware.width/2
        self.edges = np.linspace(-hardware.width/2, hardware.width/2, cells+1)
        self.rho_b = hardware.density*hardware.breadth
        self.alpha = 3.2
        self.start = np.r_[0., np.pi, 0., 0., np.full(cells, hardware.depth), np.zeros(cells)]

    def contacts(self, h, momentum):
        u = momentum/h
        # Reflect both end velocities and extrapolate both end heights.
        extended_h = np.r_[h[0], h, h[-1]]
        extended_u = np.r_[-u[0], u, -u[-1]]
        dh = minmod(h-extended_h[:-2], extended_h[2:]-h)/2
        du = minmod(u-extended_u[:-2], extended_u[2:]-u)/2
        hc, hw = h-dh, h+dh
        uc, uw = u-du, u+du
        return np.r_[hc[0], hw], np.r_[-uc[0], uw], np.r_[hc, hw[-1]], np.r_[uc, -uw[-1]]

    def plant(self, q, dq, h, momentum, force, boundary):
        hw = self.hw
        theta, omega = q[1], dq[1]
        left_h, left_u, right_h, right_u = boundary
        lowering = -hw.length*np.cos(theta)*omega**2
        sliding = -hw.length*np.sin(theta)*omega**2
        j_x = np.array([1., hw.length*np.cos(theta)])
        j_z = np.array([0., -hw.length*np.sin(theta)])
        left, right = right_h[0], left_h[-1]
        ul, ur = right_u[0], left_u[-1]
        pressure_gain = self.rho_b*(right**2-left**2)/2
        dynamic_wall = self.rho_b*(right*ur**2-left*ul**2+self.alpha*(right*ur+left*ul))
        drag = hw.fluid_drag*self.rho_b*self.dx*sum(momentum)
        mobile = self.rho_b*self.dx*sum(h)
        vertical_coupling = pressure_gain*j_x-mobile*j_z
        matrix = hw.dry_mass(theta)-np.outer(vertical_coupling, j_z)
        p = hw.first_moment
        rhs = np.array([force-hw.cart_drag*dq[0]+p*np.sin(theta)*omega**2,
                        G*p*np.sin(theta)-hw.pin_drag*omega])
        rhs += j_x*(dynamic_wall+drag)+(G+lowering)*vertical_coupling
        acc = np.linalg.solve(matrix, rhs)
        ge = G+j_z@acc+lowering
        a_x = j_x@acc+sliding
        return acc, float(ge), float(a_x), float(pressure_gain*ge+dynamic_wall+drag)

    def rhs(self, state, force, diagnostics=False):
        n = self.cells
        q, dq, h, momentum = state[:2], state[2:4], state[4:4+n], state[4+n:4+2*n]
        boundary = self.contacts(h, momentum)
        acc, ge, a_x, load_x = self.plant(q, dq, h, momentum, force, boundary)
        hl, ul, hr, ur = boundary
        ml, mr = hl*ul, hr*ur
        flux_h = .5*(ml+mr-self.alpha*(hr-hl))
        flux_m = .5*(ml*ul+mr*ur+ge*.5*(hl**2+hr**2)-self.alpha*(mr-ml))
        forcing = h*a_x+self.hw.fluid_drag*momentum
        dh, dm = -np.diff(flux_h)/self.dx, -np.diff(flux_m)/self.dx-forcing
        result = np.r_[dq, acc, dh, dm]
        if not diagnostics:
            return result
        loss = (self.hw.cart_drag*dq[0]**2+self.hw.pin_drag*dq[1]**2
                +self.hw.fluid_drag*self.rho_b*self.dx*sum(momentum**2/h))
        pressure = self.hw.density*ge*np.array([hr[0], hl[-1]])
        return result, [ge, float(np.max(pressure)), load_x,
                        float(self.hw.fluid_mass*ge), float(loss)]

    def chart(self, state, modal):
        h = state[4:4+self.cells]
        speed = state[4+self.cells:]/h
        cdf = np.r_[0., np.cumsum(h)]/sum(h)
        samples = np.linspace(0., 1., 36)[1:-1]
        map_x = np.interp(samples, cdf, self.edges)
        map_v = np.interp(map_x, self.centers, speed, left=0., right=0.)
        a = (samples-.5)*self.hw.width
        sine, _ = modal.basis(samples)
        coeff = np.linalg.lstsq(sine, np.column_stack([map_x-a, map_v]), rcond=None)[0]
        return np.r_[state[:2], coeff[:, 0], state[2:4], coeff[:, 1]]

    def energy(self, state):
        q, dq = state[:2], state[2:4]
        h = state[4:4+self.cells]
        u = state[4+self.cells:]/h
        x, z = self.hw.anchor(*q)
        vx = dq[0]+self.hw.length*np.cos(q[1])*dq[1]
        vz = -self.hw.length*np.sin(q[1])*dq[1]
        load = self.rho_b*self.dx*sum(h*((vx+u)**2+vz*vz)/2 + G*h*(z+h/2))
        return .5*dq@self.hw.dry_mass(q[1])@dq+G*self.hw.first_moment*z/self.hw.length+load

    def momentum(self, state):
        q, dq = state[:2], state[2:4]
        h = state[4:4+self.cells]
        momentum = state[4+self.cells:]
        vx = dq[0]+self.hw.length*np.cos(q[1])*dq[1]
        return (self.hw.dry_mass(q[1])[0]@dq
                + self.rho_b*self.dx*sum(momentum+vx*h))

    def kick(self, state, impulse):
        q = state[:2]
        j_z = np.array([0., -self.hw.length*np.sin(q[1])])
        mass = self.hw.dry_mass(q[1])+self.hw.fluid_mass*np.outer(j_z, j_z)
        dv = np.linalg.solve(mass, [impulse, 0.])
        shift = dv[0]+self.hw.length*np.cos(q[1])*dv[1]
        result = state.copy()
        result[2:4] += dv
        result[4+self.cells:] -= state[4:4+self.cells]*shift
        return result
