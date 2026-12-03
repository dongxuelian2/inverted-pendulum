"""Volume-preserving free surface on a translating parallelogram tank support."""

from dataclasses import dataclass
import casadi as ca
import numpy as np

G = 9.81
FORCE_LIMIT = 28.
POWER_LIMIT = 48.


@dataclass(frozen=True)
class Hardware:
    cart: float = .90
    rods: float = .30
    ballast_mass: float = .68
    ballast_inertia: float = .102
    tank: float = .12
    length: float = .54
    width: float = .40
    breadth: float = .020
    depth: float = .044
    height: float = .088
    density: float = 998.
    cart_drag: float = .12
    pin_drag: float = .012
    fluid_drag: float = .55

    @property
    def fluid_mass(self):
        return self.width*self.breadth*self.depth*self.density

    @property
    def first_moment(self):
        return self.length*(self.rods/2+self.tank)

    def dry_mass(self, angle):
        return np.array([[self.cart+self.rods+self.tank+self.ballast_mass, self.first_moment*np.cos(angle)],
                         [self.first_moment*np.cos(angle),
                          self.length**2*(self.rods/3+self.tank)+self.ballast_inertia]])

    def anchor(self, x, angle):
        return np.array([x+self.length*np.sin(angle), self.length*np.cos(angle)])


class ModalTank:
    def __init__(self, hardware=Hardware(), modes=3, vertical_kinetic=False, linear_surface=False):
        self.hw, self.modes = hardware, modes
        self.n = n = 2+modes
        self.vertical_kinetic = vertical_kinetic
        q = ca.SX.sym("q", n)
        v = ca.SX.sym("v", n)
        force = ca.SX.sym("force")
        theta, speed = q[1], v[1]
        m, length, xdot = hardware.fluid_mass, hardware.length, v[0]
        h, w = hardware.depth, hardware.width
        d_x = xdot+length*ca.cos(theta)*speed
        d_z = -length*ca.sin(theta)*speed
        dry = ((hardware.cart+hardware.rods+hardware.tank+hardware.ballast_mass)*xdot**2
               + 2*hardware.first_moment*ca.cos(theta)*xdot*speed
               + (length**2*(hardware.rods/3+hardware.tank)+hardware.ballast_inertia)*speed**2)/2
        kinetic = dry
        potential = G*(hardware.first_moment+m*length)*(ca.cos(theta)+1)
        loss = hardware.cart_drag*xdot**2+hardware.pin_drag*speed**2
        if modes:
            nodes, weights = np.polynomial.legendre.leggauss(max(22, 4*modes))
            s = (1+nodes)/2
            a = w*nodes/2
            sine, derivative = self.basis(s)
            self.nodes = a
            self.weights = weights/2
            relative = ca.DM(sine)@v[2:]
            jac = 1+ca.DM(derivative)@q[2:]
            jac_speed = ca.DM(derivative)@v[2:]
            height = h/jac if not linear_surface else h*(1+(jac-1)**2)
            weights = ca.DM(self.weights)
            horizontal = ca.dot(weights, (d_x+relative)**2)
            vertical = d_z**2
            if vertical_kinetic:
                surface_speed = -height*jac_speed/jac
                vertical += ca.dot(weights, d_z*surface_speed+surface_speed**2/3)
            kinetic += m*(horizontal+vertical)/2
            fluid = m*G*ca.dot(weights, height)/2
            potential += fluid-m*G*h/2
            loss += hardware.fluid_drag*m*ca.dot(weights, relative**2)
        else:
            kinetic += m*(d_x**2+d_z**2)/2
            fluid = 0.*theta
        c = ca.jacobian(ca.gradient(kinetic, v), q)@v-ca.gradient(kinetic, q)
        matrix = ca.hessian(kinetic, v)[0]
        drive = ca.SX.zeros(n)
        drive[0] = force
        accel = ca.solve(matrix, drive-c-ca.gradient(potential, q)-.5*ca.gradient(loss, v))
        state = ca.vertcat(q, v)
        rhs = ca.vertcat(v, accel)
        support = G-length*(ca.cos(theta)*speed**2+ca.sin(theta)*accel[1])
        self.f = ca.Function("sloshing_rhs", [state, force], [rhs])
        self.outputs = ca.Function("sloshing_outputs", [state, force],
                                   [kinetic, potential, loss, support, fluid, matrix])
        self.jac = ca.Function("sloshing_jacobian", [state, force],
                               [ca.jacobian(rhs, state), ca.jacobian(rhs, force)])
        self.goal = np.zeros(2*n)
        self.start = np.zeros(2*n)
        self.start[1] = np.pi

    def basis(self, s):
        k = np.arange(1, self.modes+1)*np.pi
        return np.sin(np.asarray(s)[:, None]*k), np.cos(np.asarray(s)[:, None]*k)*k/self.hw.width

    def surface(self, q, nodes=61):
        s = np.linspace(0., 1., nodes)
        sine, derivative = self.basis(s)
        return (self.hw.width*(s-.5)+sine@q[2:],
                self.hw.depth/(1+derivative@q[2:]))

    def center(self, q):
        if not self.modes:
            return np.array([0., self.hw.depth/2])
        sine, derivative = self.basis(self.nodes/self.hw.width+.5)
        return np.array([self.weights@sine@q[2:],
                         self.weights@(self.hw.depth/(1+derivative@q[2:]))/2])

    def rhs(self, z, f):
        return np.asarray(self.f(z, f)).ravel()
