"""Extensible three-dimensional cable with an internally moving point support."""
import numpy as np

SPAN, EA, DENSITY = 5., 2600., .27
TROLLEY, BOB, ARM = .56, .29, .46
G = np.array([0., 0., -9.81])
DRAG = .13


def shape(s, h):
    k = int(np.floor(s/h))
    f = s/h-k
    indices = np.arange(k-1, k+3)
    basis = np.array([(1-f)**3, 4-6*f*f+3*f**3,
                      1+3*f+3*f*f-3*f**3, f**3])/6
    first = np.array([-3*(1-f)**2, -12*f+9*f*f, 3+6*f-9*f*f, 3*f*f])/(6*h)
    second = np.array([1-f, -2+3*f, 1-3*f, f])/h**2
    return indices, basis, first, second


def orientation(angles, rates):
    a, b = angles
    ca, cb, sa, sb = np.cos(a), np.cos(b), np.sin(a), np.sin(b)
    n = ARM*np.array([sa*cb, sb, ca*cb])
    jac = ARM*np.array([[ca*cb, -sa*sb], [0., cb], [-sa*cb, -ca*sb]])
    ab = ARM*np.array([-ca*sb, 0., sa*sb])
    aa = np.array([-n[0], 0., -n[2]])
    return n, jac, aa*rates[0]**2+2*ab*np.prod(rates)-n*rates[1]**2


class Cable:
    def __init__(self, elements, preload=.017):
        self.elements = elements
        self.h = SPAN/elements
        self.rest = self.h/(1+preload)
        self.linear_mass = DENSITY*self.rest
        self.qsize = 3*(elements-1)+3
        self.node_mass = np.full(elements+1, self.linear_mass)
        self.node_mass[[0, -1]] *= .5

    def nodes(self, q, v, boundary):
        d, w, a = boundary
        r = np.vstack(([-d, 0., 0.], q[:-3].reshape(-1, 3), [SPAN+d, 0., 0.]))
        u = np.vstack(([-w, 0., 0.], v[:-3].reshape(-1, 3), [w, 0., 0.]))
        return r, u, np.array([[-a, 0., 0.], [a, 0., 0.]])

    def assemble(self, q, v, act, boundary, diagnostics=False):
        r, u, boundary_acceleration = self.nodes(q, v, boundary)
        displacement = np.diff(r, axis=0)
        distance = np.linalg.norm(displacement, axis=1)
        direction = displacement/distance[:, None]
        stretch = distance/self.rest-1
        rate = (np.diff(u, axis=0)*direction).sum(axis=1)
        tension = np.maximum(0., EA*stretch)
        viscous = np.maximum(-tension, 1.7*rate) * (stretch > 0.)
        edge_force = (tension+viscous)[:, None]*direction
        node_force = self.node_mass[:, None]*G - DRAG*self.node_mass[:, None]*u
        node_force[:-1] += edge_force
        node_force[1:] -= edge_force
        i, b, db, ddb = shape(q[-3], self.h)
        support = b@r[i]
        tangent = db@r[i]
        support_speed = b@u[i]+tangent*v[-3]
        curvature = 2*(db@u[i])*v[-3]+(ddb@r[i])*v[-3]**2
        lift = np.zeros((3, self.qsize))
        for node, weight in zip(i, b):
            if 0 < node < self.elements:
                lift[:, 3*(node-1):3*node] = weight*np.eye(3)
            else:
                curvature += weight*boundary_acceleration[int(node != 0)]
        lift[:, -3] = tangent
        arm, angular, arm_curvature = orientation(q[-2:], v[-2:])
        bob_jacobian = lift.copy()
        bob_jacobian[:, -2:] = angular
        mass = np.diag(np.r_[np.repeat(self.linear_mass, 3*(self.elements-1)), 0., 0., 0.])
        mass += TROLLEY*lift.T@lift + BOB*bob_jacobian.T@bob_jacobian
        force = np.r_[node_force[1:-1].ravel(), act]
        force += TROLLEY*lift.T@(G-curvature) + BOB*bob_jacobian.T@(G-curvature-arm_curvature)
        if not diagnostics:
            return mass, force
        a = np.linalg.solve(mass, force)
        reaction = (TROLLEY*(lift@a+curvature-G)
                    + BOB*(bob_jacobian@a+curvature+arm_curvature-G))
        for node, weight in zip(i, b):
            node_force[node] -= weight*reaction
        anchor_force = self.node_mass[[0, -1], None]*boundary_acceleration-node_force[[0, -1]]
        bob_v = support_speed+angular@v[-2:]
        loss = DRAG*np.sum(self.node_mass[:, None]*u**2)+viscous@rate
        energy = (.5*np.sum(self.node_mass[:, None]*u**2)
                  + .5*(TROLLEY*(support_speed@support_speed)+BOB*(bob_v@bob_v))
                  - self.node_mass@(r@G)-(TROLLEY*support+BOB*(support+arm))@G
                  + .5*EA*self.rest*(np.maximum(0., stretch)@np.maximum(0., stretch)))
        tangent_length = np.linalg.norm(tangent)
        total_normal = np.linalg.norm(reaction - tangent*(reaction@tangent)/tangent_length**2)
        return a, r, support, support+arm, tension+viscous, stretch, energy, loss, anchor_force, total_normal
