"""Spherical rolling contact with internal motor torques and Coulomb slip."""
import numpy as np
from scipy.spatial.transform import Rotation

RADIUS, BALL_MASS, UPPER_MASS, ARM = .235, 2.10, 3.05, .47
BALL_I, UPPER_I = .4*BALL_MASS*RADIUS**2, .18
GRAVITY = np.array([0., 0., -9.81])
AZIMUTH = np.arange(3)*2*np.pi/3
MOTOR_AXES = np.array([.90*np.cos(AZIMUTH), .90*np.sin(AZIMUTH), np.full(3, np.sqrt(.19))])
MOTOR_LIMIT = 4.2


def skew(x):
    a, b, c = x
    return np.array([[0., -c, b], [c, 0., -a], [-b, a, 0.]])


def quaternion_rate(q, r):
    return .5*np.r_[q[3]*r+np.cross(r, q[:3]), -r@q[:3]]


class Terrain:
    def __init__(self, curved, slippery=False):
        self.curved, self.slippery = curved, slippery

    def elevation(self, p):
        x, y = np.asarray(p).T
        return (.083*np.sin(1.25*x) + .042*np.sin(1.25*y+.68*x)
                + .037*np.sin(1.65*x-.9*y)) if self.curved else np.zeros_like(x)

    def geometry(self, p):
        x, y = p
        angle = np.array([1.25*x, 1.25*y+.68*x, 1.65*x-.9*y])
        vectors = np.array([[1.25, 0.], [.68, 1.25], [1.65, -.9]])
        amplitude = self.curved*np.array([.083, .042, .037])
        slope = (amplitude*np.cos(angle))@vectors
        curvature = -(vectors.T*(amplitude*np.sin(angle)))@vectors
        normal = np.r_[-slope, 1.]
        denominator = np.linalg.norm(normal)
        normal /= denominator
        dn = (np.eye(3)-np.outer(normal, normal))@np.vstack((-curvature, np.zeros((1, 2))))/denominator
        tangent = np.vstack((np.eye(2), slope))
        center = np.r_[p, self.elevation(p)] + RADIUS*normal
        jacobian = tangent+RADIUS*dn
        ex = tangent[:, 0]/np.linalg.norm(tangent[:, 0])
        basis = np.column_stack((ex, np.cross(normal, ex)))
        contact = basis.T @ np.column_stack((jacobian, RADIUS*skew(normal), np.zeros((3, 3))))
        return center, jacobian, normal, basis, contact

    def friction(self, p):
        if self.slippery:
            return .66-.643*np.exp(-((p[0]-.70)/.20)**2-((p[1]-.67)/.58)**2)
        return .66


def mechanical(pose, velocity, terrain):
    p, q = pose[:2], pose[6:10]
    position, jac, normal, basis, c = terrain.geometry(p)
    ux, body_spin = velocity[:2], velocity[5:]
    rotation = Rotation.from_quat(q).as_matrix()
    arm = ARM*rotation[:, 2]
    body_jacobian = np.column_stack((jac, np.zeros((3, 3)), -skew(arm)))
    eps = 1e-5
    plus, minus = terrain.geometry(p+eps*ux), terrain.geometry(p-eps*ux)
    curvature = (plus[1]-minus[1])@ux/(2*eps)
    c_rate_v = (plus[4]-minus[4])@velocity/(2*eps)
    arm_curvature = np.cross(body_spin, np.cross(body_spin, arm))
    mass = np.diag(np.r_[0., 0., np.full(3, BALL_I), np.full(3, UPPER_I)])
    mass[:2, :2] += BALL_MASS*jac.T@jac
    mass += UPPER_MASS*body_jacobian.T@body_jacobian
    gravity = np.r_[BALL_MASS*jac.T@(GRAVITY-curvature), np.zeros(6)]
    gravity += UPPER_MASS*body_jacobian.T@(GRAVITY-curvature-arm_curvature)
    mapping = rotation@MOTOR_AXES
    mapping = np.vstack((np.zeros((2, 3)), mapping, -mapping))
    return (mass, gravity, mapping, c, c_rate_v, normal, basis, jac, curvature, arm,
            arm_curvature, position)


def solve(pose, v, command, terrain, contact_model="schur"):
    m, gravity, mapping, c, cdot, n, basis, j, curvature, arm, ac, r = mechanical(pose, v, terrain)
    drag = np.r_[.12*v[:2], .009*v[2:5], .025*v[5:]]
    total = gravity+mapping@command-drag
    inverse = np.linalg.solve(m, np.column_stack((total, c.T)))
    free, response = inverse[:, 0], inverse[:, 1:]
    if contact_model == "kkt":
        equations = np.block([[m, -c.T], [c, np.zeros((2, 2))]])
        reaction = np.linalg.solve(equations, np.r_[total, -cdot])[-2:]
    else:
        reaction = np.linalg.solve(c@response, -cdot-c@free)
    def normal_force(a):
        common = (BALL_MASS+UPPER_MASS)*(j@a[:2]+curvature-GRAVITY)
        upper = UPPER_MASS*(ac-skew(arm)@a[5:])
        return float(n@(common+upper))

    slip = c@v
    a = free+response@reaction
    normal = normal_force(a)
    mu = terrain.friction(pose[:2])
    if contact_model == "compliant":
        # Independently regularized tangential contact with no velocity projection.
        demand = -1750.*slip
    else:
        # Cone-projected stiction with a continuous velocity regularization
        # outside the exact no-slip manifold.
        demand = reaction-430.*slip
    if contact_model == "compliant" or np.linalg.norm(demand-reaction) > 1e-8 or np.linalg.norm(reaction) > mu*normal:
        magnitude = np.linalg.norm(demand)
        unit = demand/max(magnitude, 1e-12)
        free_normal = normal_force(free)
        sensitivity = normal_force(free+response@unit)-free_normal
        bound = mu*max(0., free_normal)/max(.05, 1.-mu*sensitivity)
        reaction = unit*min(magnitude, bound)
        a = free+response@reaction
        normal = normal_force(a)
    energy = .5*v@m@v - GRAVITY@((BALL_MASS+UPPER_MASS)*r + UPPER_MASS*arm)
    return (a, energy, float(drag@v), slip, reaction, normal, float(mu), mapping, r, arm, basis)
