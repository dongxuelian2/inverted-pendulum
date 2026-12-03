"""Six hull DOFs, two relative tilt coordinates and reciprocal wave-body coupling."""
import numpy as np

MASS, BOB, ARM = 18., 1.45, .63
HULL_I = np.array([3.10, 3.85, 5.2])
ADDED = np.array([4.5, 5.0, 12., .75, .90, .65])
RESTORE = np.array([8.5, 8.5, 165., 34., 37., 6.])
DRAG = np.array([6., 6., 17., 3.4, 3.5, 4., .075, .075])
MEMORY_COUPLING = np.array([4., 4., 16., 7.5, 8., 3.0])
MEMORY_RATE = np.array([2.3, 2.3, 3.8, 2.7, 2.5, 2.2])
G = 9.81

POSITIONS = np.array([[0., -.58, 0.], [0., .58, 0.], [.68, 0., 0.], [-.68, 0., 0.],
                      [-.68, -.58, 0.], [-.68, .58, 0.], [.68, -.58, 0.], [.68, .58, 0.]])
DIRECTIONS = np.eye(3)[[0, 0, 1, 1, 2, 2, 2, 2]]


def rotx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def kinematics(q):
    rx, ry, rz = rotx(q[3]), roty(q[4]), rotz(q[5])
    rotation = rz@ry@rx
    axes = np.column_stack(((rz@ry)[:, 0], rz[:, 1], [0., 0., 1.]))
    a, b = q[6:]
    ca, cb, sa, sb = np.cos(a), np.cos(b), np.sin(a), np.sin(b)
    relative = [.0+ARM*sa*cb, ARM*sb, .28+ARM*ca*cb]
    lever = rotation@relative
    derivatives = ARM*np.array([[ca*cb, -sa*sb], [0., cb], [-sa*cb, -ca*sb]])
    jac = np.column_stack((np.eye(3), np.cross(axes.T, lever).T, rotation@derivatives))
    return rotation, axes, q[:3]+lever, jac


def actuator_map(q, rotation=None, axes=None):
    if rotation is None:
        rotation, axes = kinematics(q)[:2]
    thrust = rotation@DIRECTIONS.T
    moment = np.cross(POSITIONS, DIRECTIONS) @ rotation.T
    warp = np.vstack((thrust, axes.T@moment.T))
    mapping = np.zeros((8, 10))
    mapping[:6, :8] = warp
    mapping[6:, 8:] = np.eye(2)
    return mapping


def mechanical(q, v):
    rotation, axes, bob, jac = kinematics(q)
    epsilon = 1e-5
    r0, o0, _, j0 = kinematics(q-epsilon*v)
    r1, o1, _, j1 = kinematics(q+epsilon*v)
    curvature = (j1-j0) @ v/(2*epsilon)
    angular = axes @ v[3:6]
    spin_curvature = (o1-o0) @ v[3:6]/(2*epsilon)
    hull_i = (rotation*HULL_I)@rotation.T
    mass = np.diag(np.r_[MASS+ADDED[:3], ADDED[3:], .0, .0]) + BOB*jac.T@jac
    mass[3:6, 3:6] += axes.T@hull_i@axes
    passive = -BOB*jac.T@(curvature+[0., 0., G])
    passive[:6] -= RESTORE*q[:6]
    passive[2] += BOB*G
    passive[3:6] -= axes.T@(hull_i@spin_curvature+np.cross(angular, hull_i@angular))
    energy = (.5*v@mass@v + BOB*G*(bob[2]-q[2]) + .5*RESTORE@(q[:6]**2))
    return mass, passive, energy, actuator_map(q, rotation, axes)


class Seas:
    def __init__(self, kind):
        rng = np.random.default_rng(1215)
        if kind == "regular":
            self.frequency, self.heading, self.amplitude, self.phase = (
                np.array([1.96]), np.array([.67]), np.array([.064]), np.array([0.]))
        else:
            self.frequency = np.linspace(.81, 3.42, 8)
            self.heading = rng.uniform(-np.pi, np.pi, 8)
            self.amplitude = (.11 if kind == "extreme" else .057)*np.exp(
                -((self.frequency-2.05)/.87)**2)/np.sqrt(2)
            self.phase = rng.uniform(-np.pi, np.pi, 8)
        self.horizontal = np.array([np.cos(self.heading), np.sin(self.heading)])

    def elevation(self, t, xy):
        xy = np.asarray(xy)
        phase = (self.frequency*t+self.phase)[..., None] - (
            self.frequency**2/G)[:, None]*(self.horizontal.T@xy.T)
        return self.amplitude@np.cos(phase)

    def load(self, t, q, strength=1.):
        phase = self.frequency*t+self.phase - (
            self.frequency**2/G)*(self.horizontal.T@q[:2])
        height = self.amplitude*np.cos(phase)
        gradient = self.horizontal@(self.amplitude*(self.frequency**2/G)*np.sin(phase))
        acceleration = self.horizontal@(self.amplitude*self.frequency**2*np.sin(phase))
        return strength*np.r_[MASS*.85*acceleration, 148*height.sum(),
                              -28.*gradient[1], 29.*gradient[0], .5*(gradient[0]-gradient[1]),
                              .0, .0]
