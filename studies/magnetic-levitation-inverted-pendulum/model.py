"""Six-DoF rigid rod actuated by fixed circular coils and three body magnets."""

from dataclasses import dataclass
import numpy as np

MU0_OVER_4PI = 1e-7
G = np.array([0., 0., -9.81])
MASS = .028
INERTIA = np.diag([4.1e-5, 4.1e-5, 1.9e-6])
INVERSE_INERTIA = np.linalg.inv(INERTIA)
MAGNET_POSITIONS = np.array([[0., 0., -.04], [0., 0., 0.], [0., 0., .04]])
MAGNET_MOMENTS = np.array([[.45, 0., 0.], [0., 0., .31], [0., .45, 0.]])
CURRENT_LIMIT = 7.
VOLTAGE_LIMIT = 28.
RESISTANCE = 1.75
INDUCTANCE = .012
HEAT_CAPACITY = 26.
THERMAL_CONDUCTANCE = .38
AMBIENT = 23.
TEMPERATURE_LIMIT = 80.
BUS_POWER_LIMIT = 400.


def rotation(quaternion):
    q = quaternion/np.linalg.norm(quaternion)
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def quat_rate(quat, velocity):
    s, v = quat[0], quat[1:]
    return .5*np.r_[-v@velocity, s*velocity+np.cross(v, velocity)]


def quat_error(q, desired):
    # Vector part of current times desired-conjugate, expressed in world axes.
    return (desired[0]*q[1:] - q[0]*desired[1:] - np.cross(q[1:], desired[1:]))


@dataclass(frozen=True)
class CoilArray:
    radius: float = .018
    turns: int = 340
    ring_radius: float = .041
    count_per_ring: int = 6
    heights: tuple = (-.055, .0, .055)
    tilts: tuple = (.33, -.20, .33)

    def quadrature(self, size, winding=False):
        azimuth = np.arange(self.count_per_ring)*2*np.pi/self.count_per_ring
        centers, normals = [], []
        for i, (height, tilt) in enumerate(zip(self.heights, self.tilts)):
            phi = azimuth+i*np.pi/self.count_per_ring
            radial = np.c_[np.cos(phi), np.sin(phi), np.zeros_like(phi)]
            centers.extend(self.ring_radius*radial+np.array([0., 0., height]))
            tangent = np.c_[-np.sin(phi), np.cos(phi), np.zeros_like(phi)]
            normal = -radial + (.32*np.cos(2*phi))[:, None]*tangent
            normal[:, 2] = tilt
            normals.extend(normal/np.linalg.norm(normal, axis=1)[:, None])
        centers, normals = np.array(centers), np.array(normals)
        e = np.cross(normals, [0., 0., 1.])
        e /= np.linalg.norm(e, axis=1)[:, None]
        b = np.cross(normals, e)
        angles = (np.arange(size)+.5)*2*np.pi/size
        cosine, sine = np.cos(angles)[None, :, None], np.sin(angles)[None, :, None]
        path = centers[:, None] + self.radius*(cosine*e[:, None]+sine*b[:, None])
        tangent = self.radius*2*np.pi/size*(-sine*e[:, None]+cosine*b[:, None])
        if winding:
            # Tensor product midpoint integration of the rectangular winding.
            radial = cosine*e[:, None]+sine*b[:, None]
            offsets = np.array([-1., 0., 1.])*.003
            wires = [path+dr*radial+dz*normals[:, None] for dr in offsets for dz in offsets]
            tangents = [tangent*(1+dr/self.radius)/len(wires)
                        for dr in offsets for dz in offsets]
            path = np.concatenate(wires, axis=1)
            tangent = np.concatenate(tangents, axis=1)
        return CoilField(centers, normals, path, tangent, self.turns, self.radius)


@dataclass(frozen=True)
class CoilField:
    centers: np.ndarray
    normals: np.ndarray
    path: np.ndarray
    tangent: np.ndarray
    turns: int
    radius: float

    def field(self, position):
        """Field vectors per ampere from midpoint circular filament quadrature."""
        origin = np.asarray(position).reshape(-1, 3)
        rel = origin[:, None, None, :]-self.path
        inverse = np.linalg.norm(rel, axis=-1)**-3
        return MU0_OVER_4PI*self.turns*np.sum(np.cross(self.tangent, rel)*inverse[..., None], axis=2)

    def wrench(self, position, quaternion):
        transformation = rotation(quaternion)
        arms = MAGNET_POSITIONS@transformation.T
        moments = MAGNET_MOMENTS@transformation.T
        relative = position + arms[:, None, None, :] - self.path
        d2 = np.sum(relative**2, axis=-1)
        inv3 = d2**-1.5
        cross = np.cross(self.tangent, relative)
        b = np.sum(cross*inv3[..., None], axis=2)
        # Gradient of m dot (dl cross r) / |r|^3, with m held fixed.
        dnumerator = np.cross(moments[:, None, None, :], self.tangent)
        numerator = np.sum(cross*moments[:, None, None, :], axis=-1)
        force = np.sum(dnumerator*inv3[..., None]
                       - 3*numerator[..., None]*inv3[..., None]*relative/d2[..., None],
                       axis=2)
        torque = np.cross(moments[:, None, :], b)+np.cross(arms[:, None, :], force)
        return MU0_OVER_4PI*self.turns*np.r_[force.sum(axis=0).T, torque.sum(axis=0).T]

    def wrench_from_energy(self, position, quaternion, epsilon=2e-6):
        """Independent translation and rotation differences of magnetic coenergy."""
        from scipy.spatial.transform import Rotation
        matrix = rotation(quaternion)

        def coenergy(p, r):
            return np.einsum("mci,mi->c", self.field(p+MAGNET_POSITIONS@r.T),
                             MAGNET_MOMENTS@r.T)

        columns = []
        for axis in np.eye(3):
            columns.append((coenergy(position+axis*epsilon, matrix)
                            -coenergy(position-axis*epsilon, matrix))/(2*epsilon))
        for axis in np.eye(3):
            plus = Rotation.from_rotvec(axis*epsilon).as_matrix()@matrix
            minus = Rotation.from_rotvec(-axis*epsilon).as_matrix()@matrix
            columns.append((coenergy(position, plus)-coenergy(position, minus))/(2*epsilon))
        return np.array(columns)


def initial_state(coils, position, quaternion, current=None):
    return np.r_[position, np.zeros(3), quaternion, np.zeros(3),
                 np.zeros(coils) if current is None else current, np.full(coils, AMBIENT)]


def dynamics(state, voltage, field):
    p, v, q, omega = state[:3], state[3:6], state[6:10], state[10:13]
    n = len(voltage)
    current, temp = state[13:13+n], state[13+n:]
    pose = rotation(q)
    force, torque = (field.wrench(p, q)@current).reshape(2, 3)
    acceleration = G + force/MASS
    angular = INVERSE_INERTIA@(pose.T@torque-np.cross(omega, INERTIA@omega))
    resist = RESISTANCE*(1+.00393*(temp-AMBIENT))
    heat = resist*current**2
    didt = (voltage-resist*current)/INDUCTANCE
    dtemp = (heat-THERMAL_CONDUCTANCE*(temp-AMBIENT))/HEAT_CAPACITY
    return np.r_[v, acceleration, quat_rate(q, omega), angular, didt, dtemp]
