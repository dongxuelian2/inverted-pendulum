"""Ballistic rods and momentum exchange with a finite-inertia five-axis gripper."""
import numpy as np
from scipy.spatial.transform import Rotation

MASS, INERTIA, LENGTH = .24, .24*.50**2/12, .50
HEAD_MASS, HEAD_INERTIA = .68, .046
G = np.array([0., 0., -9.81])
VERTICAL = np.array([0., 0., 1.])


def flight(position, velocity, direction, angular, duration):
    """Torque-free symmetric rod with a transverse angular velocity."""
    r = position + duration*velocity + .5*duration**2*G
    v = velocity + duration*G
    n = Rotation.from_rotvec(duration*angular).apply(direction)
    return r, v, n, angular


def catch(position, velocity, direction, spin, hand, hand_velocity, hand_direction,
          hand_spin, axis):
    """Plastic weld reduced to the transverse spin axis of the shot."""
    lever = -LENGTH/2*direction
    lever_jac = np.cross(axis, lever)
    gap = np.linalg.norm(position+lever-hand)
    angle = np.arccos(np.clip(direction@hand_direction, -1., 1.))
    mismatch = velocity + lever_jac*spin - hand_velocity
    if gap > .018 or angle > .045 or np.linalg.norm(mismatch) > 1.3 or abs(spin-hand_spin) > 2.:
        return None
    inertia = np.diag([MASS, MASS, MASS, INERTIA,
                       HEAD_MASS, HEAD_MASS, HEAD_MASS, HEAD_INERTIA])
    jac = np.block([[np.eye(3), lever_jac[:, None], -np.eye(3), np.zeros((3, 1))],
                    [np.zeros((1, 3)), np.ones((1, 1)), np.zeros((1, 3)), -np.ones((1, 1))]])
    before = np.r_[velocity, spin, hand_velocity, hand_spin]
    mobility = np.linalg.solve(inertia, jac.T)
    impulse = -np.linalg.solve(jac@mobility, jac@before)
    if np.linalg.norm(impulse[:3]) > .22 or abs(impulse[3]) > .025:
        return None
    after = before + mobility@impulse
    loss = .5*(before@inertia@before-after@inertia@after)
    return after[:3], after[3], impulse, loss, float(np.linalg.norm(jac@after))


def direction(axis, angle):
    return Rotation.from_rotvec(angle*axis).apply(VERTICAL)


def grasp_load(axis, position, velocity, accel):
    theta, omega, alpha = position[-1], velocity[-1], accel[-1]
    n = direction(axis, theta)
    tangent = np.cross(axis, n)
    lever = -LENGTH/2*n
    hand = position[:3]+lever
    hand_speed = velocity[:3]-LENGTH/2*omega*tangent
    hand_acceleration = accel[:3]-LENGTH/2*(alpha*tangent-omega**2*n)
    grip_force = MASS*(accel[:3]-G)
    grip_torque = INERTIA*alpha-axis@np.cross(lever, grip_force)
    motor_force = grip_force + HEAD_MASS*(hand_acceleration-G)
    motor_torque = grip_torque + HEAD_INERTIA*alpha
    power = np.r_[motor_force*hand_speed, motor_torque*omega]
    return hand, motor_force, motor_torque, power


def empty_head_load(policy, t):
    position, velocity, acceleration = policy(t), policy(t, nu=1), policy(t, nu=2)
    force = HEAD_MASS*(acceleration[:3]-G)
    torque = HEAD_INERTIA*acceleration[3]
    power = np.r_[force*velocity[:3], torque*velocity[3]]
    return position[:3], force, torque, power, velocity


def segment_clearance(p, n, q, m):
    """Exact segment distance by interior and four boundary candidates."""
    relative = p-q
    limit = LENGTH/2
    a = np.column_stack((n, -m))
    st = np.linalg.lstsq(a, -relative, rcond=None)[0]
    candidates = [np.linalg.norm(relative+a@st)] if np.max(np.abs(st)) <= limit else []
    for boundary in (-limit, limit):
        for fixed in range(2):
            free = 1-fixed
            residual = relative+boundary*a[:, fixed]
            value = np.clip(-residual@a[:, free], -limit, limit)
            candidates.append(np.linalg.norm(residual+value*a[:, free]))
    return min(candidates)


def rod_collision(first, second, contact, normal, restitution=.27, friction=.31):
    """Impulse between two freely moving rod capsules at a common contact point."""
    def cross_matrix(x):
        a, b, c = x
        return np.array([[0., -c, b], [c, 0., -a], [-b, a, 0.]])

    def inertia_inverse(direction):
        along = np.outer(direction, direction)
        return (np.eye(3)-along)/INERTIA+along/(.5*MASS*.012**2)

    mobilities, slips = [], []
    for position, direction, velocity, angular in (first, second):
        lever = contact-position
        cross = cross_matrix(lever)
        mobilities.append((np.eye(3)/MASS-cross@inertia_inverse(direction)@cross))
        slips.append(velocity+np.cross(angular, lever))
    effective = mobilities[0]+mobilities[1]
    pre = slips[0]-slips[1]
    entering = float(pre@normal)
    if entering >= 0.:
        return np.zeros(3)
    impulse = np.linalg.solve(effective, -pre-restitution*entering*normal)
    compressive = impulse@normal
    if compressive > 0. and np.linalg.norm(impulse-compressive*normal) <= friction*compressive:
        return impulse
    tangent = pre-entering*normal
    sliding = normal-friction*tangent/max(1e-12, np.linalg.norm(tangent))
    scale = -(1+restitution)*entering/max(1e-12, normal@effective@sliding)
    impulse = scale*sliding
    if impulse@pre+.5*impulse@effective@impulse > 0.:
        impulse = -(1+restitution)*entering/(normal@effective@normal)*normal
    return impulse
