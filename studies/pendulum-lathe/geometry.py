"""Spatial joint charts, point Jacobians, and configuration geometry in SI units."""

import numpy as np
from numba import njit

HEAD, TAIL, FRONT, REAR, LOADER, CHANGER, REST = range(7)
MODULES = ("Headstock", "Tailstock", "Front tool", "Rear tool", "Loader", "Tool exchanger", "Steady rest")
COUNT = len(MODULES)
RIGID_BASE = (HEAD, TAIL, FRONT, REAR, REST)
ARM = 6
WORK = COUNT * ARM
NQ = WORK + 10
GRAVITY = 9.81
LOWER = .59
UPPER = .61
LENGTH = .72
HEIGHT = 1.20
RADIUS = .073
DENSITY = 1180.
AXES = np.eye(3)
ANCHORS = np.array([
    [-.36, 0., 0.], [.36, 0., 0.], [-.08, -.51, 0.], [.08, .51, 0.],
    [0., -.81, 0.], [.57, .87, 0.], [.11, .21, 0.],
])
# One point on each station's wrist fixes its tool edge or contact-center location.
OFFSETS = np.array([
    [0., 0., 0.], [0., 0., 0.], [0., .155, 0.], [0., -.155, 0.],
    [0., 0., .120], [-.17, -.055, .018], [0., -.045, .035],
])
PAIRS = np.array([[0, 2], [0, 3], [1, 2], [1, 3], [2, 4], [3, 5], [1, 6], [0, 6]])
ARM_MASS = np.array([
    [2.0, .95, .52, 3.8, .84], [2.0, .95, .52, 2.9, .40],
    [2.2, 1.1, .60, 2.4, .48], [2.2, 1.1, .60, 2.4, .48],
    [2.3, 1.2, .63, 2.9, .59], [1.8, .9, .48, 2.1, .51],
    [2.1, 1.0, .48, 2.2, .31],
])
CAP = np.tile(np.array([235., 235., 115., 115., 345., 17.]), (COUNT, 1))
CAP[HEAD, 5] = 9.
CAP[TAIL, 5] = 0.
CAP[LOADER, 5] = 0.
CAP[REST, 5] = 12.
ROTOR_POLAR = np.array([.0095,.006,.021,.021,.098,.021,.021])
MOTOR_INERTIA = np.array([.074, .083, .043, .045, .40, .001])
JOINT_DRAG = np.array([.48, .50, .30, .30, 1.65, .006])


@njit(cache=True)
def cross(a, b):
    return np.array([a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]])


@njit(cache=True)
def rotation(angle, axis):
    c, s = np.cos(angle), np.sin(angle)
    matrix = np.eye(3)
    i, j = (axis + 1) % 3, (axis + 2) % 3
    matrix[i, i], matrix[i, j] = c, -s
    matrix[j, i], matrix[j, j] = s, c
    return matrix


@njit(cache=True)
def rotate(frame, angular, bias, q, v, index, axis):
    """Append a revolute joint and propagate its angular acceleration at qdd = 0."""
    direction = frame[:, axis].copy()
    bias = bias + cross(angular @ v, direction) * v[index]
    angular = angular.copy()
    angular[:, index] = direction
    return frame @ rotation(q[index], axis), angular, bias


@njit(cache=True)
def point(offset, angular, bias, v):
    """Kinematics of a vector carried by a rotating frame."""
    jac = np.empty((3, len(v)))
    for col in range(len(v)):
        jac[:, col] = cross(angular[:, col], offset)
    omega = angular @ v
    return jac, cross(bias, offset) + cross(omega, cross(omega, offset))


@njit(cache=True)
def arm_frames(q, v):
    frame, jac, bias = np.eye(3), np.zeros((3, ARM)), np.zeros(3)
    r1, g1, b1 = rotate(frame, jac, bias, q, v, 1, 1)
    r1, g1, b1 = rotate(r1, g1, b1, q, v, 0, 0)
    r2, g2, b2 = rotate(r1, g1, b1, q, v, 3, 1)
    r2, g2, b2 = rotate(r2, g2, b2, q, v, 2, 0)
    r3, g3, b3 = rotate(r2, g2, b2, q, v, 5, 0)
    return r1, g1, b1, r2, g2, b2, r3, g3, b3


@njit(cache=True)
def slider(frame, angular, bias, q, v, base, rate):
    d = frame[:, 2].copy()
    offset = (base + rate*q[4])*d
    jac, acc = point(offset, angular, bias, v)
    jac[:, 4] += rate*d
    acc += 2.*rate*v[4]*cross(angular @ v, d)
    return offset, jac, acc


@njit(cache=True)
def arm_kinematics(q, v, station, anchors):
    r1, g1, b1, r2, g2, b2, r3, g3, b3 = arm_frames(q, v)
    leg = LOWER*r1[:, 2]
    je, be = point(leg, g1, b1, v)
    elbow = anchors[station] + leg
    slide, js, bs = slider(r2, g2, b2, q, v, UPPER, 1.)
    wrist, jw, bw = elbow + slide, je + js, be + bs
    if station == LOADER:
        offset = r2 @ OFFSETS[station]
        jo, _ = point(offset, g2, b2, v)
    else:
        offset = r3 @ OFFSETS[station]
        jo, _ = point(offset, g3, b3, v)
    return elbow, je, be, wrist, jw, bw, wrist + offset, jw + jo, r2, g2, b2, r3, g3, b3


@njit(cache=True)
def arm_pose(q, station, anchors):
    r1 = rotation(q[1], 1) @ rotation(q[0], 0)
    r2 = r1 @ rotation(q[3], 1) @ rotation(q[2], 0)
    r3 = r2 @ rotation(q[5], 0)
    elbow = anchors[station] + LOWER*r1[:, 2]
    wrist = elbow + (UPPER + q[4])*r2[:, 2]
    fixture = r2 if station == LOADER else r3
    return elbow, wrist, wrist + fixture @ OFFSETS[station], r2, r3


@njit(cache=True)
def inclination(d):
    return np.arctan2(-d[1], np.hypot(d[0], d[2])), np.arctan2(d[0], d[2])


@njit(cache=True)
def inverse_arm(position, station, anchors, roll, split, rigid):
    """Use an analytic wrist seed and Newton corrections for the rotated tool center."""
    output = np.zeros(ARM)
    output[5] = roll
    estimate = position - rotation(roll, 0) @ OFFSETS[station] - anchors[station]
    for _ in range(5):
        if rigid and station in RIGID_BASE:
            upper = estimate - LOWER*AXES[2]
            length = np.linalg.norm(upper)
            output[2], output[3] = inclination(upper/length)
        else:
            horizontal = np.array([split*estimate[0], split*estimate[1], 0.])
            direction = horizontal + np.array([0., 0., max(.40, estimate[2])])
            direction /= np.linalg.norm(direction)
            longitudinal = estimate @ direction
            length = longitudinal - np.sqrt(max(.002, LOWER**2 - (estimate @ estimate - longitudinal**2)))
            lower = (estimate - length*direction)/LOWER
            output[0], output[1] = inclination(lower)
            r1 = rotation(output[1], 1) @ rotation(output[0], 0)
            output[2], output[3] = inclination(r1.T @ direction)
        output[4] = length - UPPER
        _, _, tip, _, _ = arm_pose(output, station, anchors)
        error = position - tip
        estimate += error
        if np.linalg.norm(error) < 2e-6:
            break
    return output


@njit(cache=True)
def work_frames(q, v):
    frame, jac, bias = np.eye(3), np.zeros((3, 10)), np.zeros(3)
    b, g, a = rotate(frame, jac, bias, q, v, 3, 2)
    b, g, a = rotate(b, g, a, q, v, 4, 1)
    r, gr, ar = rotate(b, g, a, q, v, 5, 0)
    return b, g, a, r, gr, ar


@njit(cache=True)
def work_basis(q, v):
    """Coefficient positions, Jacobians and convective accelerations for stock mass moments."""
    b, g, a, r, gr, ar = work_frames(q, v)
    pos = np.zeros((6, 3))
    jac = np.zeros((6, 3, 10))
    acc = np.zeros((6, 3))
    pos[0] = q[:3]
    jac[0, :, :3] = np.eye(3)
    pos[1] = b[:, 0]
    jac[1], acc[1] = point(pos[1], g, a, v)
    omega = g @ v
    for f in range(2):
        index = 6 + 2*f
        pos[2+f] = q[index]*b[:, 1] + q[index+1]*b[:, 2]
        jac[2+f], acc[2+f] = point(pos[2+f], g, a, v)
        jac[2+f, :, index] = b[:, 1]
        jac[2+f, :, index+1] = b[:, 2]
        acc[2+f] += 2.*cross(omega, v[index]*b[:, 1] + v[index+1]*b[:, 2])
    for axis in range(1, 3):
        pos[axis+3] = r[:, axis]
        jac[axis+3], acc[axis+3] = point(pos[axis+3], gr, ar, v)
    return pos, jac, acc, b, g, r, gr


@njit(cache=True)
def shapes(x):
    s = np.pi*(x/LENGTH + .5)
    return np.array([np.sin(s), np.sin(2.*s)])


@njit(cache=True)
def stock_point(pos, jac, x, y=0., z=0.):
    f = shapes(x)
    p = pos[0] + x*pos[1] + f[0]*pos[2] + f[1]*pos[3] + y*pos[4] + z*pos[5]
    j = jac[0] + x*jac[1] + f[0]*jac[2] + f[1]*jac[3] + y*jac[4] + z*jac[5]
    return p, j


@njit(cache=True)
def target_radius(x):
    if x < -.275 or x > .275:
        return RADIUS
    if x < -.115:
        return .062
    if x < .06:
        return .062 - .009*(x + .115)/.175
    if x < .105:
        return .053
    if x < .146:
        return .053 - .010*np.sin(np.pi*(x-.105)/.041)**2
    if x < .194:
        return .053
    return .064
