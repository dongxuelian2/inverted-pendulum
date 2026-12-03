"""Planar capsule and independently translating and pitching contact platform."""

from dataclasses import dataclass

import numpy as np

G = 9.81
HEMISPHERE_RADIUS = .025
HALF_LENGTH = .21
ROD_MASS = .16
ROD_INERTIA = ROD_MASS*(2*HALF_LENGTH)**2/12
ROD_INV_MASS = 1/np.array([ROD_MASS, ROD_MASS, ROD_INERTIA])
PLATE_MASS = 1.45
PLATE_INERTIA = .36
PLATE_HALF_WIDTH = .85
FREE = np.array([0., -G, 0.])


def perpendicular(v):
    return np.array([-v[1], v[0]])


def cross(a, b):
    return a[0]*b[1]-a[1]*b[0]


def rotation(angle):
    return np.array([np.cos(angle), np.sin(angle)])


@dataclass(frozen=True)
class Plate:
    position: np.ndarray
    rate: np.ndarray
    accel: np.ndarray


def geometry(state, plate, end):
    """Gap, slip, contact Jacobian rows and acceleration biases."""
    c, v = state[:2], state[3:5]
    t = rotation(plate.position[2])
    n = perpendicular(t)
    p, w, dw = plate.position[:2], plate.rate[2], plate.accel[2]
    dt, dn = w*n, -w*t
    ddn = -dw*t - w*w*n
    omega = state[5]
    arm = end*HALF_LENGTH*rotation(state[2])
    endpoint = c + arm
    endpoint_rel = endpoint - p
    endpoint_rate = v + omega*perpendicular(arm)
    local_rate = endpoint_rate - plate.rate[:2]
    relative = endpoint_rel - HEMISPHERE_RADIUS*n
    lever = arm - HEMISPHERE_RADIUS*n
    lever_rate = omega*perpendicular(arm)-HEMISPHERE_RADIUS*dn
    tangential_rel = v + omega*perpendicular(lever) - plate.rate[:2] - w*perpendicular(relative)
    tangential_bias = (omega*perpendicular(lever_rate)-plate.accel[:2]
                       - dw*perpendicular(relative)
                       - w*perpendicular(local_rate-HEMISPHERE_RADIUS*dn))
    gap_bias = (n@(-omega**2*arm-plate.accel[:2])
                + 2*dn@local_rate + ddn@endpoint_rel)
    return dict(
        end=int(end), gap=float(n@endpoint_rel-HEMISPHERE_RADIUS),
        gap_speed=float(n@local_rate + dn@endpoint_rel), seat=float(t@relative),
        slip=float(t@tangential_rel),
        normal=np.r_[n, cross(arm, n)], tangent=np.r_[t, cross(lever, t)],
        bias_n=float(gap_bias), bias_t=float(t@tangential_bias + dt@tangential_rel),
        arm=relative,
    )


def contact_force(state, plate, ends, friction=.78, sliding_direction=None):
    """Acceleration complementarity solution on a measured contact set."""
    if not ends:
        return FREE.copy(), np.zeros(3), np.zeros(0), 0.
    contact = [geometry(state, plate, end) for end in ends]
    if any(abs(c["seat"]) > PLATE_HALF_WIDTH for c in contact):
        raise ValueError("Contact passed the edge of the platform.")
    rows_n = np.array([c["normal"] for c in contact])
    rows = np.vstack([rows_n, contact[0]["tangent"]])
    bias = np.r_[[c["bias_n"] for c in contact], contact[0]["bias_t"]]
    mass_scaled = rows*ROD_INV_MASS
    rhs = -(rows@FREE+bias)
    reaction = np.linalg.solve(mass_scaled@rows.T, rhs)
    if np.min(reaction[:-1]) < -1e-7:
        raise ValueError("Platform contact asks for a tensile normal reaction.")
    if sliding_direction is not None or abs(reaction[-1]) > friction*sum(reaction[:-1]):
        slip = contact[0]["slip"]
        direction = (sliding_direction if sliding_direction is not None else
                     (np.sign(slip) if abs(slip) > 1e-7 else -np.sign(reaction[-1])))
        column = rows_n.T-friction*direction*rows[-1, :, None]
        normal = np.linalg.solve((rows_n*ROD_INV_MASS)@column, rhs[:-1])
        if np.min(normal) < -1e-7:
            raise ValueError("Sliding contact asks for a tensile normal reaction.")
        reaction = np.r_[normal, -friction*direction*sum(normal)]
    force = rows.T@reaction
    total_n = sum(reaction[:-1])
    lever = (sum(force_n*c["arm"] for force_n, c in zip(reaction[:-1], contact))/total_n
             if total_n > 1e-10 else contact[0]["arm"])
    return FREE + ROD_INV_MASS*force, np.r_[force[:2], cross(lever, force[:2])], reaction[:-1], reaction[-1]


def impact(state, plate, end, friction=.78, restitution=0.):
    """Single-tip collision with moving wall impulse and Coulomb projection."""
    c = geometry(state, plate, end)
    rows = np.array([c["normal"], c["tangent"]])
    w = (rows*ROD_INV_MASS)@rows.T + np.eye(2)/PLATE_MASS
    gamma = np.array([c["gap_speed"], c["slip"]])
    if gamma[0] >= 0:
        raise ValueError("An impact requires an approaching contact.")
    rhs = -gamma*np.array([1+restitution, 1.])
    impulse = np.linalg.solve(w, rhs)
    if abs(impulse[1]) > friction*impulse[0]:
        slide = np.array([1., -friction*np.sign(gamma[1])])
        impulse = rhs[0]/(w[0]@slide)*slide
    corrected = state.copy()
    impulse_world = rows.T@impulse
    corrected[3:] += ROD_INV_MASS*impulse_world
    post_plate_rate = plate.rate - np.r_[impulse_world[:2]/PLATE_MASS, 0.]
    return corrected, impulse, post_plate_rate


def energy(state):
    return (ROD_MASS*G*state[1] + .5*np.sum(state[3:]**2/ROD_INV_MASS))


def actuator_load(plate, rod_on_plate):
    """Inverse dynamics of a rigid platform with three independently metered drives."""
    return (np.array([PLATE_MASS, PLATE_MASS, PLATE_INERTIA])*plate.accel
            + np.array([0., PLATE_MASS*G, 0.]) + rod_on_plate)
