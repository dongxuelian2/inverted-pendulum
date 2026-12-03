"""Hybrid spring leg, offset hip and reaction-wheel torso."""
import numpy as np

MASS, INERTIA, FLYWHEEL = 2.30, .091, .014
BODY_HIP, LENGTH, G = .058, .55, 9.81
MU, IMPACT_FRACTION = .78, .075
MASS_MATRIX = np.diag([MASS, MASS, INERTIA])


def geometry(s, toe):
    angle = s[2]
    arm = -BODY_HIP*np.array([np.sin(angle), np.cos(angle)])
    derivative = -BODY_HIP*np.array([np.cos(angle), -np.sin(angle)])
    hip = s[:2]+arm
    jac = np.column_stack((np.eye(2), derivative))
    displacement = hip-toe
    length = np.linalg.norm(displacement)
    unit = displacement/length
    row = unit@jac
    return hip, jac, length, unit, row, float(row@s[3:6])


def impact(s, toe):
    *_, row, radial = geometry(s, toe)
    compliance = np.linalg.solve(MASS_MATRIX, row)
    impulse = -IMPACT_FRACTION*radial/(row@compliance)
    correction = compliance*impulse
    heat = -.5*float(correction@MASS_MATRIX@(2*s[3:6]+correction))
    post = s.copy()
    post[3:6] += correction
    return post, float(impulse), heat


def elastic_force(compression, stiffness, hardening=0.):
    return stiffness*compression*(1+hardening*(compression/LENGTH)**2)


def elastic_energy(compression, stiffness, hardening=0.):
    return stiffness*compression**2*(.5+.25*hardening*(compression/LENGTH)**2)


def axial_drive(compression, radial_speed, amplifier):
    if radial_speed <= 0.:
        return 0.
    return min(amplifier*min(1., compression/.035), 78./max(radial_speed, .01))


def forces(s, toe, stiffness, damping, amplifier, hardening=0.):
    if toe is None:
        return np.zeros(3), 0., 0., 0., 0.
    _, _, length, unit, row, speed = geometry(s, toe)
    compression = max(0., LENGTH-length)
    basic = elastic_force(compression, stiffness, hardening)
    drive = axial_drive(compression, speed, amplifier)
    force = max(0., basic-damping*speed+drive)
    loss = (drive+basic-force)*speed
    normal = force*unit[1]
    return row*force, drive*speed, loss, force, normal


def energy(s, toe, stiffness, hardening=0.):
    spring = 0. if toe is None else elastic_energy(max(0., LENGTH-geometry(s, toe)[2]),
                                                  stiffness, hardening)
    return (MASS*G*s[1] + .5*s[3:6]@MASS_MATRIX@s[3:6] + .5*s[6]**2/FLYWHEEL
            + spring)
