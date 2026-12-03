"""Geometric contact conversion and free-flight momentum targeting."""

from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp
import casadi as ca

from model import (FREE, G, HALF_LENGTH, HEMISPHERE_RADIUS, ROD_INERTIA,
                   ROD_MASS, PLATE_MASS, Plate, perpendicular, rotation)


def smooth(t, duration):
    s = np.clip(t/duration, 0., 1.)
    return np.array([s**3*(10-15*s+6*s*s),
                     30*s*s*(1-s)**2/duration,
                     60*s*(1-s)*(1-2*s)/duration**2])


def plate_from_body(z, a, end, initial_angle):
    """Inverse kinematics of a selected sticking capsule contact."""
    direction = rotation(z[2])
    n = np.array([0., 1.])
    omega = z[5]
    lever = end*HALF_LENGTH*direction
    v_tip = z[3:5]+omega*perpendicular(lever)
    a_tip = a[:2]+a[2]*perpendicular(lever)-omega**2*lever
    # Tangential speed includes rolling of the rounded endpoint.
    tang = np.array([1., 0.])
    v = v_tip + HEMISPHERE_RADIUS*omega*tang
    dd = a_tip + HEMISPHERE_RADIUS*a[2]*tang
    shift = HEMISPHERE_RADIUS*(z[2]-initial_angle)
    return Plate(np.r_[z[:2]+lever-HEMISPHERE_RADIUS*n+shift*tang, 0.],
                 np.r_[v, 0.], np.r_[dd, 0.])


@dataclass(frozen=True)
class Launch:
    duration: float
    contact: object
    initial: np.ndarray
    expected_release: np.ndarray
    ends: tuple


def flat_launch():
    duration = .58
    angle, normal_accel = np.pi/2, 10.8

    def kinematics(t):
        phi, rate, accel = angle*smooth(t, duration)
        a = FREE[:2]+normal_accel*perpendicular(rotation(phi))
        return phi, rate, accel, a

    def rhs(t, y):
        return np.r_[y[2:], kinematics(t)[-1]]

    initial = np.array([0., HEMISPHERE_RADIUS, 0., 0., 0., 0.])
    ref = solve_ivp(rhs, (0., duration), initial[[0, 1, 3, 4]],
                    dense_output=True, rtol=1e-12, atol=2e-14).sol

    def contact(t):
        phi, rate, accel, a = kinematics(t)
        n, d = perpendicular(rotation(phi)), rotation(phi)
        y = ref(t)
        p = y[:2]-HEMISPHERE_RADIUS*n
        v = y[2:]+HEMISPHERE_RADIUS*rate*d
        dd = a+HEMISPHERE_RADIUS*(accel*d+rate**2*n)
        return Plate(np.r_[p, phi], np.r_[v, rate], np.r_[dd, accel])

    release = np.r_[ref(duration)[:2], angle, ref(duration)[2:], 0.]
    return Launch(duration, contact, initial, release, (-1, 1))


def toss_launch():
    delta, omega = .41, 10.2
    duration = 2*delta/omega
    angular_accel = omega/duration
    vertical_accel = 31.

    def kinematics(t):
        angle = np.pi/2+.5*angular_accel*t**2
        normal = ROD_MASS*(G+vertical_accel)
        horizontal = (ROD_INERTIA*angular_accel
                      + HALF_LENGTH*np.cos(angle)*normal
                      )/(HALF_LENGTH*np.sin(angle)+HEMISPHERE_RADIUS)
        return angle, angular_accel*t, np.array([horizontal/ROD_MASS, vertical_accel, angular_accel])

    def rhs(t, y):
        return np.r_[y[2:], kinematics(t)[-1][:2]]

    initial = np.array([0., HALF_LENGTH+HEMISPHERE_RADIUS, np.pi/2, 0., 0., 0.])
    ref = solve_ivp(rhs, (0., duration), initial[[0, 1, 3, 4]],
                    dense_output=True, rtol=1e-12, atol=2e-14).sol

    def contact(t):
        q, w, acc = kinematics(t)
        r = ref(t)
        return plate_from_body(np.r_[r[:2], q, r[2:], w], acc, -1, initial[2])

    q, w, _ = kinematics(duration)
    r = ref(duration)
    return Launch(duration, contact, initial, np.r_[r[:2], q, r[2:], w], (-1,))


def ballistic(z, dt):
    return np.r_[z[:3]+dt*z[3:]+.5*dt**2*FREE, z[3:]+dt*FREE]


def hermite(t, duration, p0, v0, p1, v1):
    difference = p1-p0
    a = (3*difference-duration*(2*v0+v1))/duration**2
    b = (-2*difference+duration*(v0+v1))/duration**3
    return p0+t*(v0+t*(a+t*b)), v0+t*(2*a+t*3*b), 2*a+t*6*b


def flat_transfer(release, launch):
    duration = .32
    start = launch.contact(launch.duration)
    landing = ballistic(release, duration)
    end_p = landing[:2]-[0., HALF_LENGTH+HEMISPHERE_RADIUS]
    end_v = landing[3:5]+[0., .30]
    # Rotate away from both tips along a strictly separating normal.
    def plate(t):
        phi, rate, accel = start.position[2]*(np.array([1., 0., 0.])-smooth(t, duration))
        n = perpendicular(rotation(phi))
        tangent = rotation(phi)
        gap = .30*t*t*(duration-t)/duration**2
        gap_d = .30*t*(2*duration-3*t)/duration**2
        gap_dd = .30*(2*duration-6*t)/duration**2
        distance = HEMISPHERE_RADIUS+HALF_LENGTH*np.cos(phi)+gap
        dist_d = -HALF_LENGTH*np.sin(phi)*rate+gap_d
        dist_dd = -HALF_LENGTH*(np.cos(phi)*rate**2+np.sin(phi)*accel)+gap_dd
        predicted = ballistic(release, t)
        p = predicted[:2]-distance*n
        v = predicted[3:5]-dist_d*n+distance*rate*tangent
        a = FREE[:2] + (distance*rate**2-dist_dd)*n+(2*dist_d*rate+distance*accel)*tangent
        return Plate(np.r_[p, phi], np.r_[v, rate], np.r_[a, accel])
    return duration, plate, -1, end_p, end_v


def toss_transfer(release, launch, friction):
    """Optimize the catch arc with both capsule tips in the complementarity set."""
    duration = (1.5*np.pi-release[2])/release[5]
    start = launch.contact(launch.duration)
    landing = ballistic(release, duration)
    half_span_at_catch = HALF_LENGTH*np.sin(landing[2])
    opt = ca.Opti()
    normal = opt.variable(2)
    tangent = opt.variable(2)
    height = opt.variable()
    extra = opt.variable()
    normals = np.array([-1., 1.])
    gap = landing[1]+half_span_at_catch*normals-HEMISPHERE_RADIUS-height
    opt.subject_to(gap >= 0.)
    opt.subject_to(opt.bounded(0., normal, .35))
    opt.subject_to(opt.bounded(0., extra, .35))
    opt.subject_to(tangent <= .92*friction*normal)
    opt.subject_to(tangent >= -.92*friction*normal)
    # Scholtes relaxation. The verified event is then integrated with the
    # unrelaxed Coulomb law and exact geometric root.
    opt.subject_to(gap*normal <= 1e-9)
    opt.subject_to(ca.sum1(normal) >= .10)
    arm_x = normals*HALF_LENGTH*np.cos(landing[2])
    arm_z = half_span_at_catch*normals-HEMISPHERE_RADIUS
    opt.subject_to(ca.dot(arm_x, normal)-ca.dot(arm_z, tangent) ==
                   -ROD_INERTIA*release[5])

    end_p = ca.vertcat(landing[0], height)
    end_v = ca.DM(landing[3:5]) + ca.vertcat(ca.sum1(tangent), ca.sum1(normal))*(
        1/ROD_MASS+1/PLATE_MASS)
    initial_p, initial_v = ca.DM(start.position[:2]), ca.DM(start.rate[:2])
    base_height = landing[1]-HALF_LENGTH-HEMISPHERE_RADIUS
    target_impulse = -ROD_INERTIA*release[5]/(HALF_LENGTH+HEMISPHERE_RADIUS)
    opt.set_initial(height, base_height)
    opt.set_initial(extra, .02)
    opt.set_initial(normal, [0., max(.12, abs(target_impulse)/(.92*friction))])
    opt.set_initial(tangent, [0., target_impulse])

    def shape(t):
        omega = np.pi/duration
        return np.array([np.sin(omega*t)**2, omega*np.sin(2*omega*t),
                         2*omega**2*np.cos(2*omega*t)])

    cost = 0.
    for time in np.linspace(0., duration, 81):
        p, v, a = hermite(time, duration, initial_p, initial_v, end_p, end_v)
        dp, dv, da = shape(time)
        body = ballistic(release, time)
        tip_heights = body[1]+normals*HALF_LENGTH*np.sin(body[2])-HEMISPHERE_RADIUS
        if 0. < time < duration:
            opt.subject_to(tip_heights-p[1]+dp*extra >= 0.)
        az = a[1]-da*extra
        opt.subject_to(opt.bounded(-78., az, 72.))
        opt.subject_to(opt.bounded(-60., a[0], 60.))
        cost += (a[0]**2+az**2)/81
    opt.minimize(cost+450*ca.sumsqr(normal))
    opt.solver("ipopt", {"expand": True, "print_time": False},
               {"print_level": 0, "tol": 1e-9, "max_iter": 350, "sb": "yes"})
    result = opt.solve()
    curvature = float(result.value(extra))
    v1 = np.asarray(result.value(end_v))
    p1 = np.array([landing[0], base_height])

    def plate(t):
        p, v, a = hermite(t, duration, start.position[:2], start.rate[:2], p1, v1)
        dp, dv, da = curvature*shape(t)
        return Plate(np.r_[p-[0., dp], 0.], np.r_[v-[0., dv], 0.],
                     np.r_[a-[0., da], 0.])

    return duration, plate, 1, p1, v1
