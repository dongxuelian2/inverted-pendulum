"""Balance and terrain feed-forward using a linearized internally driven plant."""
import numpy as np
from scipy.linalg import solve_continuous_are
from scipy.spatial.transform import Rotation

from model import (ARM, BALL_MASS, GRAVITY, MOTOR_AXES, MOTOR_LIMIT, RADIUS,
                   UPPER_MASS, Terrain, solve)


def nominal(duration, t, path="curve"):
    w = 2*np.pi/duration
    f = np.clip(t/duration, 0., 1.)
    smooth = f**3*(10-15*f+6*f*f)
    rate = 30*f*f*(1-f)**2/duration
    accel = 60*f*(1-f)*(1-2*f)/duration**2
    angle = np.pi*.92*smooth
    end_angle = .92*np.pi
    x = 1.43*(1-np.cos(angle))/2
    bend = .71 if path == "curve" or path == "narrow" else float(path)
    endpoint = (bend-.71)*(np.sin(end_angle)/end_angle)**2
    y = (bend*np.sin(angle)**2-endpoint*angle**2
         if path != "narrow" else .17*np.sin(angle))
    x1 = 1.43*np.sin(angle)/2
    y1 = bend*np.sin(2*angle)-2*endpoint*angle if path != "narrow" else .17*np.cos(angle)
    x2 = 1.43*np.cos(angle)/2
    y2 = 2*bend*np.cos(2*angle)-2*endpoint if path != "narrow" else -.17*np.sin(angle)
    return np.array([x, y]), np.array([x1, y1])*np.pi*.92*rate, (
        np.array([x2, y2])*(np.pi*.92*rate)**2 + np.array([x1, y1])*np.pi*.92*accel)


def state_to_pose(s):
    p, tilt, speed, rate = s[:2], s[2:4], s[4:6], s[6:8]
    upper = Rotation.from_rotvec([-tilt[1], tilt[0], 0.]).as_quat()
    sphere = np.array([0., 0., 0., 1.])
    return np.r_[p, sphere, upper], np.r_[speed, -speed[1]/RADIUS, speed[0]/RADIUS,
                                           0., -rate[1], rate[0], 0.]


class Pilot:
    def __init__(self, aware, travel_time, path):
        self.aware, self.travel_time, self.path = aware, travel_time, path
        flat = Terrain(False)
        def vector_field(s, input_xy):
            pose, v = state_to_pose(s)
            torque = np.r_[-input_xy[1], input_xy[0], 0.]
            motors = np.linalg.solve(MOTOR_AXES, torque)
            acceleration = solve(pose, v, motors, flat)[0]
            return np.r_[s[4:], acceleration[:2], acceleration[6], -acceleration[5]]
        h = 1e-5
        x, u = np.zeros(8), np.zeros(2)
        a = np.column_stack([(vector_field(h*d, u)-vector_field(-h*d, u))/(2*h)
                             for d in np.eye(8)])
        b = np.column_stack([(vector_field(x, h*d)-vector_field(x, -h*d))/(2*h)
                             for d in np.eye(2)])
        q = np.diag([56., 56., 230., 230., 22., 22., 27., 27.])
        r = .52*np.eye(2)
        self.gain = np.linalg.solve(r, b.T@solve_continuous_are(a, b, q, r))
        self.motion = np.linalg.solve(np.c_[a[4:, 2:4], b[4:]], np.r_[np.eye(2), np.zeros((2, 2))])

    def reference(self, t, terrain):
        target, speed, accel = nominal(self.travel_time, max(0., t-1.2), self.path)
        tilt = np.zeros(2)
        torque_ff = np.zeros(2)
        if self.aware:
            normal = terrain.geometry(target)[2]
            tilt = -(BALL_MASS+UPPER_MASS)*RADIUS/(UPPER_MASS*ARM)*normal[:2]
            feed = -(BALL_MASS+UPPER_MASS)*RADIUS*np.cross(normal, GRAVITY)
            torque_ff = np.array([feed[1], -feed[0]])
            delta = self.motion@accel
            tilt += delta[:2]
            torque_ff += delta[2:]
        return target, speed, tilt, torque_ff

    def inputs(self, t, pose, v, terrain):
        target, speed, tilt, torque_ff = self.reference(t, terrain)
        r = Rotation.from_quat(pose[6:10]).as_matrix()
        direction = r[:, 2]
        node_rate = np.cross(v[5:], direction)
        tilt_rate = (self.reference(t+.003, terrain)[2]-self.reference(t-.003, terrain)[2])/.006
        s = np.r_[pose[:2]-target, direction[:2]-tilt, v[:2]-speed, node_rate[:2]-tilt_rate]
        force = torque_ff-self.gain@s
        yaw = np.arctan2(r[1, 0], r[0, 0])
        torque = np.r_[-force[1], force[0], .68*yaw+.46*v[7]-.019*v[4]]
        motors = np.linalg.solve(r@MOTOR_AXES, torque)
        return np.clip(motors, -MOTOR_LIMIT, MOTOR_LIMIT)
