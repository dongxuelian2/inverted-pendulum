"""Trajectory tracking on the angular chart and global S² feedback replay."""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicHermiteSpline
from scipy.linalg import expm, solve_discrete_are

from model import chart_pose, from_chart, unit_state
from optimize import FORCE, POWER, symbolic, tracking_curve


class Controller:
    def __init__(self, plant, reference, step=.015):
        self.plant = plant
        self.reference = reference
        self.planar = reference["planar"]
        self.duration = reference["duration"]
        self.dt = step
        self.knots = np.linspace(0,self.duration,len(reference["forces"]))
        self.forces = np.asarray(reference["forces"])
        self.goal = np.asarray(reference["states"][-1][:2])
        flow, gradients = symbolic(plant)
        states = np.asarray(reference["states"])
        slopes = np.array([np.array(flow(z,f)).ravel() for z,f in zip(states,self.forces)])
        self.path = CubicHermiteSpline(self.knots,states,slopes)
        self.ticks = np.arange(0,self.duration,step)
        self.indices = np.array([0,2,4,6]) if self.planar else np.arange(8)
        self.inputs = 1 if self.planar else 2
        nx = len(self.indices)
        state_cost = np.diag(np.array([24.,24.,115.,115.,5.,5.,8.,8.])[self.indices])
        force_cost = .10*np.eye(self.inputs)

        def discrete(state, force):
            x,u = (np.array(matrix) for matrix in gradients(state,force))
            a,b = x[np.ix_(self.indices,self.indices)],u[self.indices,:self.inputs]
            lifted = np.block([[a,b],[np.zeros((self.inputs,nx+self.inputs))]])
            transition = expm(step*lifted)[:nx]
            return transition[:,:nx],transition[:,nx:]

        def feedback(a,b,p):
            return np.linalg.solve(force_cost+b.T@p@b,b.T@p@a)

        a,b = discrete(np.r_[self.goal,np.zeros(6)], np.zeros(2))
        p = solve_discrete_are(a,b,state_cost,force_cost)
        self.local_gain = feedback(a,b,p)
        gains = []
        for t in self.ticks[::-1]:
            a,b = discrete(self.path(t),self.feedforward(t))
            gain = feedback(a,b,p)
            p = state_cost + a.T@p@(a-b@gain)
            p = (p+p.T)/2
            gains.append(gain)
        self.gains = np.asarray(gains[::-1])

    def feedforward(self,t):
        return np.array([np.interp(t,self.knots,force) for force in self.forces.T])

    def desired(self,t):
        if t < self.duration:
            return self.path(t),self.feedforward(t),self.gains[min(int(t/self.dt),len(self.ticks)-1)]
        return np.r_[self.goal,np.zeros(6)],np.zeros(2),self.local_gain

    def act(self,t,z):
        reference,ff,gain = self.desired(t)
        normal, jac = chart_pose(reference[2],reference[3])
        direction, speed = z[4:7],z[7:10]
        dot = np.clip(normal@direction,-1.,1.)
        metric = np.sum(jac**2,axis=0)
        angle_error = (jac.T@(direction-dot*normal))/metric
        transported = speed-(speed@normal)*(direction+normal)/max(1.+dot,.05)
        rate_error = (jac.T@transported)/metric-reference[6:8]
        latitude = reference[3]
        dtheta,dlatitude = angle_error
        theta_rate,latitude_rate = reference[6:8]
        connection = np.array([
            -np.tan(latitude)*(dtheta*latitude_rate+dlatitude*theta_rate),
            np.sin(latitude)*np.cos(latitude)*dtheta*theta_rate,
        ])
        error = np.r_[z[:2]-reference[:2],angle_error,z[2:4]-reference[4:6],
                      rate_error-connection]
        command = ff.copy()
        command[:self.inputs] -= gain@error[self.indices]
        if self.planar:
            command[1] = 0.
        scale = min(1.,FORCE/max(np.linalg.norm(command),1e-10),
                    POWER/max(abs(command@z[2:4]),1e-10))
        return command*scale


def replay(plant,reference,*,kick=0.,initial_offset=0.,kick_time=.83,follow=False,
           duration=None,method="DOP853",sample=.018,tracking=None):
    controller = Controller(plant,reference)
    target = controller.goal
    tracking_controller = Controller(plant,tracking) if follow and tracking is not None else None
    tracking_start = controller.duration+.75
    follow_ticks = [] if tracking_controller is None else [
        *list(tracking_start+tracking_controller.ticks),tracking_start+tracking_controller.duration
    ]
    if duration is None:
        duration = controller.duration+2.0 if tracking_controller is None else follow_ticks[-1]+.65
    start = from_chart(np.r_[0.,0.,np.pi,initial_offset,np.zeros(4)])
    z = np.r_[start,np.zeros(4)]
    incident_energy = 0.
    initial_energy = sum(plant.energy(start))
    breaks = sorted({t for t in (0.,duration,controller.duration,kick_time,*controller.ticks,*follow_ticks) if 0 <= t <= duration})
    times = np.unique(np.r_[np.linspace(0,duration,round(duration/sample)+1),
                            [t for t in (kick_time,controller.duration) if 0 < t < duration]])

    def control_at(t,state):
        if tracking_controller is not None and t>=tracking_start:
            return tracking_controller.act(t-tracking_start,state)
        return controller.act(t,state)

    def rhs(t,state):
        q = state[:10]
        force = control_at(t,q)
        power = force@q[2:4]
        loss = plant.cart_drag*(q[2:4]@q[2:4])+plant.hinge_drag*(q[7:10]@q[7:10])
        return np.r_[plant.dynamics(q,force),power,abs(power),loss,np.linalg.norm(q[2:4])]

    rows = []
    for left,right in zip(breaks[:-1],breaks[1:]):
        if left == kick_time and kick:
            before = sum(plant.energy(z[:10]))
            perturbation = kick*np.array([.12,1.,0.])
            normal = z[4:7]
            z[7:10] += perturbation-normal*(normal@perturbation)
            incident_energy = sum(plant.energy(z[:10]))-before
        chosen = (times>=left)&((times<right) if right<duration else (times<=right))
        result = solve_ivp(rhs,(left,right),z,dense_output=True,method=method,
                           rtol=1e-8,atol=1e-10,max_step=.021)
        if not result.success:
            raise RuntimeError(result.message)
        if np.any(chosen):
            rows.extend(result.sol(times[chosen]).T)
        z = result.y[:,-1].copy()
        z[:10] = unit_state(z[:10])
    history = np.asarray(rows)
    z = history[:,:10]
    force = np.array([control_at(t,u) for t,u in zip(times,z)])
    reference_position = np.array([tracking_curve(
        np.clip((t-tracking_start)/tracking_controller.duration,0,1),reference["area"],target)
        if tracking_controller is not None and t>=tracking_start else controller.desired(t)[0][:2]
        for t in times])
    energy = np.array([plant.energy(u) for u in z])
    residual = energy.sum(axis=1)-initial_energy-history[:,10]+history[:,12]
    residual -= incident_energy*(times>=kick_time)
    return {"t":times,"z":z,"f":force,"e":energy,"work":history[:,11],
            "length":history[:,13],"residual":residual,"reference_position":reference_position,
            "goal":target,"tracking_start":tracking_start if tracking_controller is not None else None}
