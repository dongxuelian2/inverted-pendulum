"""Event-driven, measured-state cooperative aerial handoffs."""

from dataclasses import dataclass
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import least_squares, minimize_scalar

from control import (CATCH_MISS,CATCH_SPEED,Curve,Hold,integrate,launch,rotation_yaw,tracking)
from model import (DRONE,G,LOADED,MAST,ROD,UP,airframe_clearance,datum,grasp,matrix,
                   palm,rhs,rod_state,separate,state,thrust_power,tip)

LAUNCH_TIME=.285
MIN_DISTANCE=.38
MAX_TILT=52.
MAX_SPEED=6.5


@dataclass(frozen=True)
class Scenario:
    passes: int = 2
    release_offset: float = 0.
    wind: float = 0.
    latency: float = 0.
    estimate_error: float = 0.
    use_same_receiver: bool = False
    rotor_time_constant: float = 0.
    verifier: str = "rk4"


def predicts(z, wind=None):
    def dynamics(_,q):
        return rhs(q,ROD,wind=wind)
    return solve_ivp(dynamics,(0.,.85),z,rtol=2e-10,atol=1e-12,
                     method="DOP853",dense_output=True).sol


def landing(z, latency=0.):
    predicted=predicts(z)
    side0=np.sign(matrix(z[6:10])[2,2])
    def slope(t):
        return side0*matrix(predicted(t+latency)[6:10])[2,2]
    best=minimize_scalar(slope,bounds=(.33,.60),method="bounded",
                         options={"xatol":1e-10}).x
    rod=predicted(best+latency)
    end=1 if matrix(rod[6:10])[2,2] < 0 else -1
    contact,v=tip(rod,end)
    return best, end, contact-MAST*UP, v


def launch_preview(z, body, yaw, step):
    dt=LAUNCH_TIME/round(LAUNCH_TIME/step)
    z=z.copy()
    for i in range(round(LAUNCH_TIME/dt)):
        u=launch(z,body,i*dt,yaw)
        z=integrate(z,body,u,dt)
    return separate(z,body)[1]


def station(sender_state,body,yaw,step):
    pred=launch_preview(sender_state,body,yaw,step)
    time,_,p,v=landing(pred)
    # Midpoint of a smooth velocity transition limits required acceleration.
    return p-.5*time*v+.041*rotation_yaw(yaw)[:,1]


def propagate(z,body,command,previous,dt,tau=0.,wind=None,verifier="rk4"):
    if not tau and verifier=="rk4":
        return integrate(z,body,command,dt,wind),command,command

    def actual(t):
        return command+(previous-command)*np.exp(-t/tau) if tau else command

    def dynamics(t,x):
        return rhs(x,body,actual(t),wind)

    if verifier=="rk4":
        a=dynamics(0.,z)
        b=dynamics(dt/2,z+dt*a/2)
        c=dynamics(dt/2,z+dt*b/2)
        d=dynamics(dt,z+dt*c)
        result=z+dt*(a+2*b+2*c+d)/6
    else:
        result=solve_ivp(dynamics,(0.,dt),z,method="DOP853",
                         rtol=3e-10,atol=3e-12).y[:,-1]
    return result,actual(dt),actual(dt/2)


def terminal_shooting(z, goal, target_velocity, duration, yaw, step, previous,tau):
    initial, speed, _=datum(z,DRONE)
    n=max(1,int(np.ceil(duration/step-1e-9)))
    dt=duration/n

    def make(shift):
        return Curve(duration,initial,speed,goal+shift[:3],target_velocity+shift[3:6],
                     a1=np.r_[shift[6:],0.])

    def residual(shift):
        curve=make(shift)
        current=z.copy()
        motors=previous
        maximum_tilt=0.
        for i in range(n):
            t=i*dt
            u=tracking(current,DRONE,curve,t,yaw)
            current,motors,_=propagate(current,DRONE,u,motors,dt,tau)
            maximum_tilt=max(maximum_tilt,np.linalg.norm(matrix(current[6:10])[:2,2]))
        p,v,rotation=datum(current,DRONE)
        palm_shift=p+MAST*(rotation[:,2]-UP)-goal
        return np.r_[palm_shift*150.,(v-target_velocity)*2.7,
                     6.*rotation[:2,2], .14*shift,
                     5.*max(0.,maximum_tilt-np.sin(np.deg2rad(50.)))]

    bounds=np.r_[np.full(3,.115),np.full(3,1.15),np.full(2,4.5)]
    optimum=least_squares(residual,np.zeros(8),bounds=(-bounds,bounds),max_nfev=12,
                          diff_step=.001,ftol=.0015,xtol=.0015,gtol=.0015)
    return make(optimum.x)


class Bench:
    def __init__(self,scenario,step):
        self.case,self.step=scenario,step
        self.t=0.
        self.host=0
        self.bodies=[LOADED,DRONE]
        base=np.array([0.0,0.,1.40])
        source=state(base+LOADED.center)
        self.poses=[source,state(station(source,LOADED,0.,step))]
        self.rod=rod_state(source,LOADED)
        self.time=[]
        self.frames=[]
        self.rotors=[]
        self.modes=[]
        self.records=[]
        self.energy=np.zeros(2)
        self.minimum_distance=np.inf
        self.minimum_rotor_clearance=np.inf
        self.max_tilts=np.zeros(2)
        self.max_body_speed=0.
        self.max_state_quaternion_defect=0.
        self.traces=[]
        self.forecasts=[]
        self.latest=[np.full(4,LOADED.mass*9.81/4),np.full(4,DRONE.mass*9.81/4)]
        self.peak_grip_force=0.
        self.peak_grip_torque=0.

    def log(self,u,mode):
        p=[datum(z,b)[0] for z,b in zip(self.poses,self.bodies)]
        self.minimum_distance=min(self.minimum_distance,np.linalg.norm(p[0]-p[1]))
        self.minimum_rotor_clearance=min(self.minimum_rotor_clearance,
            *(airframe_clearance(z,b,self.rod) for z,b in zip(self.poses,self.bodies)))
        r=[matrix(z[6:10]) for z in self.poses]
        tilts=np.degrees(np.arccos(np.clip([m[2,2] for m in r],-1.,1.)))
        self.max_tilts=np.maximum(self.max_tilts,tilts)
        self.max_body_speed=max(self.max_body_speed,*(np.linalg.norm(z[3:6]) for z in self.poses))
        defect=max(abs(np.linalg.norm(z[6:10])-1.) for z in [*self.poses,self.rod])
        self.max_state_quaternion_defect=max(self.max_state_quaternion_defect,defect)
        if self.host is not None:
            k=self.host
            body=self.bodies[k]
            pose=self.poses[k]
            origin,_,carrier_rotation=datum(pose,body)
            derivative=rhs(pose,body,u[k])
            omega=carrier_rotation@pose[10:]
            alpha=carrier_rotation@derivative[10:]
            relative=self.rod[:3]-pose[:3]
            translation=derivative[3:6]+np.cross(alpha,relative)+np.cross(
                omega,np.cross(omega,relative))
            force=ROD.mass*(translation-G)
            direction=matrix(self.rod[6:10])
            omega_body=direction.T@omega
            moment=direction@(ROD.inertia@(direction.T@alpha)+np.cross(
                omega_body,ROD.inertia@omega_body))
            arm=self.rod[:3]-(origin+MAST*carrier_rotation[:,2])
            self.peak_grip_force=max(self.peak_grip_force,float(np.linalg.norm(force)))
            self.peak_grip_torque=max(self.peak_grip_torque,float(np.linalg.norm(
                moment+np.cross(arm,force))))
        points=[p[0],p[1],tip(self.rod,-1)[0],tip(self.rod,1)[0],
                palm(self.poses[0],self.bodies[0])[0],palm(self.poses[1],self.bodies[1])[0]]
        from model import ROTOR_ARMS
        for center,rotation in zip(p,r):
            points.extend(center+ROTOR_ARMS@rotation.T)
        self.time.append(self.t)
        self.rotors.append(np.asarray(u))
        self.frames.append(points)
        self.modes.append(mode)
        self.traces.append([self.rod[2],np.degrees(np.arccos(np.clip(
            matrix(self.rod[6:10])[2,2],-1.,1.))),np.sum(thrust_power(np.array(u))),
            self.energy.sum()])

    def step_through(self,duration,command,mode):
        count=max(1,int(np.ceil(duration/self.step-1e-9)))
        dt=duration/count
        for i in range(count):
            moment=i*dt
            u=[command(k,moment) for k in range(2)]
            pitch=self.case.wind*np.array([.2,-1.,.12])*np.sin(1.7*self.t+.2)
            result=[propagate(z,b,v,self.latest[k],dt,self.case.rotor_time_constant,
                              pitch*(1 if k==0 else -.8),self.case.verifier)
                    for k,(z,b,v) in enumerate(zip(self.poses,self.bodies,u))]
            self.poses=[v[0] for v in result]
            self.latest=[v[1] for v in result]
            u=[v[2] for v in result]
            if self.host is None:
                if self.case.verifier=="rk4":
                    self.rod=integrate(self.rod,ROD,None,dt,pitch*.024)
                else:
                    self.rod=solve_ivp(lambda _,x:rhs(x,ROD,wind=pitch*.024),(0.,dt),
                        self.rod,method="DOP853",rtol=1e-10,atol=1e-12).y[:,-1]
            else:
                self.rod=rod_state(self.poses[self.host],self.bodies[self.host])
            self.t+=dt
            self.energy+=thrust_power(np.array(u))*dt
            self.log(u,mode)

    def passage(self,sender,yaw):
        receiver=sender if self.case.use_same_receiver else 1-sender
        source=self.bodies[sender]
        stops=[Hold(datum(z,b)[0]) for z,b in zip(self.poses,self.bodies)]
        yaw_map=[0.,0.]
        yaw_map[sender]=yaw
        self.step_through(LAUNCH_TIME,lambda k,t:
            launch(self.poses[k],source,t,yaw,rotation_degrees=25.5+self.case.release_offset)
            if k==sender else tracking(self.poses[k],self.bodies[k],stops[k],t,yaw_map[k]),
            "launch")
        self.poses[sender],self.rod=separate(self.poses[sender],source)
        self.bodies[sender]=DRONE
        self.host=None
        release=self.rod.copy()
        clock=self.t
        observed=release.copy()
        uncertainty=self.case.estimate_error
        observed[:3]+=uncertainty*np.array([.5,1.,-.35])
        observed[3:6]+=uncertainty*np.array([3.,-2.,1.])
        elapsed=self.case.latency
        srcp,srcv,_=datum(self.poses[sender],DRONE)
        drift=Hold(srcp+.28*srcv)
        if elapsed > 0.:
            self.step_through(elapsed,lambda k,t: tracking(
                self.poses[k],DRONE,drift if k==sender else stops[k],t,yaw_map[k]),"flight")
        duration,side,p,vel=landing(observed)
        self.forecasts.append(predicts(observed)(np.linspace(0.,duration,40))[:3].T)
        remaining=duration-elapsed
        approach=terminal_shooting(self.poses[receiver],p,vel,remaining,
                                   yaw_map[receiver],self.step,self.latest[receiver],self.case.rotor_time_constant)
        curve=[drift,drift]
        curve[receiver]=approach
        if receiver==sender:
            curve[1-sender]=stops[1-sender]
        self.step_through(remaining,lambda k,t:
            tracking(self.poses[k],DRONE,curve[k],t,yaw_map[k]),"flight")
        cup,cup_v=palm(self.poses[receiver],DRONE)
        point,vtip=tip(self.rod,side)
        axis=matrix(self.rod[6:10])[:,2]
        axis2=matrix(self.poses[receiver][6:10])[:,2]
        error=float(np.linalg.norm(point-cup))
        speed_error=float(np.linalg.norm(vtip-cup_v))
        angular=float(np.degrees(np.arccos(np.clip(abs(axis@axis2),-1.,1.))))
        caught=error<CATCH_MISS and speed_error<CATCH_SPEED and angular<17.
        report={"release_s":clock,"catch_s":self.t,"flight_s":duration,"receiver":receiver,
                "capture_position_error_m":error,"closing_speed_m_s":speed_error,
                "capture_axis_error_degrees":angular,"tip_sign":side,
                "rod_rotation_degrees":float(np.degrees(np.arccos(np.clip(
                    matrix(release[6:10])[:,2]@axis,-1.,1.)))),
                "predicted_datum_m":p.tolist(),"caught":caught}
        if caught:
            before_velocity=datum(self.poses[receiver],DRONE)[1]
            state_after,linked,impact=grasp(self.poses[receiver],self.rod)
            after_velocity=datum(state_after,linked)[1]
            impulse=float(DRONE.mass*np.linalg.norm(after_velocity-before_velocity))
            caught=impact["loss_J"]<=.03 and impulse<=.060
            if caught:
                self.poses[receiver]=state_after
                self.bodies[receiver]=linked
                self.host=receiver
                report.update(impact)
                report["capture_linear_impulse_Ns"]=impulse
            report["caught"]=caught
        self.records.append(report)
        return caught

    def reconfigure(self,yaw,next_pass):
        marks=[datum(z,b) for z,b in zip(self.poses,self.bodies)]
        targets=[p+.23*v for p,v,_ in marks]
        h=self.host
        if next_pass:
            loaded=self.bodies[h]
            r=rotation_yaw(yaw)
            hypothetical=state(targets[h]+r@loaded.center,r)
            targets[1-h]=station(hypothetical,loaded,yaw,self.step)
        duration=2.9 if next_pass else 2.1
        plans=[Curve(duration,p,v,target,np.zeros(3))
               for (p,v,_),target in zip(marks,targets)]
        self.step_through(duration,lambda k,t:
            tracking(self.poses[k],self.bodies[k],plans[k],t,yaw if k==h else 0.),"settle")
        holds=[Hold(p) for p in targets]
        self.step_through(.9,lambda k,t:
            tracking(self.poses[k],self.bodies[k],holds[k],t,yaw if k==h else 0.),"settle")
        if next_pass:
            receiver=1-h
            rendezvous=station(self.poses[h],self.bodies[h],yaw,self.step)
            start,speed,_=datum(self.poses[receiver],DRONE)
            corridor=Curve(1.6,start,speed,rendezvous,np.zeros(3))
            self.step_through(1.6,lambda k,t: tracking(self.poses[k],self.bodies[k],
                holds[k] if k==h else corridor,t,yaw if k==h else 0.),"reposition")
            holds[receiver]=Hold(rendezvous)
            self.step_through(.65,lambda k,t:
                tracking(self.poses[k],self.bodies[k],holds[k],t,yaw if k==h else 0.),"settle")


def simulate(scenario=Scenario(),step=.008):
    lab=Bench(scenario,step)
    lab.log(lab.latest,"initial")
    yaw=0.
    for i in range(scenario.passes):
        if not lab.passage(lab.host,yaw):
            break
        yaw=0. if i%2 else np.pi-.16
        lab.reconfigure(yaw if i+1<scenario.passes else 0.,i+1<scenario.passes)
    summary={
        "passes":lab.records,"captures":sum(d["caught"] for d in lab.records),
        "min_airframe_distance_m":float(lab.minimum_distance),
        "min_rod_rotor_clearance_m":float(lab.minimum_rotor_clearance),
        "max_tilt_degrees":lab.max_tilts.tolist(),"max_speed_m_s": lab.max_body_speed,
        "energy_each_drone_J":lab.energy.tolist(),"energy_total_J":float(lab.energy.sum()),
        "peak_rotor_thrust_N":float(np.max(lab.rotors)),
        "peak_grip_force_N":lab.peak_grip_force,
        "peak_grip_torque_Nm":lab.peak_grip_torque,
        "quaternion_defect":float(lab.max_state_quaternion_defect),
        "ending_rod_upright_error_deg":float(np.degrees(np.arccos(np.clip(abs(
            matrix(lab.rod[6:10])[2,2]),-1.,1.)))),
        "duration_s":lab.t,
    }
    summary["passed"]=bool(summary["captures"]==scenario.passes
        and summary["min_airframe_distance_m"]>=MIN_DISTANCE
        and summary["min_rod_rotor_clearance_m"]>=.018
        and max(summary["max_tilt_degrees"])<=MAX_TILT
        and summary["max_speed_m_s"]<=MAX_SPEED
        and summary["peak_grip_force_N"]<=1.8
        and summary["peak_grip_torque_Nm"]<=.25
        and summary["ending_rod_upright_error_deg"]<10.)
    return (np.array(lab.time),np.asarray(lab.frames),np.asarray(lab.rotors),
            lab.modes,np.asarray(lab.traces),lab.forecasts,summary)
