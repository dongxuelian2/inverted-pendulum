"""Local tracking and an event-located contact verifier independent of the MPCC."""

from bisect import bisect_right

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are
from scipy.optimize import brentq

from optimize import FORCE, POWER, symbolic


class Controller:
    def __init__(self, plant, reference, scale=1.):
        self.duration=reference["duration"]
        self.states=np.array(reference["states"])
        self.controls=np.array(reference["forces"])
        self.arrivals=np.c_[self.states[1:,:2],reference.get("preimpact",self.states[1:,2:])]
        count=len(self.controls)
        self.time=np.asarray(reference.get("times",np.linspace(0,self.duration,count+1)))
        self.steps=np.diff(self.time)
        self.end=np.array([0.,reference["end_angle"],0.,0.])
        _,jac=symbolic(plant)
        q=np.diag([70.,120.,6.,4.])
        r=np.array([[.13]])

        def transition(z,u,step):
            a,b=(np.asarray(part) for part in jac(z,u))
            g=np.block([[a,b],[np.zeros((1,5))]])
            discrete=expm(step*g)[:4]
            return discrete[:,:4],discrete[:,4:]

        def get_gain(a,b,p):
            return np.linalg.solve(r+b.T@p@b,b.T@p@a)

        a,b=transition(self.end,0.,self.steps[-1])
        p=solve_discrete_are(a,b,q,r)
        self.balance=get_gain(a,b,p).ravel()
        gains=[]
        for z,u,step in list(zip(self.states,self.controls,self.steps))[::-1]:
            a,b=transition(z,u,step)
            k=get_gain(a,b,p)
            p=q+a.T@p@(a-b@k)
            p=(p+p.T)/2
            gains.append(k.ravel())
        self.gain=scale*np.array(gains[::-1])

    def command(self,t,state,index,feedback):
        if index >= len(self.controls):
            target,k,force=self.end,self.balance,0.
        else:
            ratio=np.clip((t-self.time[index])/self.steps[index],0,1)
            target=(1-ratio)*self.states[index]+ratio*self.arrivals[index]
            k,force=self.gain[index],self.controls[index]
        if feedback or index>=len(self.controls):
            error=state-target
            error[1]=np.sin(error[1])
            force-=k@error
        limit=min(FORCE,POWER/max(abs(state[2]),.01))
        return float(np.clip(force,-limit,limit))


def simulate(plant,reference,*,kick=0.,kick_time=.64,scale=1.,feedback=True,
             method="DOP853",sample=.010,tail=1.30):
    wall=plant.surfaces
    controller=Controller(plant,reference,scale=scale)
    end=controller.duration+tail
    z=np.r_[controller.states[0],np.zeros(3)]
    energy0=plant.energy(z[:4])
    hit_records=[]
    contact_entries=[]
    kick_energy=0.
    dissipation=0.
    last_end=-1.
    last_minimum=0.
    mode=None
    rows=[]
    breaks=sorted({t for t in (*controller.time,kick_time,end) if t>=0 and t<=end})

    def project_contact(state, face):
        q,v=state[:2],state[2:4]
        j=plant.face_jacobian(q,face)[0]
        q-=plant.gap(q,face)*j/(j@j)
        j=plant.face_jacobian(q,face)[0]
        v-=j*(j@v)/(j@j)

    for begin,close in zip(breaks[:-1],breaks[1:]):
        index=min(len(controller.controls),max(0,bisect_right(controller.time,begin)-1))
        t=begin
        if begin==kick_time and kick:
            e=plant.energy(z[:4])
            z[3]+=kick
            kick_energy=plant.energy(z[:4])-e
            if mode is not None:
                contacted=wall[mode]
                normal_velocity=plant.face_jacobian(z[:2],contacted)[0]@z[2:4]
                if normal_velocity<0:
                    z[:4],impulse,lost=plant.impact(z[:4],contacted)
                    dissipation+=lost
                    hit_records.append({"time":float(t),"surface":mode,"normal_impulse":float(impulse[0]),
                        "tangent_impulse":float(impulse[1]),"point":plant.tip(z[:2]).tolist(),
                        "energy_loss":float(lost)})
                f=controller.command(t,z[:4],index,feedback)
                vn=plant.face_jacobian(z[:2],contacted)[0]@z[2:4]
                if vn>1e-7 or plant.acceleration(z[:4],f,contacted)[1][0]<0:
                    contact_entries.append((t,"detach",mode))
                    last_end=t
                    mode=None
                else:
                    project_contact(z,contacted)
        while t < close-1e-12:
            if len(hit_records)+len(contact_entries)>90:
                raise RuntimeError("Event limit exceeded")
            face=wall[mode] if mode is not None else None

            def rhs(tau,state):
                actual=state[:4]
                f=controller.command(tau,actual,index,feedback)
                av,force=plant.acceleration(actual,f,face)
                power=f*actual[2]
                loss=plant.cart_drag*actual[2]**2+plant.pivot_drag*actual[3]**2
                if face is not None:
                    loss-=force[1]*(plant.face_jacobian(actual[:2],face)[1]@actual[2:])
                return np.r_[actual[2:],av,power,abs(power),loss]

            events=[]
            keys=[]
            for j,other in enumerate(wall):
                if j==mode:
                    def release(tau,state):
                        f=controller.command(tau,state[:4],index,feedback)
                        return plant.acceleration(state[:4],f,face)[1][0]
                    if release(t,z)<-1e-7:
                        contact_entries.append((t,"detach",mode))
                        last_end=t
                        mode=None
                        break
                    event=release
                    key="release"
                else:
                    def gap(tau,state,other=other):
                        value=plant.gap(state[:2],other)
                        return max(value,1e-11) if tau<last_end+1e-8 else value
                    event=gap
                    key=j

                    def minimum(tau,state,other=other):
                        value=plant.face_jacobian(state[:2],other)[0]@state[2:4]
                        return max(value,1e-12) if tau<max(last_minimum,last_end)+1e-8 else value

                    minimum.terminal=True
                    minimum.direction=1
                    events.append(minimum)
                    keys.append(("minimum",j))
                event.terminal=True
                event.direction=-1
                events.append(event)
                keys.append(key)
            else:
                solved=solve_ivp(rhs,(t,close),z,dense_output=True,events=events,method=method,
                                 rtol=2e-9,atol=1e-10,max_step=.008)
                if not solved.success:
                    raise RuntimeError(solved.message)
                stop=solved.t[-1]
                event_id=next((keys[i] for i,hit in enumerate(solved.t_events) if len(hit)),None)
                if isinstance(event_id,tuple):
                    j=event_id[1]
                    wall_gap=lambda clock: plant.gap(solved.sol(clock)[:2],wall[j])
                    if wall_gap(stop)<-1e-10:
                        # A brief penetration can have two gap roots inside one
                        # adaptive step. The closing-to-opening extremum brackets the first.
                        candidates=[float(clock) for clock in solved.t[:-1] if wall_gap(clock)>=0]
                        if not candidates:
                            raise RuntimeError("Could not bracket a near-grazing wall impact")
                        stop=brentq(wall_gap,candidates[-1],stop,xtol=1e-13)
                        event_id=j
                    else:
                        last_minimum=stop
                        event_id=None
                rows.append((t,stop,mode,index,dissipation,solved.sol))
                z=solved.sol(stop).copy()
                if event_id is not None:
                    if event_id=="release":
                        contact_entries.append((stop,"detach",mode))
                        mode=None
                    else:
                        if mode is not None:
                            raise RuntimeError("Simultaneous multi-face impact is outside the single-pad model")
                        new_face=wall[event_id]
                        old_tip=plant.tip(z[:2])
                        z[:4],impulse,lost=plant.impact(z[:4],new_face)
                        dissipation+=lost
                        if impulse[0]>1e-8:
                            hit_records.append({"time":float(stop),"surface":event_id,
                                "normal_impulse":float(impulse[0]),"tangent_impulse":float(impulse[1]),
                                "point":old_tip.tolist(),"energy_loss":float(lost)})
                        f=controller.command(stop,z[:4],index,feedback)
                        vn=plant.face_jacobian(z[:2],new_face)[0]@z[2:4]
                        check=plant.acceleration(z[:4],f,new_face)[1][0]
                        if abs(vn)<2e-7 and check>1e-6:
                            project_contact(z,new_face)
                            mode=event_id
                            contact_entries.append((stop,"attach",mode))
                    last_end=stop
                t=stop
                if mode is not None:
                    project_contact(z,wall[mode])
                continue
            # A previously retained wall loses positive reaction at a force change.
            continue

    grid=np.unique(np.r_[np.linspace(0,end,round(end/sample)+1),
                         [b for row in rows for b in row[:1]],end])
    starts=[row[0] for row in rows]
    state_rows=[]
    reactions=[]
    commands=[]
    contact_mode=[]
    losses=[]
    for t in grid:
        begin,stop,mode,index,lost,interpolate=rows[max(0,bisect_right(starts,t)-1)]
        state=interpolate(t)
        f=controller.command(t,state[:4],index,feedback)
        _,load=plant.acceleration(state[:4],f,wall[mode] if mode is not None else None)
        state_rows.append(state)
        reactions.append(load)
        commands.append(f)
        contact_mode.append(-1 if mode is None else mode)
        losses.append(lost)
    history=np.array(state_rows)
    energy=np.array([plant.energy(a[:4]) for a in history])
    balance=energy-energy0-history[:,4]+history[:,6]+np.array(losses)-kick_energy*(grid>=kick_time)
    return {"t":grid,"z":history[:,:4],"work":history[:,5],"energy":energy,"balance":balance,
            "force":np.array(commands),"reaction":np.array(reactions),"impacts":hit_records,
            "stages":contact_entries,"mode":np.array(contact_mode),"impact_loss":np.array(losses)}
