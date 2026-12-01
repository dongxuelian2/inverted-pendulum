"""Constrained time-varying feedback for the fully coupled nonlinear plant."""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicHermiteSpline
from scipy.linalg import expm, solve_discrete_are

from optimize import FORCE, POWER, symbolic


class Controller:
    def __init__(self,plant,reference,step=.014):
        self.plant=plant
        self.duration=reference["duration"]
        self.step=step
        states=np.array(reference["states"])
        self.force=np.array(reference["forces"])
        self.knots=np.linspace(0.,self.duration,len(states))
        self.end=states[-1].copy()
        self.ticks=np.arange(0.,self.duration,step)
        flow,linearize=symbolic(plant)
        slopes=np.array([np.asarray(flow(s,u)).ravel() for s,u in zip(states,self.force)])
        self.path=CubicHermiteSpline(self.knots,states,slopes)
        q=np.diag([19.,130.,137.,4.,5.,6.])
        r=np.array([[.14]])

        def pair(z,f):
            a,b=(np.asarray(item) for item in linearize(z,f))
            augmented=np.block([[a,b],[np.zeros((1,7))]])
            transition=expm(step*augmented)[:6]
            return transition[:,:6],transition[:,6:]

        def gain(a,b,p):
            return np.linalg.solve(r+b.T@p@b,b.T@p@a)

        a,b=pair(self.end,0.)
        value=solve_discrete_are(a,b,q,r)
        self.balance=gain(a,b,value).ravel()
        rows=[]
        for tick in self.ticks[::-1]:
            a,b=pair(self.path(tick),self.nominal(tick))
            k=gain(a,b,value)
            value=q+a.T@value@(a-b@k)
            value=(value+value.T)/2
            rows.append(k.ravel())
        self.feedback=np.array(rows[::-1])

    def nominal(self,t):
        return np.interp(t,self.knots,self.force)

    def command(self,t,z,closed,schedule_time=None):
        clock=t if schedule_time is None else schedule_time
        if clock>=self.duration:
            ref,k,f=self.end,self.balance,0.
        else:
            interval=max(0,np.searchsorted(self.ticks,clock,side="right")-1)
            ref,k,f=self.path(t),self.feedback[interval],self.nominal(t)
        if closed:
            e=z-ref
            e[1:3]=np.sin(e[1:3])
            f-=k@e
        feasible=min(FORCE,POWER/max(abs(z[3]),.01))
        return float(np.clip(f,-feasible,feasible))


def replay(plant,reference,kick=0.,kick_time=1.1,closed=True,method="DOP853",sample=.014,tail=1.8):
    controller=Controller(plant,reference)
    end=controller.duration+tail
    initial=np.array(reference["states"][0])
    E0=sum(plant.energy(initial))
    z=np.r_[initial,np.zeros(4)]
    incident=0.
    cuts=sorted({k for k in (0.,end,controller.duration,kick_time,*controller.ticks,*controller.knots) if 0<=k<=end})
    grid=np.unique(np.r_[np.linspace(0,end,round(end/sample)+1),[k for k in (kick_time,controller.duration) if 0<k<end]])

    def derivative(t,full,clock):
        state=full[:6]
        force=controller.command(t,state,closed,clock)
        power=force*state[3]
        loss=plant.cart_drag*state[3]**2+plant.damping_rate*(plant.inertias@state[4:]**2)
        return np.r_[plant.dynamics(state,force),power,abs(power),loss,abs(state[3])]

    rows=[]
    for left,right in zip(cuts[:-1],cuts[1:]):
        if left==kick_time:
            before=sum(plant.energy(z[:6]))
            z[4:6]+=kick*np.array([1.,-.81])
            incident=sum(plant.energy(z[:6]))-before
        clock=(left+right)/2
        sol=solve_ivp(derivative,(left,right),z,args=(clock,),dense_output=True,method=method,
                      atol=3e-12,rtol=3e-10,max_step=.022)
        if not sol.success:
            raise RuntimeError(sol.message)
        mask=(grid>=left)&((grid<right) if right<end else (grid<=right))
        if np.any(mask):
            rows.extend(sol.sol(grid[mask]).T)
        z=sol.y[:,-1].copy()
    history=np.array(rows)
    states=history[:,:6]
    power=np.array([controller.command(t,z,closed) for t,z in zip(grid,states)])
    energy=np.array([plant.energy(z) for z in states])
    residual=energy.sum(axis=1)-E0-history[:,6]+history[:,8]-incident*(grid>=kick_time)
    return {"t":grid,"z":states,"force":power,"energy":energy,"work":history[:,7],
            "path":history[:,9],"residual":residual,
            "relative":np.array([plant.relative_energies(z) for z in states]),
            "flux":np.array([plant.modal_energy_flux(z,u) for z,u in zip(states,power)])}
