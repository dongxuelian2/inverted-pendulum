"""Constrained nonlinear swing-up and coordination comparisons."""

import casadi as ca
import numpy as np

FORCE=23.
TRAVEL=1.13
SPEED=3.25
POWER=68.
DEADLINE=2.8


def symbolic(plant):
    z=ca.SX.sym("state",6)
    u=ca.SX.sym("force")
    angle,omega=z[1:3],z[4:6]
    moment=ca.DM(plant.first_moments)
    inertia=ca.DM(plant.inertias)
    c=moment*ca.cos(angle)
    mass=ca.vertcat(ca.horzcat(plant.translated_mass,c.T),
                    ca.horzcat(c,ca.diag(inertia)))
    rhs=ca.vertcat(u-plant.cart_drag*z[3]+ca.dot(moment,ca.sin(angle)*omega**2),
                   plant.gravity*moment*ca.sin(angle)-plant.damping_rate*inertia*omega)
    flow=ca.vertcat(z[3:],ca.solve(mass,rhs))
    return (ca.Function("flow",[z,u],[flow]),
            ca.Function("linearize",[z,u],[ca.jacobian(flow,z),ca.jacobian(flow,u)]))


def analytic_seed(duration, start, goal, stagger):
    s=np.linspace(0.,1.,80)
    x=.34*(np.cos(2*np.pi*s)-1)*np.sin(np.pi*s)
    xd=(.34*(-2*np.pi*np.sin(2*np.pi*s)*np.sin(np.pi*s)
              +np.pi*(np.cos(2*np.pi*s)-1)*np.cos(np.pi*s)))/duration
    q=np.empty((len(s),2))
    w=np.empty_like(q)
    windows=((0.,1.-stagger),(stagger,1.)) if stagger>=0 else ((-stagger,1.),(0.,1.+stagger))
    for i,(a,b) in enumerate(windows):
        tau=np.clip((s-a)/(b-a),0,1)
        progress=tau*tau*(3-2*tau)
        rate=6*tau*(1-tau)/(duration*(b-a))
        q[:,i]=start[i]+(goal[i]-start[i])*progress
        w[:,i]=(goal[i]-start[i])*rate
    return {"states":np.c_[x,q,xd,w].tolist(),"forces":np.zeros_like(s).tolist()}


def optimize(plant, seed=None, *, method="joint", duration=DEADLINE, intervals=72,
             start=(np.pi,np.pi), goal=(0.,0.), transfer_angle=None):
    flow,_=symbolic(plant)
    guess=seed or analytic_seed(duration,start,goal,.17)
    op=ca.Opti()
    z=op.variable(6,intervals+1)
    u=op.variable(1,intervals+1)
    dt=duration/intervals
    slope=flow.map(intervals+1)(z,u)
    left,right=z[:,:-1],z[:,1:]
    fl,fr=slope[:,:-1],slope[:,1:]
    mid=(left+right)/2+dt*(fl-fr)/8
    middle_u=(u[:,:-1]+u[:,1:])/2
    fm=flow.map(intervals)(mid,middle_u)
    op.subject_to(right-left==dt*(fl+4*fm+fr)/6)
    op.subject_to(z[:,0]==np.r_[0.,start,np.zeros(3)])
    op.subject_to(z[:,-1]==np.r_[0.,goal,np.zeros(3)])
    both=ca.horzcat(z,mid)
    op.subject_to(op.bounded(-.95*TRAVEL,both[0,:],.95*TRAVEL))
    op.subject_to(op.bounded(-.94*SPEED,both[3,:],.94*SPEED))
    op.subject_to(op.bounded(-.93*FORCE,u,.93*FORCE))
    power=u*z[3,:]
    p_mid=middle_u*mid[3,:]
    op.subject_to(op.bounded(-.92*POWER,ca.horzcat(power,p_mid),.92*POWER))
    integral=ca.sqrt(power**2+.16**2)
    work=dt/6*ca.sum2(integral[:,:-1]+4*ca.sqrt(p_mid**2+.16**2)+integral[:,1:])
    cost=work+.0045*ca.sumsqr(u[:,1:]-u[:,:-1])+.001*dt*ca.sumsqr(u)
    if method=="sync":
        delta=both[1,:]-both[2,:]
        cost+=26*dt*ca.sum2(1-ca.cos(delta))
    if method=="sequence":
        transfer=round(.51*intervals)
        op.subject_to(op.bounded(-.12,z[1,transfer]-goal[0],.12))
        op.subject_to(op.bounded(-.5,z[4,transfer],.5))
        # The first rod is held in its upright sector during the second capture.
        op.subject_to(op.bounded(-.68,z[1,transfer:]-goal[0],.68))
        pending=2.6 if transfer_angle is None else transfer_angle
        op.subject_to(z[2,transfer]>=pending)
        op.subject_to(z[2,transfer]<=4.)
    op.minimize(cost)
    grid=np.linspace(0,1,intervals+1)
    source=np.asarray(guess["states"])
    x=np.array([np.interp(grid,np.linspace(0,1,len(col)),col) for col in source.T])
    forces=np.asarray(guess["forces"])
    op.set_initial(z,x)
    op.set_initial(u,np.interp(grid,np.linspace(0,1,len(forces)),forces))
    op.solver("ipopt",{"print_time":False},{"print_level":0,"sb":"yes","max_iter":320,
              "tol":3e-8,"acceptable_tol":2e-6})
    result=op.solve_limited()
    vals,lo,hi=(np.array(result.value(part)) for part in (op.g,op.lbg,op.ubg))
    error=float(max(0.,np.max(lo-vals),np.max(vals-hi)))
    if not np.isfinite(vals).all() or error>6e-6:
        raise RuntimeError(f"{method} residual {error:.5g}")
    return {"states":result.value(z).T.tolist(),"forces":result.value(u).tolist(),"duration":duration,
            "objective":float(result.value(op.f)),"method":method,"residual":error,
            "status":result.stats()["return_status"],"start":list(start),"goal":list(goal)}
