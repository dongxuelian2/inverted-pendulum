"""Contact-implicit time stepping and relaxed complementarity continuation."""

import casadi as ca
import numpy as np

FORCE = 19.
TRAVEL = .635
SPEED = 2.9
POWER = 49.
REACTION = 36.
IMPULSE = .90
COARSE_IMPULSE = .50
CLEARANCE = .012


def symbolic(plant):
    z=ca.SX.sym("state",4)
    u=ca.SX.sym("force")
    x,a,v,w=z[0],z[1],z[2],z[3]
    s,c=ca.sin(a),ca.cos(a)
    m,l=plant.tip_mass,plant.length
    mass=ca.vertcat(ca.horzcat(plant.cart_mass+m,m*l*c),ca.horzcat(m*l*c,m*l*l))
    bias=ca.vertcat(-m*l*s*w*w+plant.cart_drag*v,-m*plant.gravity*l*s+plant.pivot_drag*w)
    free=ca.solve(mass,ca.vertcat(u,0)-bias)
    tip=ca.vertcat(x+l*s,l*c)
    flow=ca.vertcat(v,w,free)
    normals=ca.DM(np.array([face.normal for face in plant.surfaces]))
    tangents=ca.DM(np.array([face.tangent for face in plant.surfaces]))
    offset=ca.DM([face.offset for face in plant.surfaces])
    gaps=normals@tip-offset
    j=ca.jacobian(tip,z)[:,:2]
    jn=normals@j
    jt=tangents@j
    friction=-plant.friction*ca.tanh(jt@z[2:]/.055)
    directions=ca.solve(mass,jn.T + jt.T@ca.diag(friction))
    energy=.5*ca.dot(z[2:],mass@z[2:])+m*plant.gravity*l*c
    return (ca.Function("data",[z,u],[flow,gaps,directions,energy]),
            ca.Function("linearize",[z,u],[ca.jacobian(flow,z),ca.jacobian(flow,u)]))


def from_rigid(rigid,mirror=False):
    z=np.asarray(rigid["states"]).copy()
    f=np.asarray(rigid["forces"]).copy()
    if mirror:
        z[:,0] *= -1
        z[:,1] = 2*np.pi-z[:,1]
        z[:,2:] *= -1
        f *= -1
    return {"states":z.tolist(),"forces":f.tolist(),"end_angle": 2*np.pi if mirror else 0.}


def plan(plant, seed, policy, duration=1.85, intervals=68, bias=.55, clearance=CLEARANCE):
    if policy not in ("avoid","allow","exploit"):
        raise ValueError("Unknown policy")
    data,_=symbolic(plant)
    dt=duration/intervals
    k=len(plant.surfaces)
    opt=ca.Opti()
    z=opt.variable(4,intervals+1)
    f=opt.variable(1,intervals)
    endpoint=seed.get("end_angle",0.)
    opt.subject_to(z[:,0]==[0.,np.pi,0.,0.])
    opt.subject_to(z[:,-1]==[0.,endpoint,0.,0.])
    opt.subject_to(opt.bounded(-.96*FORCE,f,.96*FORCE))
    opt.subject_to(opt.bounded(max(-.96*TRAVEL,plant.left+.01),z[0,:],
                               min(.96*TRAVEL,plant.right-.01)))
    opt.subject_to(opt.bounded(-.94*SPEED,z[2,:],.94*SPEED))
    power=ca.times(f,(z[2,:-1]+z[2,1:])/2)
    opt.subject_to(opt.bounded(-.93*POWER,power,.93*POWER))
    mid=(z[:,1:]+z[:,:-1])/2
    vec=ca.SX.sym("vec",4)
    force=ca.SX.sym("force")
    kick=ca.SX.sym("kick",k)
    flow,gap,directions,_=data(vec,force)
    update=ca.Function("steps",[vec,force,kick],[flow[2:]*dt+directions@kick])
    _,gaps,_,_=data.map(intervals+1)(z,ca.horzcat(f,f[:,-1]))
    if policy=="avoid":
        normal=ca.DM.zeros(k,intervals)
        opt.subject_to(ca.vec(gaps)>=clearance)
    else:
        normal=opt.variable(k,intervals)
        opt.subject_to(opt.bounded(0.,ca.vec(normal),COARSE_IMPULSE))
        opt.subject_to(ca.vec(gaps)>=0.)
        tolerance=opt.parameter()
        opt.subject_to(ca.vec(ca.times(normal,gaps[:,1:]))<=tolerance)
        # Keep sustained contact force bounded after a compression step.
        opt.subject_to(ca.vec(normal[:,1:]+normal[:,:-1]) <= COARSE_IMPULSE+2*dt*REACTION)
    response=update.map(intervals)(mid,f,normal)
    opt.subject_to(z[2:,1:]-z[2:,:-1] == response)
    opt.subject_to(z[:2,1:]-z[:2,:-1] == dt*(z[2:,1:] if policy!="avoid" else mid[2:,:]))
    if policy=="exploit":
        opt.subject_to(ca.sum1(ca.sum2(normal))>=.085)
    # The reward is applied to total impulse, without identifying a face or time.
    work=dt*ca.sum2(ca.sqrt(power**2+.23**2))
    objective=work+.008*ca.sumsqr(f[:,1:]-f[:,:-1])+.0008*dt*ca.sumsqr(f)
    if policy!="avoid":
        objective += (.18 if policy=="allow" else -bias)*ca.sum1(ca.sum2(normal))
    opt.minimize(objective)
    grid=np.linspace(0,1,intervals+1)
    old=np.asarray(seed["states"])
    old_grid=np.asarray(seed.get("times",np.linspace(0,seed.get("duration",duration),len(old))))
    old_grid=old_grid/old_grid[-1]
    guess=np.array([np.interp(grid,old_grid,col) for col in old.T])
    opt.set_initial(z,guess)
    force_guess=np.asarray(seed["forces"]).ravel()
    opt.set_initial(f,np.interp((grid[1:]+grid[:-1])/2,(old_grid[:-1]+old_grid[1:])/2 if len(old_grid)==len(force_guess)+1 else np.linspace(0,1,len(force_guess)),force_guess))
    opt.solver("ipopt",{"print_time":False},{"print_level":0,"sb":"yes","max_iter":250,"tol":3e-8,
                 "acceptable_tol":2e-6})
    actual=None
    continuation=(None,) if policy=="avoid" else (2e-4,1e-5,4e-7,1e-8)
    for relaxed in continuation:
        if relaxed is not None:
            opt.set_value(tolerance,relaxed)
        sol=opt.solve_limited()
        actual,lo,hi=(np.asarray(sol.value(part)) for part in (opt.g,opt.lbg,opt.ubg))
        error=float(max(0.,np.max(lo-actual),np.max(actual-hi)))
        if not np.isfinite(actual).all() or error>3e-5:
            raise RuntimeError(f"{policy} transcription constraint residual {error:.4g}")
        if relaxed is not None:
            for variable in (z,f,normal):
                opt.set_initial(variable,sol.value(variable))
    return {"states":sol.value(z).T.tolist(),"forces":sol.value(f).tolist(),
            "normal":sol.value(normal).T.tolist(),"objective":float(sol.value(opt.f)),
            "end_angle":endpoint,"duration":duration,"residual":error,"status":sol.stats()["return_status"],
            "policy":policy}


def refine(plant, seed, policy, intervals=60, support=.035):
    """Impulse-at-knot transcription with independent sustained reactions."""
    duration=seed["duration"]
    dt=duration/intervals
    endpoint=seed["end_angle"]
    count=len(plant.surfaces)
    data,_=symbolic(plant)
    opt=ca.Opti()
    z=opt.variable(4,intervals+1)
    f=opt.variable(1,intervals)
    before=opt.variable(2,intervals)
    load=opt.variable(count,intervals)
    impulse=opt.variable(count,intervals)
    tolerance=opt.parameter()
    opt.subject_to(z[:,0]==[0.,np.pi,0.,0.])
    opt.subject_to(z[:,-1]==[0.,endpoint,0.,0.])
    opt.subject_to(opt.bounded(-.96*FORCE,f,.96*FORCE))
    opt.subject_to(opt.bounded(0,ca.vec(load),.93*REACTION))
    opt.subject_to(opt.bounded(0,ca.vec(impulse),IMPULSE))
    initial=z[:,:-1]
    arrival=ca.vertcat(z[:2,1:],before)
    departure=z[:,1:]
    prob=ca.SX.sym("z",4)
    act=ca.SX.sym("f")
    nload=ca.SX.sym("load",count)
    flow,gaps,direction,energy=data(prob,act)
    world_normals=ca.DM(np.array([s.normal for s in plant.surfaces]))
    tip_v=ca.vertcat(prob[2]+plant.length*ca.cos(prob[1])*prob[3],-plant.length*ca.sin(prob[1])*prob[3])
    normal_v=world_normals@tip_v
    running=ca.Function("hybrid_flow",[prob,act,nload],[
        flow+ca.vertcat(ca.SX.zeros(2),direction@nload),gaps,normal_v,energy])
    a,gap0,_,_=running.map(intervals)(initial,f,load)
    b,gap1,vin,Eminus=running.map(intervals)(arrival,f,load)
    midpoint=(initial+arrival)/2+dt*(a-b)/8
    middle,gapmid,_,_=running.map(intervals)(midpoint,f,load)
    opt.subject_to(arrival-initial == dt*(a+4*middle+b)/6)
    nudge=ca.Function("wall_impulse",[prob,act,nload],[direction@nload,gaps,normal_v,energy])
    jump,gap_after,vout,Eplus=nudge.map(intervals)(departure,f,impulse)
    opt.subject_to(departure[2:,:]-before == jump)
    opt.subject_to(ca.vec(ca.horzcat(gap0,gap1,gapmid))>=0)
    opt.subject_to(ca.vec(load*(gap0+gap1+gapmid))<=tolerance)
    opt.subject_to(ca.vec(impulse*gap_after)<=tolerance)
    opt.subject_to(opt.bounded(-tolerance,ca.vec(impulse*(vout+plant.restitution*vin)),tolerance))
    opt.subject_to(ca.vec(impulse*vin)<=tolerance)
    opt.subject_to(Eplus-Eminus<=tolerance)
    samples=ca.horzcat(z,midpoint,arrival)
    opt.subject_to(opt.bounded(max(-.96*TRAVEL,plant.left+.007),samples[0,:],
                               min(.96*TRAVEL,plant.right-.007)))
    opt.subject_to(opt.bounded(-.94*SPEED,samples[2,:],.94*SPEED))
    power=ca.horzcat(f*initial[2,:],f*midpoint[2,:],f*before[0,:])
    opt.subject_to(opt.bounded(-.93*POWER,power,.93*POWER))
    if policy=="exploit":
        opt.subject_to(dt*ca.sum1(ca.sum2(load))>=support)
        opt.subject_to(ca.sum1(ca.sum2(impulse))>=.07)
    smooth=ca.sqrt(power**2+.20**2)
    work=dt*(ca.sum2(smooth[:,:intervals])+4*ca.sum2(smooth[:,intervals:2*intervals])
             +ca.sum2(smooth[:,2*intervals:]))/6
    cost=work+.006*ca.sumsqr(f[:,1:]-f[:,:-1])+.001*dt*ca.sumsqr(f)
    cost+=.09*ca.sumsqr(impulse)+.004*dt*ca.sumsqr(load)
    target=np.asarray(seed["states"])
    mesh=np.linspace(0,1,intervals+1)
    seed_z=np.array([np.interp(mesh,np.linspace(0,1,len(target)),v) for v in target.T])
    opt.set_initial(z,seed_z)
    old_f=np.asarray(seed["forces"])
    opt.set_initial(f,np.interp((mesh[1:]+mesh[:-1])/2,np.linspace(0,1,len(old_f)),old_f))
    opt.set_initial(before,seed_z[2:,1:])
    if "normal" in seed:
        for row,normal in enumerate(np.array(seed["normal"]).T):
            guess=np.interp((mesh[1:]+mesh[:-1])/2,np.linspace(0,1,len(normal)),normal)
            opt.set_initial(load[row,:],guess/dt)
            opt.set_initial(impulse[row,:],.4*guess)
    opt.minimize(cost)
    opt.solver("ipopt",{"print_time":False},{"print_level":0,"sb":"yes","max_iter":240,"tol":2e-8,
               "acceptable_tol":2e-6})
    for value in (.002, .0001, 4e-6, 1e-7):
        opt.set_value(tolerance,value)
        solution=opt.solve_limited()
        vals,lo,hi=(np.array(solution.value(c)) for c in (opt.g,opt.lbg,opt.ubg))
        error=float(max(0.,np.max(lo-vals),np.max(vals-hi)))
        if not np.isfinite(vals).all() or error>1e-5:
            raise RuntimeError(f"{policy} resolved residual {error:.3g} at tolerance {value:g}")
        for candidate in (z,f,before,load,impulse):
            opt.set_initial(candidate,solution.value(candidate))
    return {"states":solution.value(z).T.tolist(),"forces":solution.value(f).tolist(),
            "preimpact":solution.value(before).T.tolist(),"normal":solution.value(impulse).T.tolist(),
            "load":solution.value(load).T.tolist(),"duration":duration,"end_angle":endpoint,
            "objective":float(solution.value(opt.f)),"status":solution.stats()["return_status"],
            "residual":error,"policy":policy}
