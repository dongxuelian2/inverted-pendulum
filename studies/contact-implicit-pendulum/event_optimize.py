"""Hybrid polishing with free phase times over a finite contact-mode union."""

import casadi as ca
import numpy as np

from optimize import FORCE, IMPULSE, POWER, REACTION, SPEED, TRAVEL, symbolic


def polish(plant, seed, face_index, support, slip_sign, intervals=(28, 9, 30), min_impulse=.018, min_dwell=.018, reserve=.004):
    wall=plant.surfaces[face_index]
    nx,ny=wall.normal
    count0,countc,count1=intervals
    boundary=np.full(len(plant.surfaces),reserve)
    boundary[face_index]=0.
    boundary=ca.DM(boundary)
    duration=seed["duration"]
    goal=seed["end_angle"]
    opt=ca.Opti()
    t_hit=opt.variable()
    dwell=opt.variable() if support else 0.
    remaining=duration-t_hit-dwell
    opt.subject_to(opt.bounded(.27,t_hit,duration-.28))
    opt.subject_to(remaining>=.24)
    if support:
        opt.subject_to(opt.bounded(min_dwell,dwell,.42))
    informative=ca.SX.sym("state",4)
    command=ca.SX.sym("force")
    model,_=symbolic(plant)
    free,gap,direction,energy=model(informative,command)
    free_flow=ca.Function("free",[informative,command],[free,gap,energy])
    length,mass=plant.length,plant.tip_mass
    angle=informative[1]
    sine,cosine=ca.sin(angle),ca.cos(angle)
    norm=ca.DM(wall.normal)
    tang=ca.DM(wall.tangent)
    jac=ca.vertcat(ca.horzcat(1,length*cosine),ca.horzcat(0,-length*sine))
    jn=norm.T@jac
    jt=tang.T@jac
    h=ca.vertcat(ca.horzcat(plant.cart_mass+mass,mass*length*cosine),
                 ca.horzcat(mass*length*cosine,mass*length**2))
    impulse_dir=ca.solve(h,jn.T-plant.friction*slip_sign*jt.T)
    maps=ca.Function("impulse_map",[informative],[impulse_dir,jn,jt])
    curvature=-length*informative[3]**2*(nx*sine+ny*cosine)
    load=-(jn@free[2:]+curvature)/(jn@direction[:,face_index])
    contact_flow=ca.Function("supported",[informative,command],
                             [free+ca.vertcat(0,0,load*direction[:,face_index]),gap,load])

    def arc(n,dt,start=None,stop=None):
        z=opt.variable(4,n+1)
        f=opt.variable(1,n)
        left,right=z[:,:-1],z[:,1:]
        a,ga,_=free_flow.map(n)(left,f)
        b,gb,_=free_flow.map(n)(right,f)
        midpoint=(left+right)/2+dt*(a-b)/8
        c,gc,_=free_flow.map(n)(midpoint,f)
        opt.subject_to(right-left==dt*(a+4*c+b)/6)
        opt.subject_to(ca.vec(ca.horzcat(ga,gb,gc)-ca.repmat(boundary,1,3*n))>=0.)
        if start is not None:
            opt.subject_to(z[:,0]==start)
        if stop is not None:
            opt.subject_to(z[:,-1]==stop)
        integrand=engineering(z,f,midpoint,dt)
        return z,f,integrand

    def engineering(z,f,midpoint,dt):
        all_states=ca.horzcat(z,midpoint)
        opt.subject_to(opt.bounded(max(-.96*TRAVEL,plant.left+.009),all_states[0,:],
                                   min(.96*TRAVEL,plant.right-.009)))
        opt.subject_to(opt.bounded(-.94*SPEED,all_states[2,:],.94*SPEED))
        opt.subject_to(opt.bounded(-.96*FORCE,f,.96*FORCE))
        p0,p1,pm=f*z[2,:-1],f*z[2,1:],f*midpoint[2,:]
        opt.subject_to(opt.bounded(-.94*POWER,ca.horzcat(p0,pm,p1),.94*POWER))
        smooth=lambda p: ca.sqrt(p**2+.16**2)
        return dt/6*ca.sum2(smooth(p0)+4*smooth(pm)+smooth(p1))+.003*ca.sumsqr(f[:,1:]-f[:,:-1])

    a,f0,work0=arc(count0,t_hit/count0,start=[0.,np.pi,0.,0.])
    minus=a[:,-1]
    mobility,normal_jac,tangent_jac=maps(minus)
    impulse=opt.variable()
    opt.subject_to(opt.bounded(min_impulse,impulse,.99*IMPULSE))
    opt.subject_to(normal_jac@minus[2:]<=-.02)
    _,g_minus,e_minus=free_flow(minus,0.)
    opt.subject_to(g_minus[face_index]==0.)
    after=minus[2:]+mobility*impulse
    opt.subject_to(normal_jac@after==-plant.restitution*(normal_jac@minus[2:]))
    opt.subject_to(slip_sign*(tangent_jac@after)>=0.)
    plus=ca.vertcat(minus[:2],after)
    _,_,e_plus=free_flow(plus,0.)
    opt.subject_to(e_plus<=e_minus)
    first=plus
    workc=0.

    def on_wall(z):
        a,v=z[0,:],z[1,:]
        x=wall.offset/nx-length*(ca.sin(a)+(ny/nx)*ca.cos(a))
        rate=-length*(ca.cos(a)-(ny/nx)*ca.sin(a))*v
        return ca.vertcat(x,a,rate,v)

    if support:
        y=opt.variable(2,countc+1)
        fc=opt.variable(1,countc)
        seated=on_wall(y)
        # The normal position and speed follow identically from the parameterization.
        opt.subject_to(seated[[1,3],0]==plus[[1,3]])
        left,right=seated[:,:-1],seated[:,1:]
        ra,ga,la=contact_flow.map(countc)(left,fc)
        rb,gb,lb=contact_flow.map(countc)(right,fc)
        dt=dwell/countc
        mid=(y[:,:-1]+y[:,1:])/2+dt*(ra[[1,3],:]-rb[[1,3],:])/8
        midstate=on_wall(mid)
        rc,gc,lc=contact_flow.map(countc)(midstate,fc)
        opt.subject_to(y[:,1:]-y[:,:-1]==dt*(ra[[1,3],:]+4*rc[[1,3],:]+rb[[1,3],:])/6)
        opt.subject_to(opt.bounded(0.,ca.horzcat(la,lb,lc),.95*REACTION))
        opt.subject_to(dt*ca.sum2(lc)>=.025)
        inactive=[i for i in range(len(plant.surfaces)) if i!=face_index]
        opt.subject_to(ca.vec(ca.horzcat(ga[inactive,:],gb[inactive,:],gc[inactive,:]))>=0.)
        workc=engineering(seated,fc,midstate,dt)
        first=seated[:,-1]

    b,f1,work1=arc(count1,remaining/count1,start=first,stop=[0.,goal,0.,0.])
    if support:
        _,_,release=contact_flow(first,f1[0,0])
        opt.subject_to(release<=-.08)
    else:
        _,_,opening=contact_flow(plus,f1[0,0])
        if plant.restitution==0.:
            opt.subject_to(opening<=-.06)
    objective=work0+workc+work1+.085*dwell+.065*impulse
    opt.minimize(objective)
    state=np.array(seed["states"])
    force=np.array(seed["forces"])
    old_times=np.asarray(seed.get("times",np.linspace(0,duration,len(state))))
    distances=np.array([plant.gap(q,wall) for q in state[:,:2]])
    middle=np.where((old_times>.32)&(old_times<duration-.30))[0]
    percent=middle[np.argmin(distances[middle])]
    impact_guess=old_times[percent]
    contact_guess=max(.065,min_dwell) if support else 0.
    opt.set_initial(t_hit,impact_guess)
    opt.set_initial(impulse,.28)
    if support:
        opt.set_initial(dwell,contact_guess)

    def init(z,u,gr,subset=None):
        axes=np.arange(4) if subset is None else subset
        opt.set_initial(z,np.array([np.interp(gr,old_times,state[:,i]) for i in axes]))
        opt.set_initial(u,np.interp((gr[:-1]+gr[1:])/2,(old_times[:-1]+old_times[1:])/2,force))

    init(a,f0,np.linspace(0,impact_guess,count0+1))
    if support:
        init(y,fc,np.linspace(impact_guess,impact_guess+contact_guess,countc+1),[1,3])
    init(b,f1,np.linspace(impact_guess+contact_guess,duration,count1+1))
    opt.solver("ipopt",{"print_time":False},{"print_level":0,"sb":"yes","max_iter":330,
               "tol":1e-8,"acceptable_tol":2e-6})
    solution=opt.solve_limited()
    vals,lo,hi=(np.array(solution.value(c)) for c in (opt.g,opt.lbg,opt.ubg))
    error=float(max(0.,np.max(lo-vals),np.max(vals-hi)))
    if not np.isfinite(vals).all() or error>7e-6:
        raise RuntimeError(f"Mode candidate constraint residual {error:.4g}")
    hit=float(solution.value(t_hit))
    lap=float(solution.value(dwell)) if support else 0.
    pre=solution.value(a).T
    post=solution.value(b).T
    times=np.r_[np.linspace(0,hit,count0+1)[:-1],
                np.linspace(hit,hit+lap,countc+1)[:-1] if support else [],
                np.linspace(hit+lap,duration,count1+1)]
    if support:
        middle=np.array(solution.value(seated)).T
        states=np.r_[pre[:-1],middle[:-1],post]
        arrivals=np.r_[pre[1:,2:],middle[1:,2:],post[1:,2:]]
        inputs=np.r_[solution.value(f0),solution.value(fc),solution.value(f1)]
    else:
        states=np.r_[pre[:-1],post]
        arrivals=np.r_[pre[1:,2:],post[1:,2:]]
        inputs=np.r_[solution.value(f0),solution.value(f1)]
    return {"states":states.tolist(),"forces":inputs.tolist(),"preimpact":arrivals.tolist(),
            "times":times.tolist(),"duration":duration,"end_angle":goal,"face":face_index,
            "impact_time":hit,"support_time":lap,"impulse":float(solution.value(impulse)),
            "objective":float(solution.value(opt.f)),"status":solution.stats()["return_status"],
            "residual":error,"policy":"exploit" if support else "allow"}
