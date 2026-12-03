"""Constrained operating-point modes, sampled compliance, and turning stability."""

from functools import lru_cache

import numpy as np
from scipy.linalg import eig, expm
from scipy.optimize import differential_evolution, root

from control import APPROACH, CONTROL_PERIOD, DURATIONS, POWER_CAP, Settings, control
from experiment import command, settings_geometry
from geometry import ARM, CAP, COUNT, HEAD, HEIGHT, LENGTH, LOADER, MODULES, NQ, RADIUS, REAR, RIGID_BASE, TAIL, WORK, stock_point
from machining import Grid, STOCK_MODULUS
from model import plant, relative_observation


def derivative(function, x, epsilon=2e-6):
    h = np.eye(len(x))*epsilon
    return np.column_stack([(function(x+k)-function(x-k))/(2*epsilon) for k in h])


def operating_point(settings):
    grid = Grid(39,24)
    blank = np.full((grid.nx,grid.na),RADIUS)
    gram,bend = grid.properties(blank,STOCK_MODULUS*settings.flex)
    anchors,bias = settings_geometry(settings)
    q_arm,vr,ar,positions,_ = command(settings,anchors,APPROACH,DURATIONS[APPROACH],
                                       DURATIONS[APPROACH],0,0.)
    q = np.r_[q_arm,[0.,0.,HEIGHT,0.,0.,0.,0.,0.,0.,0.]]
    v = np.zeros(NQ)
    latches = np.zeros(COUNT)
    latches[[HEAD,TAIL]] = 1.
    flags = np.zeros(2,dtype=bool)

    def state(q,v):
        return plant(q,v,anchors,gram,bend,settings.brace,latches,flags,flags,blank,grid.dx,grid.da,settings.gain)

    loaded = np.r_[WORK:WORK+5,WORK+6:NQ]

    def balance(x):
        variable = q.copy()
        variable[loaded] = x
        p = state(variable,v)
        return (p[5]-p[1])[loaded]

    # This saddle-point trim uses center/pitch guesses with gravity-loaded bearing separation.
    guess = q[loaded].copy()
    guess[:2] += 3e-5
    guess[2] -= .0018
    solved = root(balance,guess,method="lm",options={"ftol":1e-13,"xtol":1e-13})
    q[loaded] = solved.x
    if np.linalg.norm(balance(solved.x)) > 1e-5:
        raise RuntimeError("Unable to trim the stock position.")
    return q,state,positions,anchors,bias


def model_linearization(settings, closed=True):
    q,state,pref,anchors,bias=operating_point(settings)
    v = np.zeros(NQ)
    data = state(q,v)
    # Shaft angles and unloaded passive rest phase coordinates are cyclic at trim.
    locked = [i*ARM+j for i in RIGID_BASE for j in range(2)] if settings.rigid else []
    cyclic = [HEAD*ARM+5,TAIL*ARM+5,LOADER*ARM+5,WORK+5]
    keep_v = np.array([i for i in range(NQ) if i not in locked])
    keep_q = np.array([i for i in keep_v if i not in cyclic])
    motors = np.array([i for i in keep_v if i < WORK and CAP.reshape(-1)[i] > 0.])
    M = data[0][np.ix_(keep_v,keep_v)]
    inv = np.linalg.inv(M)
    ins = np.eye(NQ)[np.ix_(keep_v,motors)]
    npos,nvel = len(keep_q),len(keep_v)
    size = npos+nvel
    force = lambda p: (p[5]-p[1])[keep_v]
    p_at = lambda x,y: state(q+np.eye(NQ)[:,keep_q] @ x,np.eye(NQ)[:,keep_v] @ y)
    dq,dv = np.zeros(npos),np.zeros(nvel)
    K = derivative(lambda x:force(p_at(x,dv)),dq)
    D = derivative(lambda y:force(p_at(dq,y)),dv)
    A = np.block([[np.zeros((npos,npos)),np.eye(NQ)[np.ix_(keep_q,keep_v)]],
                  [inv @ K,inv @ D]])
    B = np.r_[np.zeros((npos,len(motors))),inv @ ins]

    # Radial displacement and an oriented force pair at the rear study point.
    arms,w = data[3],data[4]
    point = arms[4][REAR]
    x,_,_,_,radial,tangent,jw=relative_observation(w[0],w[1],w[3],w[4],w[6],point,arms[5][REAR],
                                                   np.zeros(ARM),v[WORK:],0.)
    functional = np.zeros((3,NQ))
    functional[:,REAR*ARM:(REAR+1)*ARM] = arms[5][REAR]
    functional[:,WORK:] = -jw
    Jout = radial @ functional
    Jforce = (radial+tangent/.47+.24*w[3][:,0]/.47) @ functional
    Bw = np.r_[np.zeros(npos),inv @ Jforce[keep_v]]
    Cy = np.r_[Jout[keep_q],np.zeros(nvel)]
    if not closed:
        return A,B,Bw,Cy,motors,keep_q,keep_v

    z = np.zeros(WORK)
    cap = CAP.reshape(-1).copy()
    power = POWER_CAP.reshape(-1).copy()
    baseline = data[5].copy()

    def feedback(p,x,y,estimate):
        pos=q+np.eye(NQ)[:,keep_q] @ x
        vel=np.eye(NQ)[:,keep_v] @ y
        return control(pos,vel,q[:WORK],z,z,pref,0.,p,estimate,APPROACH,settings.control_mode,0.,
                       anchors,settings.split,settings.rigid,settings.impedance,bias,cap,power,np.array([1.,1.,0.,0.,0.,0.,0.]))[0][motors]

    Cx = np.c_[derivative(lambda x:feedback(p_at(x,dv),x,dv,baseline),dq),
               derivative(lambda y:feedback(p_at(dq,y),dq,y,baseline),dv)]
    Ef = derivative(lambda ep:feedback(data,dq,dv,baseline+np.eye(NQ)[:,motors] @ ep),np.zeros(len(motors)))
    Fx = np.c_[derivative(lambda x:p_at(x,dv)[5][motors],dq),
               derivative(lambda y:p_at(dq,y)[5][motors],dv)]
    phi = np.zeros((size+len(motors)+1,)*2)
    phi[:size,:size] = A
    phi[:size,size:-1] = B
    phi[:size,-1] = Bw
    phi = expm(CONTROL_PERIOD*phi)[:size,:]
    Ad,Bd,Bf = phi[:,:size],phi[:,size:-1],phi[:,-1]
    alpha = 1.-np.exp(-CONTROL_PERIOD/.016)

    def closed_for(disabled=()):
        enable = np.array([0. if i//ARM in disabled else 1. for i in motors])
        controller = Cx*enable[:,None]
        observer = Ef*enable[:,None]
        return np.block([[Ad+Bd @ (controller+alpha*observer @ Fx), (1.-alpha)*Bd @ observer],
                         [alpha*Fx, (1.-alpha)*np.eye(len(motors))]])
    return closed_for,Bf,Cy,phi.size


def eigen_report(settings):
    A,B,_,_,motors,_,_ = model_linearization(settings,closed=False)
    values,left = eig(A,left=True,right=False)
    unstable = values.real > 1e-4
    margins = np.linalg.norm(left[:,unstable].conj().T @ B,axis=1)
    identity = np.eye(len(A))
    pbh = [np.linalg.svd(np.c_[value*identity-A,B],compute_uv=False)[-1]
           for value in values[unstable]]
    close,_,_,_ = model_linearization(settings)
    exponent = lambda discrete: float(np.log(np.max(np.abs(np.linalg.eigvals(discrete))))/CONTROL_PERIOD)
    full_exponent = exponent(close())
    disabled = {name:exponent(close((i,))) for i,name in enumerate(MODULES)}
    return {"open_unstable":int(np.sum(unstable)),"open_max_real_per_s":float(np.max(values.real)),
            "min_unstable_mode_actuation":float(np.min(margins)),
            "min_unstable_pbh_singular":float(np.min(pbh)),
            "sampled_max_real_per_s":full_exponent,"module_disabled_max_real_per_s":disabled}


def response(settings, hz):
    close,force,readout,_ = model_linearization(settings)
    matrix = close()
    output = np.r_[readout,np.zeros(len(matrix)-len(readout))]
    load = np.r_[force,np.zeros(len(matrix)-len(force))]
    values,left,right = eig(matrix,left=True)
    pairing = np.sum(np.conj(left)*right,axis=0)
    good = np.abs(pairing)>1e-10
    if np.all(good):
        weights = (output @ right)*(left.conj().T @ load)/pairing
        return np.sum(weights[None,:]/(np.exp(2j*np.pi*hz[:,None]*CONTROL_PERIOD)-values),axis=1)
    # Repeated neutral eigenvectors can be poorly conditioned; use shifted direct solves.
    eye = np.eye(len(matrix))
    return np.array([output @ np.linalg.solve(np.exp(2j*np.pi*f*CONTROL_PERIOD)*eye-matrix,load) for f in hz])


def lobes(hz,compliance,rpms):
    margins = []
    for rpm in rpms:
        combined = compliance*(1.-np.exp(-2j*np.pi*hz*60./rpm))
        crossings = np.where(combined.imag[:-1]*combined.imag[1:] < 0.)[0]
        critical = []
        for j in crossings:
            frac = combined[j].imag/(combined[j].imag-combined[j+1].imag)
            real = (1.-frac)*combined[j].real+frac*combined[j+1].real
            if real < 0.:
                critical.append(-1./real)
        # Finite-band gain estimate and Nyquist plane crossing, both in N/m of radial chip gain.
        margins.append([float(1./max(np.abs(combined))),float(min(critical,default=np.inf))])
    return np.array(margins)


def frequency_study():
    hz = np.geomspace(.35,91.,270)
    rpms = np.arange(320.,1261.,20.)
    curves = {}
    for architecture in ("local","distributed","central","hierarchical","rigid"):
        settings = Settings(architecture=architecture)
        h = response(settings,hz)
        margin = lobes(hz,h,rpms)
        curves[architecture] = {
            "compliance_um_per_n":(1e6*np.abs(h)).tolist(),
            "stiffness_kn_m":(.001/np.abs(h)).tolist(),"phase_deg":np.angle(h,deg=True).tolist(),
            "small_gain_n_m":margin[:,0].tolist(),
            "crossing_n_m":[float(x) if np.isfinite(x) else None for x in margin[:,1]],
        }
    return {"hz":hz.tolist(),"rpm":rpms.tolist(),"curves":curves}


@lru_cache(maxsize=2)
def optimize(maxiter=3, seed=314):
    hz=np.geomspace(1.,58.,16)

    def objective(values):
        brace,split,gain = values
        setup = Settings(brace=brace,split=split,impedance=gain)
        h = response(setup,hz)
        scaled = np.abs(h)*1e6
        at_low = np.mean(scaled[:8])
        peak = np.max(scaled)
        return float(.64*at_low+.36*peak+.90*brace+.22*(split-.5)**2+.04*gain)

    bounds = ((.3,1.75),(.38,.64),(.58,1.12))
    fit = differential_evolution(objective,bounds,maxiter=maxiter,popsize=4,seed=seed,polish=False,x0=[1.,.48,1.])
    return {"brace":float(fit.x[0]),"split":float(fit.x[1]),"impedance":float(fit.x[2]),
            "score":float(fit.fun),"baseline_score":objective(np.array([1.,.48,1.])),
            "evaluations":int(fit.nfev)+1,"seed":seed,"bounds":[list(b) for b in bounds]}


if __name__ == "__main__":
    import json
    import sys
    print(json.dumps(eigen_report(Settings()) if "modes" in sys.argv else optimize(),indent=2))
