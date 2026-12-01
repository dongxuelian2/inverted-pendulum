"""Constrained spherical trajectory optimization in a local retraction chart."""

import casadi as ca
import numpy as np

from model import to_chart

FORCE = 19.
SPEED = 2.8
POWER = 47.
AREA = (1.02,1.02)
GOAL = np.array([.20,0.])
DURATION = 2.10


def symbolic(plant):
    z = ca.SX.sym("z",8)
    f = ca.SX.sym("f",2)
    theta,latitude = z[2],z[3]
    rates = z[6:8]
    n = ca.vertcat(ca.sin(theta)*ca.cos(latitude),ca.sin(latitude),ca.cos(theta)*ca.cos(latitude))
    j = ca.jacobian(n,z)[:,2:4]
    w = j@rates
    convection = ca.jtimes(w,z,ca.vertcat(ca.SX.zeros(2),rates,ca.SX.zeros(4)))
    v = z[4:6]
    m,L = plant.bob_mass,plant.length
    tangent = ca.DM.eye(3)-n@n.T
    damping = plant.hinge_drag/(m*L**2)
    bias = m*(plant.gravity*tangent[:,2]+L*ca.sumsqr(w)*n+L*damping*w)
    acc = ca.solve(plant.cart_mass*ca.DM.eye(2)+m*n[:2]@n[:2].T, f-plant.cart_drag*v+bias[:2])
    ndd = -ca.sumsqr(w)*n-tangent@ca.vertcat(acc,plant.gravity)/L-damping*w
    angular = ((j.T@(ndd-convection))/ca.sum1(j**2).T)
    flow = ca.vertcat(z[4:8],acc,angular)
    return (ca.Function("flow",[z,f],[flow]),
            ca.Function("derivative",[z,f],[ca.jacobian(flow,z),ca.jacobian(flow,f)]))


def guess_from_rigid(seed, azimuth, endpoint):
    angle,position = np.array(seed["states"]).T[[1,0]]
    v,w = np.array(seed["states"]).T[[2,3]]
    direction = np.array([np.cos(azimuth),np.sin(azimuth)])
    stations = np.linspace(0,1,len(position))
    points = endpoint*stations[:,None]+position[:,None]*direction
    velocities = v[:,None]*direction
    guesses = []
    for a, p, u, d in zip(angle,points,velocities,w):
        state = np.r_[p,u,np.r_[np.sin(a)*direction,np.cos(a)],
                      d*np.r_[np.cos(a)*direction,-np.sin(a)]]
        guesses.append(to_chart(state,a))
    return {"states":guesses,"forces":np.asarray(seed["forces"])[:,None]*direction}


def plan(plant, seed, planar=False, area=AREA, duration=DURATION, intervals=58,
         endpoint=GOAL, tracking=None):
    flow,_ = symbolic(plant)
    planar_ids = [0,2,4,6]
    opt = ca.Opti()
    z = opt.variable(4 if planar else 8,intervals+1)
    f = opt.variable(1 if planar else 2,intervals+1)
    zero = ca.DM.zeros(1,intervals+1)
    if planar:
        full_z = ca.vertcat(z[0,:],zero,z[1,:],zero,z[2,:],zero,z[3,:],zero)
        full_f = ca.vertcat(f,zero)
    else:
        full_z,full_f = z,f
    dt = duration/intervals
    derivatives = flow.map(intervals+1)(full_z,full_f)
    midpoint = (full_z[:,:-1]+full_z[:,1:])/2+dt*(derivatives[:,:-1]-derivatives[:,1:])/8
    mid_force = (full_f[:,:-1]+full_f[:,1:])/2
    middle = flow.map(intervals)(midpoint,mid_force)
    residual = full_z[:,1:]-full_z[:,:-1]-dt*(derivatives[:,:-1]+4*middle+derivatives[:,1:])/6
    indices = planar_ids if planar else list(range(8))
    opt.subject_to(residual[indices,:] == 0)
    start = np.r_[0.,0.,np.pi,0.,np.zeros(4)] if tracking is None else np.r_[endpoint,np.zeros(6)]
    finish = np.r_[endpoint,np.zeros(6)]
    opt.subject_to(z[:,0] == start[indices])
    opt.subject_to(z[:,-1] == finish[indices])
    both = ca.horzcat(full_z,midpoint)
    opt.subject_to(ca.sum1((ca.DM(1/np.array(area))*both[:2,:])**2) <= .95**2)
    opt.subject_to(ca.sum1(both[4:6,:]**2) <= (.94*SPEED)**2)
    opt.subject_to(ca.sum1(full_f**2) <= (.94*FORCE)**2)
    if not planar:
        bound = .70 if tracking is not None else 1.45
        opt.subject_to(opt.bounded(-bound,both[3,:],bound))
    if tracking is not None:
        opt.subject_to(opt.bounded(-.70,both[2,:],.70))
    power = ca.sum1(full_f*full_z[4:6,:])
    mid_power = ca.sum1(mid_force*midpoint[4:6,:])
    opt.subject_to(opt.bounded(-.92*POWER,ca.horzcat(power,mid_power),.92*POWER))
    work = ca.sqrt(power**2+.12**2)
    objective = dt/6*ca.sum2(work[:,:-1]+4*ca.sqrt(mid_power**2+.12**2)+work[:,1:])
    objective += .005*ca.sumsqr(f[:,1:]-f[:,:-1])+ .002*dt*ca.sumsqr(full_f)
    if tracking is not None:
        desired = tracking(np.linspace(0,1,intervals+1)).T
        objective = dt*(3700*ca.sumsqr(full_z[:2,:]-desired)
                        + 2.0*ca.sumsqr(full_f) + .04*ca.sumsqr(full_z[2:4,:])) + .003*ca.sumsqr(f[:,1:]-f[:,:-1])
    opt.minimize(objective)
    grid = np.linspace(0,1,intervals+1)
    def resample(data):
        return np.array([np.interp(grid,np.linspace(0,1,len(col)),col)
                         for col in np.asarray(data).T])
    opt.set_initial(z,resample(seed["states"])[indices,:])
    opt.set_initial(f,resample(seed["forces"])[:f.shape[0],:])
    opt.solver("ipopt",{"print_time":False},{"print_level":0,"sb":"yes","max_iter":280,
               "tol":2e-8,"acceptable_tol":1e-6})
    sol = opt.solve_limited()
    actual,lower,upper = [np.array(sol.value(expr)) for expr in (opt.g,opt.lbg,opt.ubg)]
    violation = float(max(0.,np.max(lower-actual),np.max(actual-upper)))
    if not np.isfinite(actual).all() or violation > 3e-6:
        raise RuntimeError(f"Trajectory residual {violation:.4g}")
    return {
        "states":sol.value(full_z).T.tolist(),"forces":sol.value(full_f).T.tolist(),
        "objective":float(sol.value(opt.f)), "status":sol.stats()["return_status"],
        "residual":violation,"area":tuple(area),"duration":duration,"planar":planar,
    }



def tracking_curve(s, area, goal):
    s = np.asarray(s)
    amplitude = np.minimum([.24,.22],[.78*(area[0]-abs(goal[0])),.5*area[1]])
    signals = np.stack((np.sin(2*np.pi*s),np.sin(4*np.pi*s)),axis=-1)
    return goal + np.sin(np.pi*s)[...,None]**4*signals*amplitude


def plan_tracking(plant, base):
    duration = 5.0
    goal = np.array(base["states"][-1][:2])
    area = base["area"]
    def target(s):
        return tracking_curve(s,area,goal)
    samples = np.linspace(0,1,90)
    states = np.c_[target(samples),np.zeros((len(samples),6))]
    seed = {"states":states,"forces":np.zeros((len(samples),2))}
    return plan(plant,seed,duration=duration,area=area,endpoint=goal,intervals=86,tracking=target)
