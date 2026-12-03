"""Hybrid turning program and sampled, rate- and power-bounded whole-body feedback."""

from dataclasses import dataclass

import numpy as np
from numba import njit

from geometry import (
    ARM, CAP, CHANGER, COUNT, FRONT, HEAD, HEIGHT, LENGTH, LOADER, RADIUS, REAR, REST, RIGID_BASE,
    TAIL, WORK, arm_kinematics, inverse_arm, shapes, target_radius,
)

ERECT, LOAD, CLAMP, SPIN, APPROACH, ROUGH, CLEAR, DOCK, UNDOCK, FINISH_IN, FINISH, WITHDRAW, BRAKE, PICK, UNLOAD, READY = range(16)
PHASES = ("Erect", "Load", "Clamp", "Spin up", "Approach", "Twin roughing", "Clear",
          "Tool change", "Undock", "Finish approach", "Finish turning", "Withdraw",
          "Brake", "Pick up", "Unload", "Ready")
DURATIONS = (2.2, 3.0, .68, 2.2, .9, 5.7, .76, 1.75, .62, .95, 7.7, .76, 2.2, 2.35, 3.0, .9)
CONTROL_PERIOD = .005
POWER_CAP = np.tile(np.array([410.,410.,220.,220.,490.,275.]),(COUNT,1))
POWER_CAP[HEAD,5] = 510.
STAGE = np.array([0.,-.635,1.10])
IN_MACHINE = np.array([0.,0.,HEIGHT])
PARK_LOADER = np.array([0.,-.665,.910])
PARK_X = .327
PARK_R = .219
ENTRY_R = .089
ROUGH_R = .0647
SWAP = np.array([.345,.532,1.25])
SIGN = np.array([-1.,1.])
ARCHITECTURES = ("local", "distributed", "central", "hierarchical", "rigid")


@dataclass(frozen=True)
class Settings:
    architecture: str = "hierarchical"
    rpm: float = 650.
    feed: float = 1.
    brace: float = 1.
    split: float = .48
    impedance: float = 1.
    steady: bool = True
    twin: bool = True
    kick: float = 0.
    fault: float = 0.
    gain: float = 1.
    flex: float = 1.
    density: float = 1.
    cycles: int = 1
    seed: int = 314

    @property
    def rigid(self):
        return self.architecture == "rigid"

    @property
    def control_mode(self):
        return ARCHITECTURES.index(self.architecture)


@njit(cache=True)
def blend(x):
    x = max(0., min(1., x))
    return x*x*x*(10+x*(-15+6*x))


@njit(cache=True)
def traverse(s):
    """Near constant feed with a cubic velocity ramp over the first/last 12%."""
    s = max(0.,min(1.,s))
    k = .12
    if s > 1-k:
        return 1.-(k/(1-k))*((1-s)/k)**3*(1-.5*(1-s)/k)
    if s < k:
        p = s/k
        return (k/(1-k))*p**3*(1-.5*p)
    return (s-.5*k)/(1-k)


@njit(cache=True)
def finish_radius(x):
    if x < -.282:
        return RADIUS
    if x < -.266:
        return RADIUS + (.062-RADIUS)*blend((x+.282)/.016)
    if x < .187:
        return target_radius(x)
    if x < .201:
        return .053+(.064-.053)*blend((x-.187)/.014)
    return .064+(RADIUS-.064)*blend((x-.267)/.016)


@njit(cache=True)
def planned(phase, s, twin, rpm, steady, cycle):
    a = blend(s)
    f = traverse(s)
    p = np.array([
        [-LENGTH/2,0.,HEIGHT],[LENGTH/2,0.,HEIGHT],
        [-PARK_X,-PARK_R,HEIGHT+.038],[PARK_X,PARK_R,HEIGHT+.038],
        [STAGE[0],STAGE[1],STAGE[2]],[.43,.65,1.15],[.15,.10,.945]
    ])
    roll = np.zeros(COUNT)
    previous_index = .44*(cycle%2)
    next_index = .44-previous_index
    roll[CHANGER] = previous_index
    rpm_goal = 0.
    clamp_x = .035
    if phase == ERECT:
        start = np.array([
            [-.64,.065,1.01],[.62,.07,1.04],[-.38,-.58,1.05],[.38,.61,1.05],
            [0.,-.738,.915],[.56,.735,.92],[.23,.28,.83],
        ])
        p[HEAD,0] -= clamp_x
        p[TAIL,0] += clamp_x
        p = (1.-a)*start + a*p
        return p,roll,rpm_goal
    if phase == LOAD:
        p[LOADER] = STAGE + (IN_MACHINE-STAGE)*a
        p[LOADER,2] -= .115*np.sin(np.pi*a)**2
        clamp_x *= 1.-a
    if CLAMP <= phase <= PICK:
        clamp_x = 0.
        p[LOADER] = IN_MACHINE.copy()
    if phase == SPIN:
        rpm_goal = rpm*a
        p[LOADER] = IN_MACHINE+(PARK_LOADER-IN_MACHINE)*a
        p[REST] = (1.-a)*p[REST]+a*np.array([.145,0.,HEIGHT-RADIUS-.028+.0018])
    if APPROACH <= phase <= WITHDRAW:
        rpm_goal = rpm
        p[LOADER] = PARK_LOADER
        p[REST] = np.array([.145,0.,HEIGHT-RADIUS-.028+.0018])
    if phase == APPROACH:
        p[FRONT] = np.array([-.277,-(PARK_R+(ENTRY_R-PARK_R)*a),HEIGHT+.038*(1.-a)])
        p[REAR] = np.array([.277,PARK_R+(ENTRY_R-PARK_R)*a,HEIGHT+.038*(1.-a)])
        if not twin:
            p[REAR] = np.array([PARK_X,PARK_R,HEIGHT+.038])
    if phase == ROUGH:
        radial = ENTRY_R+(ROUGH_R-ENTRY_R)*blend(s/.075)
        front_stop = .038 if twin else .277
        p[FRONT] = np.array([-.277+(front_stop+.277)*f,-radial,HEIGHT])
        if twin:
            p[REAR] = np.array([.277-.315*f,radial,HEIGHT])
    if phase == CLEAR:
        front_stop = .038 if twin else .277
        p[FRONT] = (1.-a)*np.array([front_stop,-ROUGH_R,HEIGHT])+a*np.array([-PARK_X,-PARK_R,HEIGHT+.038])
        if twin:
            p[REAR] = (1.-a)*np.array([-.038,ROUGH_R,HEIGHT])+a*np.array([PARK_X,PARK_R,HEIGHT+.038])
    if phase == DOCK:
        docking = blend(s/.48)
        p[REAR] = (1.-docking)*p[REAR]+docking*SWAP
        p[CHANGER] = (1.-docking)*p[CHANGER]+docking*SWAP
        roll[CHANGER] = previous_index+(next_index-previous_index)*blend((s-.56)/.21)
        roll[REAR] = -.17*blend((s-.58)/.22)
    if phase == UNDOCK:
        p[REAR] = (1.-a)*SWAP+a*p[REAR]
        p[CHANGER] = (1.-a)*SWAP+a*p[CHANGER]
        roll[CHANGER] = next_index
        roll[REAR] = -.17*(1.-a)
    if phase > UNDOCK:
        roll[CHANGER] = next_index
    if phase == FINISH_IN:
        p[REAR] = np.array([PARK_X+a*(.284-PARK_X),PARK_R+(ENTRY_R-PARK_R)*a,HEIGHT+.038*(1.-a)])
    if phase == FINISH:
        x = .284-.568*f
        rad = finish_radius(x)+max(0.,ENTRY_R-RADIUS)*(1.-blend(s/.073))
        p[REAR] = np.array([x,rad,HEIGHT])
        p[REST,2] = (HEIGHT-RADIUS-.028+.0018)*(1-blend((s-.12)/.20)) + (HEIGHT-.049-.028+.0013)*blend((s-.12)/.20)
    if phase == WITHDRAW:
        p[REAR] = (1.-a)*np.array([-.284,RADIUS,HEIGHT])+a*np.array([PARK_X,PARK_R,HEIGHT+.038])
        p[REST,2] = (1.-a)*(HEIGHT-.049-.028+.0013)+a*.945
        p[REST,1] = .10*a
    if phase == BRAKE:
        rpm_goal = rpm*(1.-a)
        p[LOADER] = PARK_LOADER
    if phase == PICK:
        p[LOADER] = PARK_LOADER+(IN_MACHINE-PARK_LOADER)*a
        p[LOADER,2] -= .09*np.sin(np.pi*a)**2
    if phase == UNLOAD:
        p[LOADER] = IN_MACHINE+(STAGE-IN_MACHINE)*a
        p[LOADER,2] -= .115*np.sin(np.pi*a)**2
        clamp_x *= a
    if not steady:
        p[REST] = np.array([.15,.10,.945])
    p[HEAD,0] -= clamp_x
    p[TAIL,0] += clamp_x
    return p,roll,rpm_goal


@njit(cache=True)
def reference(phase, age, duration, twin, rpm, steady, cycle, anchors, split, rigid, pause):
    p,roll,omega = planned(phase,age/duration,twin,rpm,steady,cycle)
    if cycle > 0 and phase == FINISH:
        p[REAR,1] -= .0006*blend(age/duration/.10)*(1.-blend((age/duration-.90)/.10))
    if pause > 0.:
        magnitude = blend(pause)
        for i,m in enumerate((FRONT,REAR)):
            p[m,1] = SIGN[i]*(abs(p[m,1]) + magnitude*.13)
            p[m,2] += magnitude*.027
    q = np.zeros(WORK)
    for m in range(COUNT):
        sl = slice(m*ARM,(m+1)*ARM)
        q[sl] = inverse_arm(p[m],m,anchors,roll[m],split,rigid)
    return q,p,omega*np.pi/30


@njit(cache=True)
def task_correction(qr, vr, desired, q, v, work, phase, mode, anchors, split, rigid, gain, bias):
    if phase not in (APPROACH,ROUGH,CLEAR,FINISH_IN,FINISH,WITHDRAW) or mode == 0:
        return
    pos, jac, work_frame = work[0], work[1], work[3]
    for m in (FRONT,REAR):
        sl = slice(m*ARM,(m+1)*ARM)
        p = desired[m].copy()
        x = p[0]
        f = shapes(x)
        offset = pos[0]-np.array([0.,0.,HEIGHT])+x*(work_frame[:,0]-np.array([1.,0.,0.]))
        jacobian = jac[0]+x*jac[1]
        if mode != 1:
            offset += f[0]*pos[2]+f[1]*pos[3]
            jacobian += f[0]*jac[2]+f[1]*jac[3]
        offset[1] += bias
        offset *= min(1.05,.050/max(1e-9,np.linalg.norm(offset)))*min(1.0,gain)
        # Smoothly fade tracking near park; rotate the programmed radial direction with the stock.
        weight = 1.-blend((abs(p[1])-.12)/.085)
        nominal_roll = qr[m*ARM+5]
        p += weight*(offset+p[1]*(work_frame[:,1]-np.array([0.,1.,0.])))
        corrected = inverse_arm(p,m,anchors,nominal_roll,split,rigid)
        qr[sl] = corrected
        if mode >= 2 and mode != 4:
            j = arm_kinematics(q[sl],v[sl],m,anchors)[7]
            movable = j[:,:5].copy()
            prediction = jacobian @ v[WORK:]
            prediction = np.minimum(.22,np.maximum(-.22,prediction))
            vr[m*ARM:m*ARM+5] += .66*weight*(movable.T @ np.linalg.solve(
                movable @ movable.T + .009*np.eye(3), prediction))


@njit(cache=True)
def box_allocate(mass, desired, cap, stiffness):
    """Box-constrained least squares in weighted acceleration with effort regularization."""
    n = len(cap)
    u = np.minimum(cap,np.maximum(-cap,desired))
    if np.max(np.abs(u-desired)) < 1e-10:
        return u
    diagonal_only = True
    for i in range(n):
        if cap[i] < 1e-9 and abs(desired[i]) > .05 and (i % ARM) != 5:
            diagonal_only = False
    if diagonal_only and np.max(np.abs(u-desired)) < 3.:
        return u
    root = np.sqrt(stiffness)
    inverse = np.linalg.solve(mass,np.eye(n))
    response = root.reshape((n,1))*inverse
    metric = response.T @ response + .004*np.eye(n)
    gradient = metric @ (u-desired)
    for _ in range(13):
        for i in range(n):
            if cap[i] <= 0.:
                continue
            new = min(cap[i],max(-cap[i],u[i]-gradient[i]/metric[i,i]))
            change = new-u[i]
            if abs(change) > 1e-7:
                u[i] = new
                gradient += change*metric[:,i]
    return u


@njit(cache=True)
def limit_effort(u, v, cap, power):
    now = np.minimum(cap,power/np.maximum(1e-9,np.abs(v[:WORK])))
    return np.minimum(now,np.maximum(-now,u))


@njit(cache=True)
def control(q,v,qref,vref,aref,desired,spin_target,plant,estimated,phase,mode,integration,
            anchors,split,rigid,gain,bias,cap,power,latches):
    m,h,_,arms,work,raw = plant[:6]
    target = qref.copy()
    rate = vref.copy()
    task_correction(target,rate,desired,q,v,work,phase,mode,anchors,split,rigid,gain,bias)
    kp = np.array([165.,165.,182.,182.,540.,135.])
    kd = np.array([25.0,25.0,27.0,27.0,44.,23.])
    ref = aref.copy()
    weight = np.ones(WORK)
    for i in range(COUNT):
        sl = slice(i*ARM,(i+1)*ARM)
        ref[sl] += kp*(target[sl]-q[sl]) + kd*(rate[sl]-v[sl])
        weight[sl] = np.array([2.4,2.4,1.,1.,.45,.22])
    stock_spin = (work[6] @ v[WORK:]) @ work[3][:,0]
    motor = HEAD*ARM+5
    demand_speed = spin_target + (min(5.,max(-5.,.56*(spin_target-stock_spin)+integration)) if spin_target > 1. else 0.)
    ref[motor] = 28.*(demand_speed-v[motor])
    ref[TAIL*ARM+5] = 0.
    ref[LOADER*ARM+5] = 0.
    # Exact gravity/convective compensation with measured finite-bandwidth interface forces.
    actuated_mass = m[:WORK,:WORK].copy()
    if mode <= 1:
        for i in range(COUNT):
            sl = slice(i*ARM,(i+1)*ARM)
            for j in range(COUNT):
                if j != i:
                    actuated_mass[sl,j*ARM:(j+1)*ARM] *= (.45 if mode == 1 else 0.)
    compensator = (.84 if mode == 0 else .89 if mode == 1 else .92)*estimated[:WORK]
    effort = actuated_mass @ ref + h[:WORK] - compensator
    effort[motor] = .032*ref[motor] + h[motor] - estimated[motor]
    for station in (FRONT,REAR,CHANGER,REST):
        k = station*ARM+5
        effort[k] += 28.*(target[k]-q[k])+2.1*(rate[k]-v[k])
    # The lifting fixture uses gravity feedforward and collocated damping during load transfer.
    # Feeding the measured cup damping back through a sampled torque loop destabilizes this load.
    li = slice(LOADER*ARM,(LOADER+1)*ARM)
    carry = latches[LOADER]/max(.02,latches[LOADER]+.5*(latches[HEAD]+latches[TAIL]))
    tip = arms[5][LOADER]
    load_gravity = m[WORK,WORK]*9.81*carry*tip[2]
    load_inertia = m[WORK,WORK]*carry*(tip.T @ tip)
    lift_k = np.array([360.,360.,89.,89.,3100.,0.])
    lift_d = np.array([43.,43.,10.5,10.5,92.,0.])
    effort[li] = (m[li,:WORK] @ aref + load_inertia @ aref[li] + h[li] + load_gravity
                  + lift_k*(target[li]-q[li]) + lift_d*(rate[li]-v[li]))
    effort[LOADER*ARM+5] = 0.
    effort[TAIL*ARM+5] = 0.
    available = np.minimum(cap,power/np.maximum(1e-9,np.abs(v[:WORK])))
    if rigid:
        for i in RIGID_BASE:
            available[i*ARM:i*ARM+2] = 0.
            effort[i*ARM:i*ARM+2] = 0.
    if mode == 3:
        u = box_allocate(actuated_mass,effort,available,weight)
    else:
        u = np.minimum(available,np.maximum(-available,effort))
    return u,target,rate,stock_spin
